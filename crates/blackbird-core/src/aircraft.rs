// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

use serde::{Deserialize, Serialize};
use thiserror::Error;

/// A named aircraft assembly made of one or more components.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AircraftAssembly {
    /// Assembly name. Must be non-empty.
    pub name: String,
    /// Assembly components. Must contain at least one, with unique names.
    pub components: Vec<AircraftComponent>,
}

/// One component of an aircraft assembly.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AircraftComponent {
    /// Component name. Must be non-empty and unique within the assembly.
    pub name: String,
    /// Component kind: wing, fuselage, nacelle, or engine.
    pub kind: ComponentKind,
    /// Materials-DB record name, e.g. `"Al 7075-T6"`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    /// Kind-specific parameters. The variant must match `kind`.
    pub params: ComponentParams,
}

/// Kind of an aircraft component.
///
/// The first four kinds are the original assembly contract. The remaining
/// kinds are additive (their parameters are optional and omitted from JSON
/// when unset, so an older scene keeps its canonical hash byte for byte).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ComponentKind {
    /// A wing component.
    Wing,
    /// A fuselage component.
    Fuselage,
    /// A nacelle component.
    Nacelle,
    /// An engine component.
    Engine,
    /// A horizontal tailplane (a smaller lifting surface at the aft fuselage).
    Tailplane,
    /// A vertical fin (a small vertical lifting surface at the aft fuselage).
    Fin,
    /// A winglet at a wing tip.
    Winglet,
    /// A transparent canopy over the cockpit.
    Canopy,
    /// A hinged control surface (aileron/elevator/rudder) with a deflection angle.
    ControlSurface,
    /// A landing-gear leg (strut + wheel).
    LandingGear,
    /// A free-standing rotor/propeller disk with blades, separate from an engine.
    Rotor,
    /// A complete parametric rocket vehicle (nose, body tube, fins, motor mount).
    Rocket,
    /// A complete parametric quad-rotor drone vehicle (body, arms, motors, rotors).
    Drone,
}

/// Nose profile of a rocket component. Mirrors `blackbird_cad::NoseShape`
/// (this crate cannot depend on cad); the JSON spelling matches, so a
/// scene component's numbers feed the CAD builder unchanged.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum RocketNoseShape {
    /// Straight cone from tip to body radius.
    #[default]
    Conical,
    /// Tangent ogive; needs `nose_length_m >= body_diameter_m / 2`.
    Ogive,
}

/// Maps an aircraft-frame point into the viewport's display frame.
///
/// Aircraft frame: `[x_fwd, y_span, z_up]` in metres, origin at the wing root
/// quarter-chord on the centreline, `x` forward, `y` along the span, `z` up.
/// View frame: `(x aft from the root leading edge, y up, z span)`.
///
/// Every consumer (viewport, CAD build report, solver station list) maps a
/// declared position through this one function so the same numbers cannot be
/// interpreted two ways.
pub fn aircraft_to_view_point(root_chord_m: f64, p: [f64; 3]) -> [f64; 3] {
    [0.25 * root_chord_m - p[0], p[2], p[1]]
}

/// Kind of an engine.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum EngineKind {
    /// A propeller engine.
    Propeller,
    /// A jet engine.
    Jet,
}

/// Housing numbers for an engine: same five fields as a nacelle.
/// (blackbird-cad has its own NacelleParams; this crate cannot share
/// it, so the fields are repeated here and the JSON shape matches.)
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct NacelleNumbers {
    /// Housing length in metres.
    pub length_m: f64,
    /// Outer housing radius in metres.
    pub outer_radius_m: f64,
    /// Inner housing radius in metres.
    pub inner_radius_m: f64,
    /// Number of axial stations.
    pub axial_stations: usize,
    /// Number of radial points.
    pub radial_points: usize,
}

fn default_hub_radius_m() -> f64 {
    0.08
}

fn default_pitch_deg_at_75pct() -> f64 {
    22.0
}

fn default_prop_chord_m() -> f64 {
    0.06
}

/// Propeller numbers. Freestream velocity and air density are NOT
/// stored here: they come from the scene operating point + atmosphere
/// at run time. hub_radius_m, pitch_deg_at_75pct and chord_m default
/// to the PropellerConfig defaults (0.08 m, 22.0 deg, 0.06 m) when
/// omitted, so a short assembly JSON only needs radius/num_blades/rpm.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PropellerNumbers {
    /// Propeller radius in metres.
    pub radius_m: f64,
    /// Hub radius in metres.
    #[serde(default = "default_hub_radius_m")]
    pub hub_radius_m: f64,
    /// Number of blades.
    pub num_blades: usize,
    /// Rotational speed in rpm.
    pub rpm: f64,
    /// Blade pitch at 75% radius, in degrees.
    #[serde(default = "default_pitch_deg_at_75pct")]
    pub pitch_deg_at_75pct: f64,
    /// Blade chord in metres.
    #[serde(default = "default_prop_chord_m")]
    pub chord_m: f64,
}

/// Jet numbers. Recorded data only: there is no jet propwash solver.
/// A jet engine + propwash solver must error clearly in the solvers
/// crate ("propwash needs a propeller engine").
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct JetNumbers {
    /// Thrust in newtons.
    pub thrust_n: f64,
    /// Exhaust velocity in metres per second.
    pub exhaust_velocity_m_s: f64,
}

// Rocket/drone field defaults mirror `RocketParams::default` /
// `DroneParams::default` in blackbird-cad, so `{"kind":"rocket"}` and
// `{"kind":"drone"}` are complete components an agent can then edit.
fn d_rocket_length() -> f64 { 1.0 }
fn d_rocket_diameter() -> f64 { 0.1 }
fn d_rocket_nose_length() -> f64 { 0.2 }
fn d_rocket_nose_stations() -> usize { 10 }
fn d_rocket_body_stations() -> usize { 8 }
fn d_rocket_radial() -> usize { 24 }
fn d_rocket_fins() -> usize { 4 }
fn d_rocket_fin_root() -> f64 { 0.15 }
fn d_rocket_fin_tip() -> f64 { 0.075 }
fn d_rocket_fin_span() -> f64 { 0.08 }
fn d_rocket_fin_thickness() -> f64 { 0.004 }
fn d_rocket_motor_len() -> f64 { 0.25 }
fn d_rocket_motor_outer() -> f64 { 0.06 }
fn d_rocket_motor_inner() -> f64 { 0.05 }
fn d_drone_body_length() -> f64 { 0.30 }
fn d_drone_body_radius() -> f64 { 0.055 }
fn d_drone_arm_span() -> f64 { 0.34 }
fn d_drone_motor_radius() -> f64 { 0.018 }
fn d_drone_rotor_radius() -> f64 { 0.127 }
fn d_drone_motor_height() -> f64 { 0.032 }
fn d_drone_rotor_chord() -> f64 { 0.022 }
fn d_drone_rotor_blades() -> usize { 2 }
fn d_drone_rotor_pitch() -> f64 { 14.0 }
fn d_drone_shell() -> f64 { 0.002 }
fn d_drone_battery() -> f64 { 0.180 }
fn d_drone_fc() -> f64 { 0.012 }
fn d_drone_esc() -> f64 { 0.012 }
fn d_drone_motor_mass() -> f64 { 0.035 }

/// Kind-specific parameters for an aircraft component.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum ComponentParams {
    /// Wing parameters.
    Wing {
        /// Wing span in metres.
        span_m: f64,
        /// Root chord in metres.
        root_chord_m: f64,
        /// Tip chord in metres.
        tip_chord_m: f64,
        /// Thickness-to-chord ratio.
        thickness_ratio: f64,
        /// Number of span stations.
        span_stations: usize,
        /// Number of chord points.
        chord_points: usize,
        /// Leading-edge sweep, degrees. Positive sweeps the tip aft. Absent in
        /// an older scene, which is an unswept wing.
        #[serde(default)]
        sweep_deg: f64,
        /// Dihedral, degrees. Positive raises the tips. Absent in an older
        /// scene, which is a flat wing.
        #[serde(default)]
        dihedral_deg: f64,
    },
    /// Fuselage parameters.
    Fuselage {
        /// Fuselage length in metres.
        length_m: f64,
        /// Maximum fuselage radius in metres.
        max_radius_m: f64,
        /// Number of axial stations.
        axial_stations: usize,
        /// Number of radial points.
        radial_points: usize,
    },
    /// Nacelle parameters.
    Nacelle {
        /// Nacelle length in metres.
        length_m: f64,
        /// Outer nacelle radius in metres.
        outer_radius_m: f64,
        /// Inner nacelle radius in metres.
        inner_radius_m: f64,
        /// Number of axial stations.
        axial_stations: usize,
        /// Number of radial points.
        radial_points: usize,
        /// Where the nacelle sits, metres, aircraft coords (x fwd, y span, z up).
        ///
        /// A nacelle declaration used to carry no position at all, so two of them
        /// would have been drawn coincident on the centreline and the view drew
        /// neither. It is optional so an old scene still parses; an assembly that
        /// states a position gets a nacelle drawn there, and one that states none
        /// is named in the view note instead of being silently omitted.
        ///
        /// Not written when absent, so an assembly that never stated one keeps
        /// its hash and its build output byte for byte.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        position: Option<[f64; 3]>,
    },
    /// Engine parameters.
    Engine {
        /// Whether this is a propeller or a jet engine.
        engine_kind: EngineKind,
        /// Engine housing numbers.
        housing: NacelleNumbers,
        /// Housing centre, metres, aircraft coords
        /// `[x_fwd, y_span, z_up]`: origin at the wing root
        /// quarter-chord on the centreline, x forward, y along the
        /// span (positive toward `engine_right` in the trainer), z
        /// up from the wing plane. It is the centre of the housing
        /// tube, not its nose, inlet or mount point: the inlet /
        /// propeller-disk plane sits at `position[0] +
        /// housing.length_m / 2` and the housing back face at
        /// `position[0] - housing.length_m / 2` (plus the CAD lip's
        /// small forward bulge). Consumers, all reading this same
        /// point: the viewport maps it to display
        /// `(0.25*root_chord - x_fwd, z_up, y_span)` and centres the
        /// housing mesh there; `aircraft build` writes the housing
        /// and disk in local frames and reports this value verbatim
        /// as `position_m`; propwash reads only `position[1]`, the
        /// spanwise centre of the slipstream (`x_fwd`/`z_up` are
        /// placement only, no solver consumes them yet). Preflight
        /// refuses a non-finite component (`bad_engine_position`).
        /// Trainer example: `[0.5, 2.5, 0.0]` with a 2 m housing is
        /// a centre 0.5 m ahead of the root quarter-chord, inlet
        /// plane 1.5 m ahead of it, back face 0.5 m behind it.
        position: [f64; 3],
        /// Required iff engine_kind is propeller; must be None for jet.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        propeller: Option<PropellerNumbers>,
        /// Required iff engine_kind is jet; must be None for propeller.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        jet: Option<JetNumbers>,
    },
    /// Horizontal tailplane parameters: a smaller lifting surface.
    Tailplane {
        /// Tailplane span in metres.
        span_m: f64,
        /// Root chord in metres.
        root_chord_m: f64,
        /// Tip chord in metres.
        tip_chord_m: f64,
        /// Thickness-to-chord ratio.
        thickness_ratio: f64,
        /// Number of span stations.
        span_stations: usize,
        /// Number of chord points.
        chord_points: usize,
        /// Leading-edge sweep, degrees.
        #[serde(default)]
        sweep_deg: f64,
        /// Dihedral, degrees.
        #[serde(default)]
        dihedral_deg: f64,
        /// Aircraft-frame centre/tail-root position, metres.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        position: Option<[f64; 3]>,
        /// Euler rotation (degrees, XYZ) about the declared position.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rotation_euler_deg: Option<[f64; 3]>,
    },
    /// Vertical fin parameters: a small vertical lifting surface.
    Fin {
        /// Fin height from root to tip in metres.
        height_m: f64,
        /// Root chord in metres.
        root_chord_m: f64,
        /// Tip chord in metres.
        tip_chord_m: f64,
        /// Thickness-to-chord ratio.
        thickness_ratio: f64,
        /// Number of span (height) stations.
        span_stations: usize,
        /// Number of chord points.
        chord_points: usize,
        /// Leading-edge sweep, degrees.
        #[serde(default)]
        sweep_deg: f64,
        /// Aircraft-frame root position, metres.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        position: Option<[f64; 3]>,
        /// Euler rotation (degrees, XYZ) about the declared position.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rotation_euler_deg: Option<[f64; 3]>,
    },
    /// Winglet parameters: a small near-vertical wing-tip surface.
    Winglet {
        /// Winglet height in metres.
        height_m: f64,
        /// Root chord in metres.
        root_chord_m: f64,
        /// Tip chord in metres.
        tip_chord_m: f64,
        /// Thickness-to-chord ratio.
        thickness_ratio: f64,
        /// Number of span (height) stations.
        span_stations: usize,
        /// Number of chord points.
        chord_points: usize,
        /// Leading-edge sweep, degrees.
        #[serde(default)]
        sweep_deg: f64,
        /// Aircraft-frame root position, metres.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        position: Option<[f64; 3]>,
        /// Euler rotation (degrees, XYZ) about the declared position.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rotation_euler_deg: Option<[f64; 3]>,
    },
    /// Canopy parameters: an elongated glazed bubble over the cockpit.
    Canopy {
        /// Canopy length in metres.
        length_m: f64,
        /// Maximum canopy radius in metres.
        max_radius_m: f64,
        /// Number of axial stations.
        axial_stations: usize,
        /// Number of radial points.
        radial_points: usize,
        /// Aircraft-frame centre position, metres.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        position: Option<[f64; 3]>,
        /// Euler rotation (degrees, XYZ) about the declared position.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rotation_euler_deg: Option<[f64; 3]>,
    },
    /// A hinged control surface with a deflection angle.
    ControlSurface {
        /// Chordwise fraction of the parent surface consumed by the control
        /// surface, in `(0, 1)`.
        chord_fraction: f64,
        /// Spanwise fraction of the parent surface, in `(0, 1]`; default 1.0.
        #[serde(default = "default_span_fraction")]
        span_fraction: f64,
        /// Deflection angle in degrees, in `[-90, 90]`; default 0.
        #[serde(default)]
        deflection_deg: f64,
        /// Aircraft-frame hinge-line root position, metres.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        position: Option<[f64; 3]>,
        /// Euler rotation (degrees, XYZ) about the declared position.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rotation_euler_deg: Option<[f64; 3]>,
    },
    /// Landing-gear leg: a strut and a wheel.
    LandingGear {
        /// Strut length in metres.
        strut_length_m: f64,
        /// Wheel radius in metres.
        wheel_radius_m: f64,
        /// Wheel width in metres.
        wheel_width_m: f64,
        /// Aircraft-frame top-of-strut position, metres.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        position: Option<[f64; 3]>,
        /// Euler rotation (degrees, XYZ) about the declared position.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rotation_euler_deg: Option<[f64; 3]>,
    },
    /// A free-standing rotor (blades + hub), separate from an engine.
    Rotor {
        /// Rotor radius in metres.
        radius_m: f64,
        /// Hub radius in metres.
        #[serde(default = "default_hub_radius_m")]
        hub_radius_m: f64,
        /// Number of blades.
        num_blades: usize,
        /// Rotational speed in rpm.
        rpm: f64,
        /// Blade pitch at 75% radius, degrees.
        #[serde(default = "default_pitch_deg_at_75pct")]
        pitch_deg_at_75pct: f64,
        /// Blade chord in metres.
        #[serde(default = "default_prop_chord_m")]
        chord_m: f64,
        /// Aircraft-frame hub centre position, metres.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        position: Option<[f64; 3]>,
        /// Euler rotation (degrees, XYZ) about the declared position.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rotation_euler_deg: Option<[f64; 3]>,
    },
    /// A complete rocket vehicle. Field names/defaults mirror
    /// `blackbird_cad::RocketParams` exactly; geometry is built by
    /// `blackbird_cad::build_rocket`. Axis along aircraft +x_fwd from
    /// the nose tip; `position` is the nose-tip point when declared.
    Rocket {
        #[serde(default = "d_rocket_length")]
        length_m: f64,
        #[serde(default = "d_rocket_diameter")]
        body_diameter_m: f64,
        #[serde(default)]
        nose_shape: RocketNoseShape,
        #[serde(default = "d_rocket_nose_length")]
        nose_length_m: f64,
        #[serde(default = "d_rocket_nose_stations")]
        nose_stations: usize,
        #[serde(default = "d_rocket_body_stations")]
        body_axial_stations: usize,
        #[serde(default = "d_rocket_radial")]
        radial_points: usize,
        /// 3 or 4.
        #[serde(default = "d_rocket_fins")]
        fin_count: usize,
        #[serde(default = "d_rocket_fin_root")]
        fin_root_chord_m: f64,
        #[serde(default = "d_rocket_fin_tip")]
        fin_tip_chord_m: f64,
        #[serde(default = "d_rocket_fin_span")]
        fin_span_m: f64,
        #[serde(default = "d_rocket_fin_thickness")]
        fin_thickness_m: f64,
        #[serde(default = "d_rocket_motor_len")]
        motor_mount_length_m: f64,
        #[serde(default = "d_rocket_motor_outer")]
        motor_mount_outer_diameter_m: f64,
        #[serde(default = "d_rocket_motor_inner")]
        motor_mount_inner_diameter_m: f64,
        /// Aircraft-frame nose-tip position, metres.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        position: Option<[f64; 3]>,
        /// Euler rotation (degrees, XYZ) about the declared position.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rotation_euler_deg: Option<[f64; 3]>,
    },
    /// A complete quad-rotor drone vehicle. Field names/defaults mirror
    /// `blackbird_cad::DroneParams` exactly; geometry is built by
    /// `blackbird_cad::build_drone` (body, 4 arms, 4 motors, 4 rotors).
    /// `position` is the body centre when declared. Mass fields are
    /// estimates, not weighed hardware (see cad drone mass model).
    Drone {
        #[serde(default = "d_drone_body_length")]
        body_length_m: f64,
        #[serde(default = "d_drone_body_radius")]
        body_radius_m: f64,
        /// Centre-to-motor arm length, metres.
        #[serde(default = "d_drone_arm_span")]
        arm_span_m: f64,
        #[serde(default = "d_drone_motor_radius")]
        motor_radius_m: f64,
        #[serde(default = "d_drone_rotor_radius")]
        rotor_radius_m: f64,
        #[serde(default = "d_drone_motor_height")]
        motor_height_m: f64,
        #[serde(default = "d_drone_rotor_chord")]
        rotor_chord_m: f64,
        #[serde(default = "d_drone_rotor_blades")]
        rotor_blades: usize,
        #[serde(default = "d_drone_rotor_pitch")]
        rotor_pitch_deg: f64,
        #[serde(default = "d_drone_shell")]
        shell_thickness_m: f64,
        #[serde(default = "d_drone_battery")]
        battery_mass_kg: f64,
        #[serde(default = "d_drone_fc")]
        flight_controller_mass_kg: f64,
        #[serde(default = "d_drone_esc")]
        esc_mass_kg: f64,
        #[serde(default = "d_drone_motor_mass")]
        motor_mass_kg: f64,
        /// Aircraft-frame body-centre position, metres.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        position: Option<[f64; 3]>,
        /// Euler rotation (degrees, XYZ) about the declared position.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rotation_euler_deg: Option<[f64; 3]>,
    },
}

fn default_span_fraction() -> f64 {
    1.0
}

impl ComponentParams {
    /// The aircraft-frame position this component declares, if any.
    ///
    /// Engine and nacelle carry their position as a field; the additive
    /// component kinds carry an optional one. A component with no declared
    /// position returns `None` — the caller derives and labels a default, never
    /// guesses silently.
    pub fn declared_position(&self) -> Option<[f64; 3]> {
        match self {
            ComponentParams::Engine { position, .. } => Some(*position),
            ComponentParams::Nacelle { position, .. } => *position,
            ComponentParams::Tailplane { position, .. }
            | ComponentParams::Fin { position, .. }
            | ComponentParams::Winglet { position, .. }
            | ComponentParams::Canopy { position, .. }
            | ComponentParams::ControlSurface { position, .. }
            | ComponentParams::LandingGear { position, .. }
            | ComponentParams::Rotor { position, .. }
            | ComponentParams::Rocket { position, .. }
            | ComponentParams::Drone { position, .. } => *position,
            ComponentParams::Wing { .. } | ComponentParams::Fuselage { .. } => None,
        }
    }

    /// The optional Euler rotation (degrees, XYZ) this component declares.
    pub fn rotation_euler_deg(&self) -> Option<[f64; 3]> {
        match self {
            ComponentParams::Tailplane {
                rotation_euler_deg, ..
            }
            | ComponentParams::Fin {
                rotation_euler_deg, ..
            }
            | ComponentParams::Winglet {
                rotation_euler_deg, ..
            }
            | ComponentParams::Canopy {
                rotation_euler_deg, ..
            }
            | ComponentParams::ControlSurface {
                rotation_euler_deg, ..
            }
            | ComponentParams::LandingGear {
                rotation_euler_deg, ..
            }
            | ComponentParams::Rotor {
                rotation_euler_deg, ..
            }
            | ComponentParams::Rocket {
                rotation_euler_deg, ..
            }
            | ComponentParams::Drone {
                rotation_euler_deg, ..
            } => *rotation_euler_deg,
            _ => None,
        }
    }
}

/// Structural validation errors for an aircraft assembly.
///
/// Numeric range validation stays in blackbird-cad; these errors only
/// cover names, component presence/uniqueness, and kind/params shape.
#[derive(Debug, Error)]
pub enum AircraftError {
    /// The assembly name is empty.
    #[error("aircraft name must be non-empty")]
    EmptyName,
    /// The assembly has no components.
    #[error("aircraft must have at least one component")]
    NoComponents,
    /// A component name is empty.
    #[error("component name must be non-empty")]
    EmptyComponentName,
    /// Two components share a name.
    #[error("duplicate component name '{0}'")]
    DuplicateComponentName(String),
    /// A component's kind does not match its params variant.
    #[error("component '{0}' has kind {1:?} but params variant {2}")]
    KindParamsMismatch(String, ComponentKind, &'static str),
    /// A propeller engine does not carry exactly propeller numbers.
    #[error("propeller engine '{0}' must carry propeller numbers and no jet numbers")]
    BadPropellerEngine(String),
    /// A jet engine does not carry exactly jet numbers.
    #[error("jet engine '{0}' must carry jet numbers and no propeller numbers")]
    BadJetEngine(String),
    /// A component states a placement with a non-finite coordinate.
    ///
    /// A NaN position is not "somewhere on the airframe": it puts every vertex
    /// at NaN, the view vanishes, and the build report still says the component
    /// was placed. Refused by name, never floored to the datum.
    #[error("component '{0}' states a placement that is not a finite point: {1:?}")]
    BadPlacement(String, [f64; 3]),
    /// A component states an Euler rotation that is not a finite triple.
    #[error("component '{0}' states a rotation that is not a finite Euler triple: {1:?}")]
    BadRotation(String, [f64; 3]),
    /// A component's numeric parameter is out of its physical domain.
    #[error("component '{component}' field '{field}' has invalid value {value}: {reason}")]
    BadComponentNumber {
        component: String,
        field: &'static str,
        value: f64,
        reason: &'static str,
    },
}

fn params_variant_name(params: &ComponentParams) -> &'static str {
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

impl AircraftAssembly {
    /// Validate the structural shape of the assembly.
    ///
    /// Checks, in order: assembly name non-empty; at least one
    /// component; every component name non-empty; component names
    /// unique; each component's params variant matches its kind;
    /// propeller/jet number blocks match the engine kind.
    pub fn validate(&self) -> Result<(), AircraftError> {
        if self.name.is_empty() {
            return Err(AircraftError::EmptyName);
        }
        if self.components.is_empty() {
            return Err(AircraftError::NoComponents);
        }
        for component in &self.components {
            if component.name.is_empty() {
                return Err(AircraftError::EmptyComponentName);
            }
        }
        let mut seen = std::collections::HashSet::new();
        for component in &self.components {
            if !seen.insert(component.name.as_str()) {
                return Err(AircraftError::DuplicateComponentName(
                    component.name.clone(),
                ));
            }
        }
        for component in &self.components {
            let kind_matches = matches!(
                (&component.params, component.kind),
                (ComponentParams::Wing { .. }, ComponentKind::Wing)
                    | (ComponentParams::Fuselage { .. }, ComponentKind::Fuselage)
                    | (ComponentParams::Nacelle { .. }, ComponentKind::Nacelle)
                    | (ComponentParams::Engine { .. }, ComponentKind::Engine)
                    | (ComponentParams::Tailplane { .. }, ComponentKind::Tailplane)
                    | (ComponentParams::Fin { .. }, ComponentKind::Fin)
                    | (ComponentParams::Winglet { .. }, ComponentKind::Winglet)
                    | (ComponentParams::Canopy { .. }, ComponentKind::Canopy)
                    | (ComponentParams::ControlSurface { .. }, ComponentKind::ControlSurface)
                    | (ComponentParams::LandingGear { .. }, ComponentKind::LandingGear)
                    | (ComponentParams::Rotor { .. }, ComponentKind::Rotor)
                    | (ComponentParams::Rocket { .. }, ComponentKind::Rocket)
                    | (ComponentParams::Drone { .. }, ComponentKind::Drone)
            );
            if !kind_matches {
                return Err(AircraftError::KindParamsMismatch(
                    component.name.clone(),
                    component.kind,
                    params_variant_name(&component.params),
                ));
            }
        }
        // A stated placement is a point in metres, and a non-finite one is not.
        for component in &self.components {
            if let Some(at) = component.params.declared_position() {
                if !at.iter().all(|c| c.is_finite()) {
                    return Err(AircraftError::BadPlacement(component.name.clone(), at));
                }
            }
            if let Some(rot) = component.params.rotation_euler_deg() {
                if !rot.iter().all(|c| c.is_finite()) {
                    return Err(AircraftError::BadRotation(component.name.clone(), rot));
                }
            }
        }
        // Additive kinds carry their own physical domains; refuse an impossible
        // value by name rather than letting the CAD builder clamp or fail later.
        let bad = |name: &str, field: &'static str, value: f64, reason: &'static str| {
            AircraftError::BadComponentNumber {
                component: name.to_string(),
                field,
                value,
                reason,
            }
        };
        let positive = |name: &str, field: &'static str, value: f64| -> Result<(), AircraftError> {
            if !(value.is_finite() && value > 0.0) {
                return Err(bad(name, field, value, "must be finite and positive"));
            }
            Ok(())
        };
        let non_negative = |name: &str, field: &'static str, value: f64| -> Result<(), AircraftError> {
            if !(value.is_finite() && value >= 0.0) {
                return Err(bad(name, field, value, "must be finite and non-negative"));
            }
            Ok(())
        };
        for component in &self.components {
            let name = component.name.as_str();
            match &component.params {
                ComponentParams::Tailplane {
                    span_m,
                    root_chord_m,
                    tip_chord_m,
                    thickness_ratio,
                    span_stations,
                    chord_points,
                    sweep_deg,
                    dihedral_deg,
                    ..
                } => {
                    positive(name, "span_m", *span_m)?;
                    positive(name, "root_chord_m", *root_chord_m)?;
                    non_negative(name, "tip_chord_m", *tip_chord_m)?;
                    positive(name, "thickness_ratio", *thickness_ratio)?;
                    if *span_stations < 2 {
                        return Err(bad(
                            name,
                            "span_stations",
                            *span_stations as f64,
                            "needs at least 2 stations",
                        ));
                    }
                    if *chord_points < 4 {
                        return Err(bad(
                            name,
                            "chord_points",
                            *chord_points as f64,
                            "needs at least 4 chord points",
                        ));
                    }
                    if !(sweep_deg.is_finite() && dihedral_deg.is_finite()) {
                        return Err(bad(name, "sweep_deg", *sweep_deg, "must be finite"));
                    }
                }
                ComponentParams::Fin {
                    height_m,
                    root_chord_m,
                    tip_chord_m,
                    thickness_ratio,
                    span_stations,
                    chord_points,
                    ..
                }
                | ComponentParams::Winglet {
                    height_m,
                    root_chord_m,
                    tip_chord_m,
                    thickness_ratio,
                    span_stations,
                    chord_points,
                    ..
                } => {
                    positive(name, "height_m", *height_m)?;
                    positive(name, "root_chord_m", *root_chord_m)?;
                    non_negative(name, "tip_chord_m", *tip_chord_m)?;
                    positive(name, "thickness_ratio", *thickness_ratio)?;
                    if *span_stations < 2 {
                        return Err(bad(
                            name,
                            "span_stations",
                            *span_stations as f64,
                            "needs at least 2 stations",
                        ));
                    }
                    if *chord_points < 4 {
                        return Err(bad(
                            name,
                            "chord_points",
                            *chord_points as f64,
                            "needs at least 4 chord points",
                        ));
                    }
                }
                ComponentParams::Canopy {
                    length_m,
                    max_radius_m,
                    axial_stations,
                    radial_points,
                    ..
                } => {
                    positive(name, "length_m", *length_m)?;
                    positive(name, "max_radius_m", *max_radius_m)?;
                    if *axial_stations < 2 {
                        return Err(bad(
                            name,
                            "axial_stations",
                            *axial_stations as f64,
                            "needs at least 2 stations",
                        ));
                    }
                    if *radial_points < 6 {
                        return Err(bad(
                            name,
                            "radial_points",
                            *radial_points as f64,
                            "needs at least 6 radial points",
                        ));
                    }
                }
                ComponentParams::ControlSurface {
                    chord_fraction,
                    span_fraction,
                    deflection_deg,
                    ..
                } => {
                    if !(chord_fraction.is_finite() && *chord_fraction > 0.0 && *chord_fraction < 1.0)
                    {
                        return Err(bad(
                            name,
                            "chord_fraction",
                            *chord_fraction,
                            "must be in (0, 1)",
                        ));
                    }
                    if !(span_fraction.is_finite()
                        && *span_fraction > 0.0
                        && *span_fraction <= 1.0)
                    {
                        return Err(bad(
                            name,
                            "span_fraction",
                            *span_fraction,
                            "must be in (0, 1]",
                        ));
                    }
                    if !(deflection_deg.is_finite() && (-90.0..=90.0).contains(deflection_deg)) {
                        return Err(bad(
                            name,
                            "deflection_deg",
                            *deflection_deg,
                            "must be finite and in [-90, 90] deg",
                        ));
                    }
                }
                ComponentParams::LandingGear {
                    strut_length_m,
                    wheel_radius_m,
                    wheel_width_m,
                    ..
                } => {
                    positive(name, "strut_length_m", *strut_length_m)?;
                    positive(name, "wheel_radius_m", *wheel_radius_m)?;
                    positive(name, "wheel_width_m", *wheel_width_m)?;
                }
                ComponentParams::Rotor {
                    radius_m,
                    hub_radius_m,
                    num_blades,
                    rpm,
                    pitch_deg_at_75pct,
                    chord_m,
                    ..
                } => {
                    positive(name, "radius_m", *radius_m)?;
                    non_negative(name, "hub_radius_m", *hub_radius_m)?;
                    if *hub_radius_m >= *radius_m {
                        return Err(bad(
                            name,
                            "hub_radius_m",
                            *hub_radius_m,
                            "must be smaller than radius_m",
                        ));
                    }
                    if *num_blades == 0 {
                        return Err(bad(
                            name,
                            "num_blades",
                            *num_blades as f64,
                            "needs at least 1 blade",
                        ));
                    }
                    positive(name, "rpm", *rpm)?;
                    if !(pitch_deg_at_75pct.is_finite()
                        && *pitch_deg_at_75pct > 0.0
                        && *pitch_deg_at_75pct < 90.0)
                    {
                        return Err(bad(
                            name,
                            "pitch_deg_at_75pct",
                            *pitch_deg_at_75pct,
                            "must be in (0, 90) deg",
                        ));
                    }
                    positive(name, "chord_m", *chord_m)?;
                }
                // Rocket/drone domains mirror the CAD builders exactly, so
                // a scene that validates here builds there; the builder
                // remains the final authority and refuses by field name.
                ComponentParams::Rocket {
                    length_m, body_diameter_m, nose_shape, nose_length_m,
                    nose_stations, body_axial_stations, radial_points, fin_count,
                    fin_root_chord_m, fin_tip_chord_m, fin_span_m, fin_thickness_m,
                    motor_mount_length_m, motor_mount_outer_diameter_m,
                    motor_mount_inner_diameter_m, ..
                } => {
                    for (f, v) in [
                        ("length_m", *length_m), ("body_diameter_m", *body_diameter_m),
                        ("nose_length_m", *nose_length_m), ("fin_root_chord_m", *fin_root_chord_m),
                        ("fin_tip_chord_m", *fin_tip_chord_m), ("fin_span_m", *fin_span_m),
                        ("fin_thickness_m", *fin_thickness_m),
                        ("motor_mount_length_m", *motor_mount_length_m),
                        ("motor_mount_outer_diameter_m", *motor_mount_outer_diameter_m),
                        ("motor_mount_inner_diameter_m", *motor_mount_inner_diameter_m),
                    ] { positive(name, f, v)?; }
                    let radius = 0.5 * body_diameter_m;
                    let tube = length_m - nose_length_m;
                    if *nose_length_m >= *length_m {
                        return Err(bad(name, "nose_length_m", *nose_length_m,
                            "must be smaller than length_m so a body tube remains"));
                    }
                    if *nose_shape == RocketNoseShape::Ogive && *nose_length_m < radius {
                        return Err(bad(name, "nose_length_m", *nose_length_m,
                            "must be at least the body radius for a tangent ogive"));
                    }
                    if *nose_stations < 2 {
                        return Err(bad(name, "nose_stations", *nose_stations as f64, "needs at least 2"));
                    }
                    if *body_axial_stations < 1 {
                        return Err(bad(name, "body_axial_stations", *body_axial_stations as f64, "needs at least 1"));
                    }
                    if *radial_points < 6 {
                        return Err(bad(name, "radial_points", *radial_points as f64, "needs at least 6"));
                    }
                    if *fin_count != 3 && *fin_count != 4 {
                        return Err(bad(name, "fin_count", *fin_count as f64, "must be 3 or 4"));
                    }
                    if fin_tip_chord_m > fin_root_chord_m {
                        return Err(bad(name, "fin_tip_chord_m", *fin_tip_chord_m,
                            "must not exceed fin_root_chord_m"));
                    }
                    if *fin_root_chord_m > tube {
                        return Err(bad(name, "fin_root_chord_m", *fin_root_chord_m,
                            "must not exceed the body tube length (length_m - nose_length_m)"));
                    }
                    if *fin_thickness_m >= radius {
                        return Err(bad(name, "fin_thickness_m", *fin_thickness_m,
                            "must be smaller than the body radius"));
                    }
                    if *motor_mount_length_m > tube {
                        return Err(bad(name, "motor_mount_length_m", *motor_mount_length_m,
                            "must not exceed the body tube length"));
                    }
                    if motor_mount_outer_diameter_m >= body_diameter_m {
                        return Err(bad(name, "motor_mount_outer_diameter_m",
                            *motor_mount_outer_diameter_m, "must be smaller than body_diameter_m"));
                    }
                    if motor_mount_inner_diameter_m >= motor_mount_outer_diameter_m {
                        return Err(bad(name, "motor_mount_inner_diameter_m",
                            *motor_mount_inner_diameter_m,
                            "must be smaller than motor_mount_outer_diameter_m"));
                    }
                }
                ComponentParams::Drone {
                    body_length_m, body_radius_m, arm_span_m, motor_radius_m,
                    rotor_radius_m, motor_height_m, rotor_chord_m, rotor_blades,
                    rotor_pitch_deg, shell_thickness_m, battery_mass_kg,
                    flight_controller_mass_kg, esc_mass_kg, motor_mass_kg, ..
                } => {
                    for (f, v) in [
                        ("body_length_m", *body_length_m), ("body_radius_m", *body_radius_m),
                        ("arm_span_m", *arm_span_m), ("motor_radius_m", *motor_radius_m),
                        ("rotor_radius_m", *rotor_radius_m), ("motor_height_m", *motor_height_m),
                        ("rotor_chord_m", *rotor_chord_m), ("shell_thickness_m", *shell_thickness_m),
                    ] { positive(name, f, v)?; }
                    for (f, v) in [
                        ("battery_mass_kg", *battery_mass_kg),
                        ("flight_controller_mass_kg", *flight_controller_mass_kg),
                        ("esc_mass_kg", *esc_mass_kg), ("motor_mass_kg", *motor_mass_kg),
                    ] { non_negative(name, f, v)?; }
                    if *rotor_blades == 0 {
                        return Err(bad(name, "rotor_blades", 0.0, "needs at least 1 blade"));
                    }
                    if !(rotor_pitch_deg.is_finite() && *rotor_pitch_deg > 0.0 && *rotor_pitch_deg < 90.0) {
                        return Err(bad(name, "rotor_pitch_deg", *rotor_pitch_deg, "must be in (0, 90) deg"));
                    }
                    if *rotor_radius_m <= 1.4 * motor_radius_m {
                        return Err(bad(name, "rotor_radius_m", *rotor_radius_m,
                            "must exceed the rotor hub radius (1.4 * motor_radius_m)"));
                    }
                }
                _ => {}
            }
        }
        for component in &self.components {
            if let ComponentParams::Engine {
                engine_kind,
                propeller,
                jet,
                ..
            } = &component.params
            {
                match *engine_kind {
                    EngineKind::Propeller => {
                        if propeller.is_none() || jet.is_some() {
                            return Err(AircraftError::BadPropellerEngine(
                                component.name.clone(),
                            ));
                        }
                    }
                    EngineKind::Jet => {
                        if jet.is_none() || propeller.is_some() {
                            return Err(AircraftError::BadJetEngine(component.name.clone()));
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// Return the first component with kind Wing, if any.
    pub fn first_wing(&self) -> Option<&AircraftComponent> {
        self.components
            .iter()
            .find(|component| component.kind == ComponentKind::Wing)
    }

    /// Return the first component with kind Engine, if any.
    pub fn first_engine(&self) -> Option<&AircraftComponent> {
        self.components
            .iter()
            .find(|component| component.kind == ComponentKind::Engine)
    }
}

/// The geometry the first wing component implies, derived in one place (v2.md B1).
///
/// The CAD builder (`blackbird-cad::build_wing`), the VLM station list
/// (`blackbird-solvers::aircraft::aircraft_wing_stations`) and the viewport
/// (`blackbird-ui::display_wing`) all read the same [`ComponentParams::Wing`]
/// numbers. This is the derived-quantity companion: what a receipt or a design
/// study report records beside the raw parameters.
///
/// Every number here is the formula its consumer already uses, not a new one:
///
/// - `reference_area_m2 = 0.5 * (root + tip) * span` and
///   `aspect_ratio = span^2 / S` are the lattice's own expressions
///   (`blackbird-solvers::vlm`);
/// - `mean_chord_lattice_m = S / span` is the chord the lattice's `cm_le` is
///   referenced to (`total_moment / (S * mac)` with `mac = S / span`);
/// - `mean_aerodynamic_chord_m = (2/3) c_r (1 + lambda + lambda^2) / (1 + lambda)`
///   is the Reynolds-number reference chord
///   (`blackbird-solvers::aircraft::mean_aerodynamic_chord_m`);
/// - `tip_x_offset_m = (span/2) * tan(sweep)` and
///   `tip_z_offset_m = (span/2) * tan(dihedral)` are where the leading edge
///   sits at the tip, `x = |y| * tan(sweep)`, `z = |y| * tan(dihedral)`.
///
/// A wing whose numbers are not finite or not positive has no geometry to
/// derive; `None` is returned instead of a fabricated value.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WingDerivedGeometry {
    /// Wing component name.
    pub component: String,
    pub span_m: f64,
    pub root_chord_m: f64,
    pub tip_chord_m: f64,
    /// Tip-to-root chord ratio.
    pub taper_ratio: f64,
    pub sweep_deg: f64,
    pub dihedral_deg: f64,
    pub thickness_ratio: f64,
    /// Reference area the lattice uses, m^2.
    pub reference_area_m2: f64,
    /// Wing aspect ratio `b^2 / S`.
    pub aspect_ratio: f64,
    /// Mean chord the lattice references `cm_le` to (`S / b`).
    pub mean_chord_lattice_m: f64,
    /// Spanwise mean aerodynamic chord used as the Reynolds reference.
    pub mean_aerodynamic_chord_m: f64,
    /// Streamwise offset of the tip leading edge from the root leading edge, m.
    pub tip_x_offset_m: f64,
    /// Vertical offset of the tip leading edge from the root leading edge, m.
    pub tip_z_offset_m: f64,
}

impl AircraftAssembly {
    /// Derived wing geometry of the first wing component, or `None` when there
    /// is no wing or its planform is not a finite positive wing.
    pub fn wing_derived_geometry(&self) -> Option<WingDerivedGeometry> {
        let wing = self.first_wing()?;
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
            return None;
        };
        let vals = [
            *span_m,
            *root_chord_m,
            *tip_chord_m,
            *thickness_ratio,
            *sweep_deg,
            *dihedral_deg,
        ];
        if vals.iter().any(|v| !v.is_finite()) || *span_m <= 0.0 || *root_chord_m <= 0.0
            || *tip_chord_m < 0.0
        {
            return None;
        }
        let reference_area_m2 = 0.5 * (root_chord_m + tip_chord_m) * span_m;
        let aspect_ratio = span_m * span_m / reference_area_m2;
        let mean_chord_lattice_m = reference_area_m2 / span_m;
        let lambda = tip_chord_m / root_chord_m;
        let mean_aerodynamic_chord_m =
            (2.0 / 3.0) * root_chord_m * (1.0 + lambda + lambda * lambda) / (1.0 + lambda);
        let half_b = 0.5 * span_m;
        Some(WingDerivedGeometry {
            component: wing.name.clone(),
            span_m: *span_m,
            root_chord_m: *root_chord_m,
            tip_chord_m: *tip_chord_m,
            taper_ratio: lambda,
            sweep_deg: *sweep_deg,
            dihedral_deg: *dihedral_deg,
            thickness_ratio: *thickness_ratio,
            reference_area_m2,
            aspect_ratio,
            mean_chord_lattice_m,
            mean_aerodynamic_chord_m,
            tip_x_offset_m: half_b * sweep_deg.to_radians().tan(),
            tip_z_offset_m: half_b * dihedral_deg.to_radians().tan(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn trainer_assembly() -> AircraftAssembly {
        AircraftAssembly {
            name: "trainer".to_string(),
            components: vec![
                AircraftComponent {
                    name: "main_wing".to_string(),
                    kind: ComponentKind::Wing,
                    material: Some("Al 7075-T6".to_string()),
                    params: ComponentParams::Wing {
                        span_m: 10.0,
                        root_chord_m: 1.5,
                        tip_chord_m: 1.0,
                        thickness_ratio: 0.12,
                        span_stations: 9,
                        chord_points: 24,
                        sweep_deg: 0.0,
                        dihedral_deg: 0.0,
                    },
                },
                AircraftComponent {
                    name: "fuselage".to_string(),
                    kind: ComponentKind::Fuselage,
                    material: Some("Al 6061-T6".to_string()),
                    params: ComponentParams::Fuselage {
                        length_m: 6.0,
                        max_radius_m: 0.8,
                        axial_stations: 13,
                        radial_points: 24,
                    },
                },
                AircraftComponent {
                    name: "engine_left".to_string(),
                    kind: ComponentKind::Engine,
                    material: Some("Ti-6Al-4V".to_string()),
                    params: ComponentParams::Engine {
                        engine_kind: EngineKind::Propeller,
                        housing: NacelleNumbers {
                            length_m: 2.0,
                            outer_radius_m: 0.6,
                            inner_radius_m: 0.45,
                            axial_stations: 6,
                            radial_points: 24,
                        },
                        position: [-1.0, -2.5, 0.0],
                        propeller: Some(PropellerNumbers {
                            radius_m: 0.45,
                            hub_radius_m: 0.08,
                            num_blades: 2,
                            rpm: 4500.0,
                            pitch_deg_at_75pct: 22.0,
                            chord_m: 0.06,
                        }),
                        jet: None,
                    },
                },
            ],
        }
    }

    fn wing_component(name: &str) -> AircraftComponent {
        AircraftComponent {
            name: name.to_string(),
            kind: ComponentKind::Wing,
            material: None,
            params: ComponentParams::Wing {
                span_m: 10.0,
                root_chord_m: 1.5,
                tip_chord_m: 1.0,
                thickness_ratio: 0.12,
                span_stations: 9,
                chord_points: 24,
                sweep_deg: 0.0,
                dihedral_deg: 0.0,
            },
        }
    }

    fn fuselage_component(name: &str) -> AircraftComponent {
        AircraftComponent {
            name: name.to_string(),
            kind: ComponentKind::Fuselage,
            material: None,
            params: ComponentParams::Fuselage {
                length_m: 6.0,
                max_radius_m: 0.8,
                axial_stations: 13,
                radial_points: 24,
            },
        }
    }

    fn propeller_numbers() -> PropellerNumbers {
        PropellerNumbers {
            radius_m: 0.45,
            hub_radius_m: 0.08,
            num_blades: 2,
            rpm: 4500.0,
            pitch_deg_at_75pct: 22.0,
            chord_m: 0.06,
        }
    }

    fn jet_numbers() -> JetNumbers {
        JetNumbers {
            thrust_n: 5000.0,
            exhaust_velocity_m_s: 300.0,
        }
    }

    fn engine_component(
        name: &str,
        engine_kind: EngineKind,
        propeller: Option<PropellerNumbers>,
        jet: Option<JetNumbers>,
    ) -> AircraftComponent {
        AircraftComponent {
            name: name.to_string(),
            kind: ComponentKind::Engine,
            material: None,
            params: ComponentParams::Engine {
                engine_kind,
                housing: NacelleNumbers {
                    length_m: 2.0,
                    outer_radius_m: 0.6,
                    inner_radius_m: 0.45,
                    axial_stations: 6,
                    radial_points: 24,
                },
                position: [0.0, 0.0, 0.0],
                propeller,
                jet,
            },
        }
    }

    #[test]
    fn assembly_serde_round_trips() {
        let assembly = trainer_assembly();
        let json =
            serde_json::to_string(&assembly).expect("serialization should succeed");
        assert!(json.contains("\"kind\":\"wing\""));
        let parsed: AircraftAssembly =
            serde_json::from_str(&json).expect("deserialization should succeed");
        assert_eq!(parsed, assembly);
    }

    #[test]
    fn propeller_numbers_defaults_match_propeller_config() {
        let parsed: PropellerNumbers = serde_json::from_str(
            r#"{"radius_m":0.45,"num_blades":2,"rpm":4500.0}"#,
        )
        .expect("deserialization should succeed");
        assert_eq!(parsed.hub_radius_m, 0.08);
        assert_eq!(parsed.pitch_deg_at_75pct, 22.0);
        assert_eq!(parsed.chord_m, 0.06);
    }

    #[test]
    fn validate_rejects_duplicate_names() {
        let assembly = AircraftAssembly {
            name: "trainer".to_string(),
            components: vec![wing_component("wing"), wing_component("wing")],
        };
        assert!(matches!(
            assembly.validate(),
            Err(AircraftError::DuplicateComponentName(name)) if name == "wing"
        ));
    }

    #[test]
    fn validate_rejects_empty_names() {
        let empty_assembly_name = AircraftAssembly {
            name: String::new(),
            components: vec![wing_component("wing")],
        };
        assert!(matches!(
            empty_assembly_name.validate(),
            Err(AircraftError::EmptyName)
        ));

        let empty_component_name = AircraftAssembly {
            name: "trainer".to_string(),
            components: vec![wing_component("")],
        };
        assert!(matches!(
            empty_component_name.validate(),
            Err(AircraftError::EmptyComponentName)
        ));
    }

    #[test]
    fn validate_rejects_empty_component_list() {
        let assembly = AircraftAssembly {
            name: "trainer".to_string(),
            components: vec![],
        };
        assert!(matches!(
            assembly.validate(),
            Err(AircraftError::NoComponents)
        ));
    }

    #[test]
    fn validate_rejects_kind_params_mismatch() {
        let mut component = fuselage_component("main_wing");
        component.kind = ComponentKind::Wing;
        let assembly = AircraftAssembly {
            name: "trainer".to_string(),
            components: vec![component],
        };
        assert!(matches!(
            assembly.validate(),
            Err(AircraftError::KindParamsMismatch(name, ComponentKind::Wing, "fuselage"))
                if name == "main_wing"
        ));
    }

    #[test]
    fn validate_rejects_bad_engines() {
        let propeller_with_jet = AircraftAssembly {
            name: "trainer".to_string(),
            components: vec![engine_component(
                "engine_left",
                EngineKind::Propeller,
                None,
                Some(jet_numbers()),
            )],
        };
        assert!(matches!(
            propeller_with_jet.validate(),
            Err(AircraftError::BadPropellerEngine(name)) if name == "engine_left"
        ));

        let propeller_with_both = AircraftAssembly {
            name: "trainer".to_string(),
            components: vec![engine_component(
                "engine_left",
                EngineKind::Propeller,
                Some(propeller_numbers()),
                Some(jet_numbers()),
            )],
        };
        assert!(matches!(
            propeller_with_both.validate(),
            Err(AircraftError::BadPropellerEngine(name)) if name == "engine_left"
        ));

        let jet_with_propeller = AircraftAssembly {
            name: "trainer".to_string(),
            components: vec![engine_component(
                "engine_left",
                EngineKind::Jet,
                Some(propeller_numbers()),
                None,
            )],
        };
        assert!(matches!(
            jet_with_propeller.validate(),
            Err(AircraftError::BadJetEngine(name)) if name == "engine_left"
        ));
    }

    /// A placement that is not a point is refused by name.
    ///
    /// Nothing checked the engine's `position`, so a NaN there put every housing
    /// vertex at NaN: the view went empty and the build report still claimed the
    /// component had been placed. A nacelle now states one too, so both are held
    /// to the same rule - a coordinate that is not finite is an error, never a
    /// silent fall back to the datum.
    #[test]
    fn a_non_finite_placement_is_refused_by_name() {
        let mut engine = engine_component("engine_left", EngineKind::Propeller, Some(propeller_numbers()), None);
        if let ComponentParams::Engine { position, .. } = &mut engine.params {
            *position = [0.0, f64::NAN, 0.0];
        }
        let assembly = AircraftAssembly {
            name: "trainer".to_string(),
            components: vec![engine],
        };
        match assembly.validate() {
            Err(AircraftError::BadPlacement(name, at)) => {
                assert_eq!(name, "engine_left");
                assert!(at[1].is_nan());
            }
            other => panic!("expected BadPlacement, got {other:?}"),
        }

        let nacelle = AircraftComponent {
            name: "nacelle_left".to_string(),
            kind: ComponentKind::Nacelle,
            params: ComponentParams::Nacelle {
                length_m: 2.0,
                outer_radius_m: 0.6,
                inner_radius_m: 0.45,
                axial_stations: 6,
                radial_points: 24,
                position: Some([f64::INFINITY, 0.0, 0.0]),
            },
            material: None,
        };
        let assembly = AircraftAssembly {
            name: "twin".to_string(),
            components: vec![nacelle],
        };
        assert!(matches!(
            assembly.validate(),
            Err(AircraftError::BadPlacement(name, _)) if name == "nacelle_left"
        ));

        // A nacelle with no position is valid: the field is optional so an old
        // assembly still parses and validates.
        let bare = AircraftComponent {
            name: "nacelle_left".to_string(),
            kind: ComponentKind::Nacelle,
            params: ComponentParams::Nacelle {
                length_m: 2.0,
                outer_radius_m: 0.6,
                inner_radius_m: 0.45,
                axial_stations: 6,
                radial_points: 24,
                position: None,
            },
            material: None,
        };
        let assembly = AircraftAssembly {
            name: "twin".to_string(),
            components: vec![bare],
        };
        assert!(assembly.validate().is_ok());
    }

    #[test]
    fn aircraft_to_view_point_is_the_one_frame_mapping() {
        // Aircraft frame: x forward, y span, z up; origin at the wing root
        // quarter-chord. View frame: x aft from the leading edge, y up, z span.
        let mapped = aircraft_to_view_point(1.6, [0.5, 2.5, -0.25]);
        assert_eq!(mapped, [0.4 - 0.5, -0.25, 2.5]);
        // A point at the aircraft origin lands at the quarter-chord, on the
        // wing plane and centreline.
        assert_eq!(aircraft_to_view_point(1.6, [0.0, 0.0, 0.0]), [0.4, 0.0, 0.0]);
    }

    #[test]
    fn new_component_kinds_validate_and_round_trip() {
        let assembly = AircraftAssembly {
            name: "expanded".to_string(),
            components: vec![
                AircraftComponent {
                    name: "tail".to_string(),
                    kind: ComponentKind::Tailplane,
                    material: None,
                    params: ComponentParams::Tailplane {
                        span_m: 3.0,
                        root_chord_m: 0.8,
                        tip_chord_m: 0.5,
                        thickness_ratio: 0.1,
                        span_stations: 7,
                        chord_points: 16,
                        sweep_deg: 5.0,
                        dihedral_deg: 0.0,
                        position: Some([-2.5, 0.0, 0.1]),
                        rotation_euler_deg: Some([0.0, 0.0, 0.0]),
                    },
                },
                AircraftComponent {
                    name: "aileron_right".to_string(),
                    kind: ComponentKind::ControlSurface,
                    material: None,
                    params: ComponentParams::ControlSurface {
                        chord_fraction: 0.25,
                        span_fraction: 0.5,
                        deflection_deg: -15.0,
                        position: None,
                        rotation_euler_deg: None,
                    },
                },
                AircraftComponent {
                    name: "gear_nose".to_string(),
                    kind: ComponentKind::LandingGear,
                    material: None,
                    params: ComponentParams::LandingGear {
                        strut_length_m: 0.6,
                        wheel_radius_m: 0.18,
                        wheel_width_m: 0.1,
                        position: Some([0.8, 0.0, -0.6]),
                        rotation_euler_deg: None,
                    },
                },
                AircraftComponent {
                    name: "rotor".to_string(),
                    kind: ComponentKind::Rotor,
                    material: None,
                    params: ComponentParams::Rotor {
                        radius_m: 1.2,
                        hub_radius_m: 0.1,
                        num_blades: 3,
                        rpm: 2000.0,
                        pitch_deg_at_75pct: 18.0,
                        chord_m: 0.08,
                        position: Some([0.0, 0.0, 2.0]),
                        rotation_euler_deg: None,
                    },
                },
                AircraftComponent {
                    name: "canopy".to_string(),
                    kind: ComponentKind::Canopy,
                    material: None,
                    params: ComponentParams::Canopy {
                        length_m: 1.2,
                        max_radius_m: 0.3,
                        axial_stations: 8,
                        radial_points: 12,
                        position: Some([0.5, 0.0, 0.5]),
                        rotation_euler_deg: None,
                    },
                },
                AircraftComponent {
                    name: "fin".to_string(),
                    kind: ComponentKind::Fin,
                    material: None,
                    params: ComponentParams::Fin {
                        height_m: 1.0,
                        root_chord_m: 0.7,
                        tip_chord_m: 0.4,
                        thickness_ratio: 0.1,
                        span_stations: 6,
                        chord_points: 14,
                        sweep_deg: 20.0,
                        position: Some([-2.4, 0.0, 0.1]),
                        rotation_euler_deg: None,
                    },
                },
                AircraftComponent {
                    name: "winglet_right".to_string(),
                    kind: ComponentKind::Winglet,
                    material: None,
                    params: ComponentParams::Winglet {
                        height_m: 0.6,
                        root_chord_m: 0.4,
                        tip_chord_m: 0.2,
                        thickness_ratio: 0.1,
                        span_stations: 5,
                        chord_points: 12,
                        sweep_deg: 15.0,
                        position: Some([0.0, 5.0, 0.0]),
                        rotation_euler_deg: None,
                    },
                },
            ],
        };
        assembly.validate().expect("expanded assembly validates");
        let json = serde_json::to_string(&assembly).unwrap();
        let parsed: AircraftAssembly = serde_json::from_str(&json).unwrap();
        assert_eq!(parsed, assembly);
    }

    #[test]
    fn new_kind_bad_numbers_are_refused_by_name() {
        // Out-of-range deflection.
        let mut component = AircraftComponent {
            name: "elevator".to_string(),
            kind: ComponentKind::ControlSurface,
            material: None,
            params: ComponentParams::ControlSurface {
                chord_fraction: 0.3,
                span_fraction: 1.0,
                deflection_deg: 120.0,
                position: None,
                rotation_euler_deg: None,
            },
        };
        let assembly = AircraftAssembly {
            name: "bad".to_string(),
            components: vec![component.clone()],
        };
        assert!(matches!(
            assembly.validate(),
            Err(AircraftError::BadComponentNumber { field: "deflection_deg", .. })
        ));
        // Kind/params mismatch.
        component.kind = ComponentKind::Tailplane;
        let assembly = AircraftAssembly {
            name: "bad".to_string(),
            components: vec![component],
        };
        assert!(matches!(
            assembly.validate(),
            Err(AircraftError::KindParamsMismatch(_, ComponentKind::Tailplane, "control_surface"))
        ));
    }

    #[test]
    fn first_wing_and_first_engine_finders() {
        let assembly = trainer_assembly();
        assert_eq!(
            assembly.first_wing().map(|component| component.name.as_str()),
            Some("main_wing")
        );
        assert_eq!(
            assembly.first_engine().map(|component| component.name.as_str()),
            Some("engine_left")
        );

        let no_wing = AircraftAssembly {
            name: "trainer".to_string(),
            components: vec![fuselage_component("fuselage")],
        };
        assert!(no_wing.first_wing().is_none());
    }
    #[test]
    fn rocket_and_drone_components_default_round_trip_and_refuse_bad_numbers() {
        let assembly: AircraftAssembly = serde_json::from_str(
            r#"{"name":"vehicles","components":[
                {"name":"rocket","kind":"rocket","params":{"kind":"rocket"}},
                {"name":"drone","kind":"drone","params":{"kind":"drone","arm_span_m":0.5,
                 "position":[0.0,2.0,0.5]}}
            ]}"#,
        )
        .unwrap();
        assembly.validate().unwrap();
        let json = serde_json::to_string(&assembly).unwrap();
        let back: AircraftAssembly = serde_json::from_str(&json).unwrap();
        assert_eq!(back, assembly);
        assert_eq!(back.components[1].params.declared_position(), Some([0.0, 2.0, 0.5]));
        for (params, field) in [
            (r#"{"kind":"rocket","fin_count":5}"#, "fin_count"),
            (r#"{"kind":"rocket","nose_length_m":2.0}"#, "nose_length_m"),
            (r#"{"kind":"rocket","motor_mount_outer_diameter_m":0.2}"#,
             "motor_mount_outer_diameter_m"),
            (r#"{"kind":"drone","arm_span_m":-1.0}"#, "arm_span_m"),
            (r#"{"kind":"drone","rotor_blades":0}"#, "rotor_blades"),
        ] {
            let kind = if params.contains("rocket") { "rocket" } else { "drone" };
            let bad: AircraftAssembly = serde_json::from_str(&format!(
                r#"{{"name":"x","components":[{{"name":"v","kind":"{kind}","params":{params}}}]}}"#
            ))
            .unwrap();
            assert!(
                matches!(bad.validate(),
                    Err(AircraftError::BadComponentNumber { field: f, .. }) if f == field),
                "{params} should refuse field {field}, got {:?}",
                bad.validate()
            );
        }
    }
}
