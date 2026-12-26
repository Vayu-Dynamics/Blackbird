// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Inspector parametric editing model (2026-12-24 UI loop).
//!
//! Pure, headless-testable: field descriptors for the selected aircraft
//! component and a transactional `apply_edit` that validates before it
//! commits, so a refused edit leaves the scene byte-identical. Wing
//! planform fields go through `blackbird_core::set_design_parameter`
//! (the same authority design studies use, so the edited numbers are
//! exactly what the VLM consumes); fuselage/nacelle dimensions are
//! applied directly and re-validated with `AircraftAssembly::validate`.
//! Rocket/drone vehicle components edit the same way: their domains
//! mirror the CAD builders in core validation, so an edit that passes
//! here builds real geometry in the viewport (which rebuilds on edit).
//! Other component kinds are read-only here and say so.

use blackbird_core::aircraft::ComponentParams;
use blackbird_core::CaseScene;

/// One editable numeric field of a component.
#[derive(Clone, Debug, PartialEq)]
pub struct InspectorField {
    pub key: &'static str,
    pub label: &'static str,
    pub unit: &'static str,
    pub value: f64,
    /// Slider/drag range for the UI; `apply_edit` enforces the real
    /// domain, this is only the comfortable editing band.
    pub min: f64,
    pub max: f64,
}

fn field(
    key: &'static str,
    label: &'static str,
    unit: &'static str,
    value: f64,
    min: f64,
    max: f64,
) -> InspectorField {
    InspectorField { key, label, unit, value, min, max }
}

/// Editable fields for `component` in the scene's assembly.
/// Empty when the scene has no assembly, the component is unknown, or
/// its kind is read-only in the inspector (see module docs).
pub fn inspector_fields(scene: &CaseScene, component: &str) -> Vec<InspectorField> {
    let Some(assembly) = &scene.aircraft else { return Vec::new() };
    let Some(comp) = assembly.components.iter().find(|c| c.name == component) else {
        return Vec::new();
    };
    match &comp.params {
        ComponentParams::Wing {
            span_m,
            root_chord_m,
            tip_chord_m,
            sweep_deg,
            dihedral_deg,
            ..
        } => vec![
            field("span_m", "Span", "m", *span_m, 0.1, (span_m * 3.0).max(30.0)),
            field("root_chord_m", "Root chord", "m", *root_chord_m, 0.01, (root_chord_m * 3.0).max(5.0)),
            field("tip_chord_m", "Tip chord", "m", *tip_chord_m, 0.0, (tip_chord_m * 3.0).max(5.0)),
            field("sweep_deg", "Sweep", "°", *sweep_deg, -45.0, 60.0),
            field("dihedral_deg", "Dihedral", "°", *dihedral_deg, -20.0, 30.0),
        ],
        ComponentParams::Fuselage { length_m, max_radius_m, .. } => vec![
            field("length_m", "Length", "m", *length_m, 0.1, (length_m * 3.0).max(60.0)),
            field("max_radius_m", "Max radius", "m", *max_radius_m, 0.01, (max_radius_m * 3.0).max(5.0)),
        ],
        ComponentParams::Nacelle { length_m, outer_radius_m, inner_radius_m, .. } => vec![
            field("length_m", "Length", "m", *length_m, 0.05, (length_m * 3.0).max(10.0)),
            field("outer_radius_m", "Outer radius", "m", *outer_radius_m, 0.01, (outer_radius_m * 3.0).max(3.0)),
            field("inner_radius_m", "Inner radius", "m", *inner_radius_m, 0.0, (inner_radius_m * 3.0).max(3.0)),
        ],
        ComponentParams::Rocket {
            length_m, body_diameter_m, nose_length_m, fin_count,
            fin_root_chord_m, fin_tip_chord_m, fin_span_m, motor_mount_length_m, ..
        } => vec![
            field("length_m", "Length", "m", *length_m, 0.05, (length_m * 3.0).max(10.0)),
            field("body_diameter_m", "Body diameter", "m", *body_diameter_m, 0.005, (body_diameter_m * 3.0).max(1.0)),
            field("nose_length_m", "Nose length", "m", *nose_length_m, 0.005, (nose_length_m * 3.0).max(3.0)),
            field("fin_count", "Fin count (3 or 4)", "", *fin_count as f64, 3.0, 4.0),
            field("fin_root_chord_m", "Fin root chord", "m", *fin_root_chord_m, 0.005, (fin_root_chord_m * 3.0).max(2.0)),
            field("fin_tip_chord_m", "Fin tip chord", "m", *fin_tip_chord_m, 0.005, (fin_tip_chord_m * 3.0).max(2.0)),
            field("fin_span_m", "Fin span", "m", *fin_span_m, 0.005, (fin_span_m * 3.0).max(2.0)),
            field("motor_mount_length_m", "Motor mount length", "m", *motor_mount_length_m, 0.005, (motor_mount_length_m * 3.0).max(3.0)),
        ],
        ComponentParams::Drone {
            body_length_m, body_radius_m, arm_span_m, motor_radius_m,
            rotor_radius_m, rotor_pitch_deg, battery_mass_kg, ..
        } => vec![
            field("body_length_m", "Body length", "m", *body_length_m, 0.02, (body_length_m * 3.0).max(2.0)),
            field("body_radius_m", "Body radius", "m", *body_radius_m, 0.005, (body_radius_m * 3.0).max(0.5)),
            field("arm_span_m", "Arm span (centre to motor)", "m", *arm_span_m, 0.02, (arm_span_m * 3.0).max(3.0)),
            field("motor_radius_m", "Motor radius", "m", *motor_radius_m, 0.002, (motor_radius_m * 3.0).max(0.2)),
            field("rotor_radius_m", "Rotor radius", "m", *rotor_radius_m, 0.01, (rotor_radius_m * 3.0).max(1.0)),
            field("rotor_pitch_deg", "Rotor pitch", "°", *rotor_pitch_deg, 1.0, 45.0),
            field("battery_mass_kg", "Battery mass (estimate)", "kg", *battery_mass_kg, 0.0, (battery_mass_kg * 3.0).max(2.0)),
        ],
        _ => Vec::new(),
    }
}

/// Why a component has no editable fields, for the inspector to show
/// instead of an empty card. `None` when it is editable.
pub fn read_only_reason(scene: &CaseScene, component: &str) -> Option<String> {
    if !inspector_fields(scene, component).is_empty() {
        return None;
    }
    let Some(assembly) = &scene.aircraft else {
        return Some("This scene has no aircraft assembly to edit.".to_string());
    };
    match assembly.components.iter().find(|c| c.name == component) {
        None => Some(format!(
            "'{component}' is a display body, not an assembly component; \
             parametric editing needs a scene component (wing, fuselage, nacelle, rocket, drone)."
        )),
        Some(comp) => Some(format!(
            "{:?} components are read-only in the inspector for now; \
             wing, fuselage, nacelle, rocket and drone dimensions are editable.",
            comp.kind
        )),
    }
}

/// Apply one inspector edit transactionally: on any refusal the scene
/// is unchanged and the error names the component, field and reason.
pub fn apply_edit(
    scene: &mut CaseScene,
    component: &str,
    key: &str,
    value: f64,
) -> Result<(), String> {
    if !value.is_finite() {
        return Err(format!(
            "inspector: {component}.{key} = {value} is not finite; edit refused, scene unchanged"
        ));
    }
    let assembly = scene
        .aircraft
        .as_mut()
        .ok_or_else(|| "inspector: scene has no aircraft assembly to edit".to_string())?;
    // Transactional: edit a clone, validate, then commit.
    let mut next = assembly.clone();
    let comp = next
        .components
        .iter_mut()
        .find(|c| c.name == component)
        .ok_or_else(|| format!("inspector: component '{component}' is not in the assembly"))?;
    match &mut comp.params {
        ComponentParams::Wing { .. } => {
            // set_design_parameter writes without bound-checking (the
            // study runner validates per sample); the inspector must
            // refuse an impossible planform itself.
            let bad = match key {
                "span_m" | "root_chord_m" | "thickness_ratio" => value <= 0.0,
                "tip_chord_m" => value < 0.0,
                _ => false,
            };
            if bad {
                return Err(format!(
                    "inspector: {component}.{key} = {value} is not a physical planform \
                     dimension; scene unchanged"
                ));
            }
            blackbird_core::set_design_parameter(&mut next, component, key, value)
                .map_err(|e| format!("inspector: {} ({})", e.message, e.code))?;
            let issues = blackbird_core::validate_sample_geometry(&next);
            if let Some(issue) = issues.first() {
                return Err(format!(
                    "inspector: {} ({}); scene unchanged",
                    issue.message, issue.code
                ));
            }
        }
        ComponentParams::Fuselage { length_m, max_radius_m, .. } => {
            let slot = match key {
                "length_m" => length_m,
                "max_radius_m" => max_radius_m,
                other => {
                    return Err(format!(
                        "inspector: fuselage has no editable field '{other}' \
                         (length_m, max_radius_m)"
                    ))
                }
            };
            if value <= 0.0 {
                return Err(format!(
                    "inspector: {component}.{key} must be positive, got {value}; scene unchanged"
                ));
            }
            *slot = value;
        }
        ComponentParams::Nacelle { length_m, outer_radius_m, inner_radius_m, .. } => {
            match key {
                "length_m" | "outer_radius_m" if value <= 0.0 => {
                    return Err(format!(
                        "inspector: {component}.{key} must be positive, got {value}; scene unchanged"
                    ))
                }
                "inner_radius_m" if value < 0.0 || value >= *outer_radius_m => {
                    return Err(format!(
                        "inspector: {component}.inner_radius_m must be in [0, outer_radius_m={}), \
                         got {value}; scene unchanged",
                        *outer_radius_m
                    ))
                }
                _ => {}
            }
            let slot = match key {
                "length_m" => length_m,
                "outer_radius_m" => outer_radius_m,
                "inner_radius_m" => inner_radius_m,
                other => {
                    return Err(format!(
                        "inspector: nacelle has no editable field '{other}' \
                         (length_m, outer_radius_m, inner_radius_m)"
                    ))
                }
            };
            *slot = value;
        }
        ComponentParams::Rocket {
            length_m, body_diameter_m, nose_length_m, fin_count,
            fin_root_chord_m, fin_tip_chord_m, fin_span_m, motor_mount_length_m, ..
        } => {
            if key == "fin_count" {
                if value != 3.0 && value != 4.0 {
                    return Err(format!(
                        "inspector: {component}.fin_count must be 3 or 4, got {value}; scene unchanged"
                    ));
                }
                *fin_count = value as usize;
            } else {
                let slot = match key {
                    "length_m" => length_m,
                    "body_diameter_m" => body_diameter_m,
                    "nose_length_m" => nose_length_m,
                    "fin_root_chord_m" => fin_root_chord_m,
                    "fin_tip_chord_m" => fin_tip_chord_m,
                    "fin_span_m" => fin_span_m,
                    "motor_mount_length_m" => motor_mount_length_m,
                    other => return Err(format!(
                        "inspector: rocket has no editable field '{other}' \
                         (length_m, body_diameter_m, nose_length_m, fin_count, \
                         fin_root_chord_m, fin_tip_chord_m, fin_span_m, motor_mount_length_m)"
                    )),
                };
                if value <= 0.0 {
                    return Err(format!(
                        "inspector: {component}.{key} must be positive, got {value}; scene unchanged"
                    ));
                }
                *slot = value;
            }
        }
        ComponentParams::Drone {
            body_length_m, body_radius_m, arm_span_m, motor_radius_m,
            rotor_radius_m, rotor_pitch_deg, battery_mass_kg, ..
        } => {
            let slot = match key {
                "body_length_m" => body_length_m,
                "body_radius_m" => body_radius_m,
                "arm_span_m" => arm_span_m,
                "motor_radius_m" => motor_radius_m,
                "rotor_radius_m" => rotor_radius_m,
                "rotor_pitch_deg" => rotor_pitch_deg,
                "battery_mass_kg" => battery_mass_kg,
                other => return Err(format!(
                    "inspector: drone has no editable field '{other}' \
                     (body_length_m, body_radius_m, arm_span_m, motor_radius_m, \
                     rotor_radius_m, rotor_pitch_deg, battery_mass_kg)"
                )),
            };
            let bad = if key == "battery_mass_kg" { value < 0.0 } else { value <= 0.0 };
            if bad {
                return Err(format!(
                    "inspector: {component}.{key} = {value} is not a physical drone \
                     dimension; scene unchanged"
                ));
            }
            *slot = value;
        }
        _ => {
            return Err(format!(
                "inspector: '{component}' is read-only in the inspector; scene unchanged"
            ))
        }
    }
    next.validate()
        .map_err(|e| format!("inspector: edit refused by assembly validation: {e}; scene unchanged"))?;
    *assembly = next;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use blackbird_core::aircraft::{AircraftAssembly, AircraftComponent, ComponentKind};

    fn scene_with_assembly() -> CaseScene {
        let mut scene = CaseScene::first_flight_naca0012_scene().unwrap();
        scene.aircraft = Some(AircraftAssembly {
            name: "trainer".to_string(),
            components: vec![
                AircraftComponent {
                    name: "wing".to_string(),
                    kind: ComponentKind::Wing,
                    material: None,
                    params: ComponentParams::Wing {
                        span_m: 10.0,
                        root_chord_m: 1.5,
                        tip_chord_m: 1.0,
                        thickness_ratio: 0.12,
                        span_stations: 21,
                        chord_points: 65,
                        sweep_deg: 0.0,
                        dihedral_deg: 2.0,
                    },
                },
                AircraftComponent {
                    name: "fuselage".to_string(),
                    kind: ComponentKind::Fuselage,
                    material: None,
                    params: ComponentParams::Fuselage {
                        length_m: 8.0,
                        max_radius_m: 0.6,
                        axial_stations: 25,
                        radial_points: 24,
                    },
                },
            ],
        });
        scene
    }

    #[test]
    fn wing_and_fuselage_fields_are_offered_others_read_only() {
        let scene = scene_with_assembly();
        let wing = inspector_fields(&scene, "wing");
        assert_eq!(wing.len(), 5);
        assert_eq!(wing[0].key, "span_m");
        assert_eq!(wing[0].value, 10.0);
        assert_eq!(inspector_fields(&scene, "fuselage").len(), 2);
        assert!(read_only_reason(&scene, "wing").is_none());
        assert!(read_only_reason(&scene, "ghost").unwrap().contains("display body"));
    }

    #[test]
    fn span_edit_changes_scene_hash_and_round_trips() {
        let mut scene = scene_with_assembly();
        let before = scene.canonical_hash().unwrap();
        apply_edit(&mut scene, "wing", "span_m", 12.5).unwrap();
        assert_ne!(scene.canonical_hash().unwrap(), before);
        assert_eq!(inspector_fields(&scene, "wing")[0].value, 12.5);
        // Save -> load preserves the edited value.
        let json = serde_json::to_string(&scene).unwrap();
        let back = CaseScene::from_json_str(&json).unwrap();
        assert_eq!(inspector_fields(&back, "wing")[0].value, 12.5);
    }

    #[test]
    fn refused_edits_leave_scene_unchanged() {
        let mut scene = scene_with_assembly();
        let before = scene.canonical_hash().unwrap();
        for (comp, key, value) in [
            ("wing", "span_m", f64::NAN),
            ("wing", "span_m", -1.0),
            ("wing", "nonsense", 1.0),
            ("fuselage", "max_radius_m", 0.0),
            ("fuselage", "length_m", -3.0),
            ("ghost", "span_m", 5.0),
        ] {
            let err = apply_edit(&mut scene, comp, key, value).unwrap_err();
            assert!(err.contains("inspector"), "{comp}.{key}: {err}");
            assert_eq!(scene.canonical_hash().unwrap(), before, "{comp}.{key} mutated scene");
        }
    }

    #[test]
    fn rocket_and_drone_edits_apply_and_refuse_transactionally() {
        let mut scene = scene_with_assembly();
        scene.aircraft.as_mut().unwrap().components.extend(
            serde_json::from_value::<Vec<blackbird_core::aircraft::AircraftComponent>>(
                serde_json::json!([
                    {"name":"rocket","kind":"rocket","params":{"kind":"rocket"}},
                    {"name":"drone","kind":"drone","params":{"kind":"drone"}}
                ]),
            )
            .unwrap(),
        );
        assert_eq!(inspector_fields(&scene, "rocket").len(), 8);
        assert_eq!(inspector_fields(&scene, "drone").len(), 7);
        apply_edit(&mut scene, "rocket", "length_m", 1.6).unwrap();
        apply_edit(&mut scene, "rocket", "fin_count", 3.0).unwrap();
        apply_edit(&mut scene, "drone", "arm_span_m", 0.55).unwrap();
        let fields = inspector_fields(&scene, "drone");
        assert_eq!(fields.iter().find(|f| f.key == "arm_span_m").unwrap().value, 0.55);
        let before = scene.canonical_hash().unwrap();
        for (comp, key, value) in [
            ("rocket", "nose_length_m", 2.0),
            ("rocket", "fin_count", 5.0),
            ("rocket", "body_diameter_m", -0.1),
            ("drone", "arm_span_m", 0.0),
            ("drone", "rotor_radius_m", 0.01),
            ("drone", "nonsense", 1.0),
        ] {
            let err = apply_edit(&mut scene, comp, key, value).unwrap_err();
            assert!(err.contains("inspector"), "{comp}.{key}: {err}");
            assert_eq!(scene.canonical_hash().unwrap(), before, "{comp}.{key} mutated scene");
        }
    }

    #[test]
    fn fuselage_length_edit_applies() {
        let mut scene = scene_with_assembly();
        apply_edit(&mut scene, "fuselage", "length_m", 9.25).unwrap();
        let fields = inspector_fields(&scene, "fuselage");
        assert_eq!(fields[0].value, 9.25);
    }
}
