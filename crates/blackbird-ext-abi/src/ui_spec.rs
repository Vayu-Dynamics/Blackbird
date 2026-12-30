// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! The declarative UI a mod describes, and the 3D overlay it returns.
//!
//! A mod never touches `egui` or `wgpu`. It describes widgets in data and
//! the host renders them with its own code. The reason is not stylistic:
//! a mod that could hand the renderer a buffer or a texture could hand it
//! a bad one, and a DLL compiled against a different `egui` version would
//! corrupt the frame instead of failing a check.
//!
//! [`UiOverlayOutput`] is the same idea for the viewport: positions,
//! triangles, per-vertex scalars, ribbon polylines and a colour LUT, all
//! plain arrays the host validates before it uploads anything.

use serde::{Deserialize, Serialize};

/// A panel a mod contributes.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct UiSpec {
    pub title: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub widgets: Vec<UiWidget>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub actions: Vec<UiAction>,
}

/// One widget. Every variant carries the `id` its value is read back
/// under, so a host never has to guess which control a value came from.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum UiWidget {
    Label {
        text: String,
    },
    /// A multi-line report, shown in a monospace block. This is how a mod
    /// shows numbers: the host renders them, the mod cannot style them.
    MonospaceReport {
        text: String,
    },
    SliderF64 {
        id: String,
        label: String,
        min: f64,
        max: f64,
        #[serde(default)]
        step: Option<f64>,
        value: f64,
    },
    IntDrag {
        id: String,
        label: String,
        min: i64,
        max: i64,
        value: i64,
    },
    Checkbox {
        id: String,
        label: String,
        value: bool,
    },
    Select {
        id: String,
        label: String,
        options: Vec<String>,
        selected: usize,
    },
    Button {
        id: String,
        label: String,
    },
    PlotXY {
        id: String,
        label: String,
        /// `[x, y]` pairs, in the mod's own units. The host draws axes.
        points: Vec<[f64; 2]>,
    },
    Table {
        id: String,
        label: String,
        columns: Vec<String>,
        rows: Vec<Vec<String>>,
    },
}

impl UiWidget {
    /// The widget's id, when it has one.
    pub fn id(&self) -> Option<&str> {
        match self {
            UiWidget::Label { .. } | UiWidget::MonospaceReport { .. } => None,
            UiWidget::SliderF64 { id, .. }
            | UiWidget::IntDrag { id, .. }
            | UiWidget::Checkbox { id, .. }
            | UiWidget::Select { id, .. }
            | UiWidget::Button { id, .. }
            | UiWidget::PlotXY { id, .. }
            | UiWidget::Table { id, .. } => Some(id),
        }
    }
}

/// A button that calls back into a capability.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct UiAction {
    pub id: String,
    pub label: String,
    /// Capability address to invoke, for example
    /// `mcp_tool:user.my_mod.sweep`.
    pub capability: String,
    #[serde(default)]
    pub args: serde_json::Value,
}

impl UiSpec {
    /// Refuses a spec the host cannot render, naming the field.
    ///
    /// Cheap by design — this runs on every frame a mod panel is drawn.
    pub fn validate(&self) -> Result<(), String> {
        if self.title.trim().is_empty() {
            return Err("ui_spec.title is empty".to_string());
        }
        let mut seen: Vec<&str> = Vec::new();
        for (i, w) in self.widgets.iter().enumerate() {
            if let Some(id) = w.id() {
                if id.trim().is_empty() {
                    return Err(format!("ui_spec.widgets[{i}] has an empty id"));
                }
                if seen.contains(&id) {
                    return Err(format!(
                        "ui_spec.widgets[{i}] id `{id}` is used twice: widget ids are read back \
                         by name, so they must be unique inside a panel"
                    ));
                }
                seen.push(id);
            }
            match w {
                UiWidget::SliderF64 {
                    id,
                    min,
                    max,
                    step,
                    value,
                    ..
                } => {
                    if !(min.is_finite() && max.is_finite() && value.is_finite()) {
                        return Err(format!(
                            "ui_spec.widget `{id}`: min/max/value must be finite (got \
                             {min}, {max}, {value})"
                        ));
                    }
                    // Both are finite by the check above, so `>=` and
                    // "not below" are the same set: a NaN cannot reach here.
                    if min >= max {
                        return Err(format!(
                            "ui_spec.widget `{id}`: min {min} is not below max {max}"
                        ));
                    }
                    // The host seeds its state from the raw
                    // declared value, then egui's DragValue
                    // clamps it silently into min..=max, so
                    // an out-of-range value loses the
                    // declared default without a word. The
                    // value is finite by the check above and
                    // the bounds are inclusive: value == min
                    // and value == max are legal.
                    if value < min || value > max {
                        return Err(format!(
                            "ui_spec.widget `{id}`: value {value} is outside the \
                             range {min}..={max}"
                        ));
                    }
                    // The host passes step as the egui
                    // DragValue speed, whose contract is
                    // finite and greater than zero: zero is
                    // a dead drag, negative inverts it, NaN
                    // slams the value to max, and infinity
                    // loses it. No upper bound: a step
                    // larger than the range is coarse, not
                    // invalid.
                    if let Some(step) = step {
                        if !(step.is_finite() && *step > 0.0) {
                            return Err(format!(
                                "ui_spec.widget `{id}`: step must be finite and greater \
                                 than zero (got {step})"
                            ));
                        }
                    }
                }
                UiWidget::Select {
                    id,
                    options,
                    selected,
                    ..
                } => {
                    if options.is_empty() {
                        return Err(format!("ui_spec.widget `{id}`: a select needs options"));
                    }
                    if *selected >= options.len() {
                        return Err(format!(
                            "ui_spec.widget `{id}`: selected {selected} is past the {} options",
                            options.len()
                        ));
                    }
                    // The host renders each option as a
                    // selectable label and reads the value
                    // back as the option string, defaulting
                    // to "" when nothing is stored, so a
                    // blank option is an empty row whose
                    // readback matches no selection.
                    // Refuse it by id and index, mirroring
                    // the blank widget-id refusal.
                    for (o, option) in options.iter().enumerate() {
                        if option.trim().is_empty() {
                            return Err(format!("ui_spec.widget `{id}`: options[{o}] is blank"));
                        }
                    }
                    // The host reads the value back as the
                    // option string itself and highlights
                    // every entry equal to the current
                    // value, so identical options are
                    // indistinguishable in the readback and
                    // both render selected. Exact-string
                    // identity, as the host compares.
                    let mut seen_options: Vec<&str> = Vec::new();
                    for option in options {
                        if seen_options.contains(&option.as_str()) {
                            return Err(format!(
                                "ui_spec.widget `{id}`: option `{option}` is used twice: \
                                 the value is read back as the option string, so options \
                                 must be distinct"
                            ));
                        }
                        seen_options.push(option);
                    }
                }
                UiWidget::IntDrag {
                    id,
                    min,
                    max,
                    value,
                    ..
                } => {
                    if !(min < max) {
                        return Err(format!(
                            "ui_spec.widget `{id}`: min {min} is not below max {max}"
                        ));
                    }
                    // The host seeds its state from the raw
                    // declared value, then egui's DragValue
                    // clamps it silently into min..=max, so
                    // an out-of-range value loses the
                    // declared default without a word. The
                    // bounds are inclusive: value == min and
                    // value == max are legal.
                    if value < min || value > max {
                        return Err(format!(
                            "ui_spec.widget `{id}`: value {value} is outside the \
                             range {min}..={max}"
                        ));
                    }
                }
                UiWidget::PlotXY { id, points, .. } => {
                    // The host derives the plot range from
                    // the points with f64::min/max, which
                    // skip NaN, and hands the series to the
                    // styled plot: a NaN point vanishes
                    // silently and an infinite one
                    // stretches the axes past every real
                    // point. Refuse by id and index,
                    // mirroring the overlay position
                    // refusal. Empty and single-point plots
                    // stay legal: the host labels them.
                    for (p, point) in points.iter().enumerate() {
                        if !point.iter().all(|c| c.is_finite()) {
                            return Err(format!(
                                "ui_spec.widget `{id}`: points[{p}] is not finite \
                                 ({}, {})",
                                point[0], point[1]
                            ));
                        }
                    }
                }
                UiWidget::Table {
                    id, columns, rows, ..
                } => {
                    // The host renders the label over a
                    // grid of `columns.len().max(1)`; with
                    // no columns every row must be empty
                    // to pass the width check below, so
                    // the table carries no data and
                    // renders an empty grid silently.
                    // Refuse it by id, mirroring the
                    // select needs-options refusal. Empty
                    // rows with columns stay legal: the
                    // host labels them.
                    if columns.is_empty() {
                        return Err(format!("ui_spec.widget `{id}`: a table needs columns"));
                    }
                    let cols = columns.len();
                    for (r, row) in rows.iter().enumerate() {
                        if row.len() != cols {
                            return Err(format!(
                                "ui_spec.widget `{id}`: row {r} has {} cells but the table has \
                                 {cols} columns",
                                row.len()
                            ));
                        }
                    }
                }
                _ => {}
            }
        }
        // Actions get their own seen set, not the widget one
        // above: a Button widget whose id equals an action id
        // is the intended pairing, so only action-vs-action
        // reuse is a duplicate.
        let mut seen_actions: Vec<&str> = Vec::new();
        for (i, action) in self.actions.iter().enumerate() {
            // The action id is the key a Button widget matches
            // on, and widget ids are refused blank above, so a
            // blank action id can never match a button: the
            // action is dead as declared, refused by index
            // mirroring the widget refusal.
            if action.id.trim().is_empty() {
                return Err(format!("ui_spec.actions[{i}] has an empty id"));
            }
            // The host resolves a Button-to-action match
            // first-match by id, so a second action reusing an
            // id is shadowed by the first and the pairing is
            // ambiguous as declared: refuse the duplicate by
            // index, mirroring the widget wording.
            if seen_actions.contains(&action.id.as_str()) {
                return Err(format!(
                    "ui_spec.actions[{i}] id `{}` is used twice: a Button widget matches \
                     an action by id, so action ids must be unique inside a panel",
                    action.id
                ));
            }
            seen_actions.push(&action.id);
            if action.capability.trim().is_empty() {
                return Err(format!(
                    "ui_spec.actions `{}` has no `capability` to invoke",
                    action.id
                ));
            }
            // The capability is documented as a capability
            // address and the host passes it verbatim to the
            // registry, whose slots are keyed by
            // `capability_address(kind, id)` for a known kind
            // and a namespaced, charset-restricted id — so a
            // colon form that is not a well-formed address
            // (unknown kind, empty or unnamespaced id, bad
            // characters, whitespace padding) can never
            // resolve and the action is dead as declared. A
            // bare id (no colon) resolves by declaration id
            // or last segment, so it needs no kind prefix,
            // only the id character rules.
            let capability = action.capability.as_str();
            let malformed = |reason: String| {
                format!(
                    "ui_spec.actions `{}` capability `{capability}` is not a \
                     well-formed capability address: {reason}",
                    action.id
                )
            };
            if capability.chars().any(|c| c.is_whitespace()) {
                return Err(malformed(
                    "contains whitespace: name the capability exactly as declared, \
                     for example `mcp_tool:user.my_mod.sweep`"
                        .to_string(),
                ));
            }
            if capability.contains(':') {
                let (_, target_id) = crate::manifest::parse_capability_address(capability)
                    .map_err(|e| malformed(e.to_string()))?;
                if !target_id.contains('.') {
                    return Err(malformed(format!(
                        "the id `{target_id}` is not namespaced: build it as \
                         `<kind>:<namespace>.<name>`, for example \
                         `mcp_tool:user.my_mod.sweep`"
                    )));
                }
                if let Some(reason) = crate::manifest::id_chars_error(&target_id) {
                    return Err(malformed(format!("the id `{target_id}` {reason}")));
                }
            } else if let Some(reason) = crate::manifest::id_chars_error(capability) {
                return Err(malformed(format!("the id `{capability}` {reason}")));
            }
        }
        Ok(())
    }
}

/// A 3D contribution to the viewport.
///
/// Everything is plain arrays in the view frame (x streamwise, y up,
/// z spanwise), metres. The host validates shapes before uploading: a
/// triangle index past `positions.len()` used to be a GPU fault, and is
/// now a refusal naming the index.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct UiOverlayOutput {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub positions: Vec<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub triangles: Vec<[u32; 3]>,
    /// Per-vertex scalar, same length as `positions` when present.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub scalars: Vec<f32>,
    /// Polylines: `[x, y, z]` points, split by a NaN separator is *not*
    /// how these work — each ribbon is its own array.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ribbons: Vec<Vec<[f32; 3]>>,
    /// RGBA lookup table; 0 or 256 entries, applied to `scalars`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub colormap_lut: Vec<[u8; 4]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub report: Option<String>,
    /// Colour tint applied to `positions`/`triangles` when no scalars are
    /// supplied.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tint: Option<[u8; 4]>,
}

impl UiOverlayOutput {
    /// Refuses a malformed overlay, naming the first bad index.
    pub fn validate(&self) -> Result<(), String> {
        for (i, p) in self.positions.iter().enumerate() {
            if !p.iter().all(|c| c.is_finite()) {
                return Err(format!(
                    "overlay.positions[{i}] is not finite ({}, {}, {}): a non-finite vertex \
                     shears or disappears, and its scalar cannot be coloured",
                    p[0], p[1], p[2]
                ));
            }
        }
        let n = self.positions.len() as u32;
        for (i, t) in self.triangles.iter().enumerate() {
            for c in t {
                if *c >= n {
                    return Err(format!(
                        "overlay.triangles[{i}] references vertex {c} but there are only {n}"
                    ));
                }
            }
        }
        if !self.scalars.is_empty() && self.scalars.len() != self.positions.len() {
            return Err(format!(
                "overlay.scalars has {} values but positions has {}: one scalar per vertex",
                self.scalars.len(),
                self.positions.len()
            ));
        }
        if let Some(v) = self.scalars.iter().position(|s| !s.is_finite()) {
            return Err(format!("overlay.scalars[{v}] is not finite"));
        }
        if !self.colormap_lut.is_empty() && self.colormap_lut.len() != 256 {
            return Err(format!(
                "overlay.colormap_lut has {} entries: 256 (or none to use the view's own ramp)",
                self.colormap_lut.len()
            ));
        }
        for (i, r) in self.ribbons.iter().enumerate() {
            for (j, p) in r.iter().enumerate() {
                if !p.iter().all(|c| c.is_finite()) {
                    return Err(format!("overlay.ribbons[{i}][{j}] is not finite"));
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_spec_round_trips_through_json() {
        let spec = UiSpec {
            title: "My Mod".to_string(),
            widgets: vec![
                UiWidget::Label {
                    text: "hello".to_string(),
                },
                UiWidget::SliderF64 {
                    id: "alpha".to_string(),
                    label: "Alpha".to_string(),
                    min: -10.0,
                    max: 20.0,
                    step: Some(0.5),
                    value: 4.0,
                },
                UiWidget::PlotXY {
                    id: "polar".to_string(),
                    label: "Cl vs alpha".to_string(),
                    points: vec![[0.0, 0.0], [4.0, 0.44]],
                },
            ],
            actions: vec![UiAction {
                id: "run".to_string(),
                label: "Run".to_string(),
                capability: "mcp_tool:user.m.polar".to_string(),
                args: serde_json::json!({"n": 3}),
            }],
        };
        spec.validate().unwrap();
        let text = serde_json::to_string(&spec).unwrap();
        assert!(text.contains("\"kind\":\"slider_f64\""));
        let back: UiSpec = serde_json::from_str(&text).unwrap();
        assert_eq!(back, spec);
    }

    #[test]
    fn a_bad_widget_is_refused_by_its_id() {
        let mut spec = UiSpec {
            title: "t".to_string(),
            widgets: vec![UiWidget::SliderF64 {
                id: "alpha".to_string(),
                label: "a".to_string(),
                min: 5.0,
                max: 1.0,
                step: None,
                value: 2.0,
            }],
            actions: vec![],
        };
        assert!(spec.validate().unwrap_err().contains("is not below max"));

        spec.widgets[0] = UiWidget::Checkbox {
            id: "alpha".to_string(),
            label: "a".to_string(),
            value: true,
        };
        spec.widgets.push(UiWidget::Checkbox {
            id: "alpha".to_string(),
            label: "again".to_string(),
            value: false,
        });
        assert!(spec.validate().unwrap_err().contains("used twice"));

        spec.widgets.pop();
        spec.widgets[0] = UiWidget::Select {
            id: "s".to_string(),
            label: "s".to_string(),
            options: vec!["a".to_string()],
            selected: 4,
        };
        assert!(spec.validate().unwrap_err().contains("past the 1 options"));
        spec.title = String::new();
        assert!(spec.validate().unwrap_err().contains("title is empty"));
    }

    #[test]
    fn blank_ui_action_id_is_refused_at_validate() {
        // An action id is the key a Button widget matches on, and
        // widget ids are already refused blank, so a blank action
        // id can never be invoked: it is dead as declared and
        // must be refused by index, mirroring the widget refusal.
        let action = |id: &str| UiAction {
            id: id.to_string(),
            label: "Run".to_string(),
            capability: "mcp_tool:user.m.polar".to_string(),
            args: serde_json::Value::Null,
        };
        let spec_with = |actions: Vec<UiAction>| UiSpec {
            title: "t".to_string(),
            widgets: vec![],
            actions,
        };
        for blank in ["", "   ", "\t"] {
            let err = spec_with(vec![action(blank)]).validate().unwrap_err();
            assert!(
                err.contains("ui_spec.actions[0]") && err.contains("empty id"),
                "blank {blank:?}: {err}"
            );
        }
        let err = spec_with(vec![action("run"), action("  ")])
            .validate()
            .unwrap_err();
        assert!(
            err.contains("ui_spec.actions[1]") && err.contains("empty id"),
            "{err}"
        );
        spec_with(vec![action("run")]).validate().unwrap();
        spec_with(vec![]).validate().unwrap();
    }

    #[test]
    fn duplicate_ui_action_id_is_refused_at_validate() {
        // A Button widget matches an action by id, and the host
        // resolves that match first-match, so a second action
        // reusing an id is shadowed and the pairing ambiguous:
        // refuse the duplicate by index, mirroring the widget
        // refusal. The seen set is actions-only — a Button
        // widget whose id equals an action id is the intended
        // pairing and stays legal.
        let action = |id: &str, label: &str, capability: &str| UiAction {
            id: id.to_string(),
            label: label.to_string(),
            capability: capability.to_string(),
            args: serde_json::Value::Null,
        };
        let run = |id: &str| action(id, "Run", "mcp_tool:user.m.polar");
        let spec_with = |actions: Vec<UiAction>| UiSpec {
            title: "t".to_string(),
            widgets: vec![],
            actions,
        };
        // Adjacent duplicate.
        let err = spec_with(vec![run("run"), run("run")])
            .validate()
            .unwrap_err();
        assert!(
            err.contains("ui_spec.actions[1]")
                && err.contains("`run`")
                && err.contains("used twice"),
            "{err}"
        );
        // Non-adjacent duplicate names the later index.
        let err = spec_with(vec![run("run"), run("stop"), run("run")])
            .validate()
            .unwrap_err();
        assert!(
            err.contains("ui_spec.actions[2]")
                && err.contains("`run`")
                && err.contains("used twice"),
            "{err}"
        );
        // A duplicate is refused even when label and capability
        // differ — the id alone is the match key.
        let err = spec_with(vec![
            run("run"),
            action("run", "Sweep", "mcp_tool:user.m.sweep"),
        ])
        .validate()
        .unwrap_err();
        assert!(
            err.contains("ui_spec.actions[1]") && err.contains("used twice"),
            "{err}"
        );
        // Controls: distinct ids, empty, and single validate.
        spec_with(vec![run("run"), run("stop")]).validate().unwrap();
        spec_with(vec![]).validate().unwrap();
        spec_with(vec![run("run")]).validate().unwrap();
        // Case-differing ids are distinct match keys.
        spec_with(vec![run("run"), run("Run")]).validate().unwrap();
        // A Button widget id matching an action id is the
        // intended pairing, not a duplicate.
        let paired = UiSpec {
            title: "t".to_string(),
            widgets: vec![UiWidget::Button {
                id: "run".to_string(),
                label: "Run".to_string(),
            }],
            actions: vec![run("run")],
        };
        paired.validate().unwrap();
    }

    #[test]
    fn malformed_ui_action_capability_is_refused_at_validate() {
        // The capability is documented as a capability address
        // and the host passes it verbatim to the registry,
        // whose slots are keyed by `capability_address(kind,
        // id)` for a known kind and a namespaced,
        // charset-restricted id — so a colon form that is not
        // a well-formed address can never resolve and the
        // action is dead as declared. A bare id (no colon)
        // resolves by declaration id or last segment, so it
        // stays legal without a kind prefix.
        let action = |capability: &str| UiAction {
            id: "run".to_string(),
            label: "Run".to_string(),
            capability: capability.to_string(),
            args: serde_json::Value::Null,
        };
        let spec_with = |capability: &str| UiSpec {
            title: "t".to_string(),
            widgets: vec![],
            actions: vec![action(capability)],
        };
        for bad in [
            "nonsense:user.m.polar",
            "mcp_tool:",
            ":user.m.polar",
            "mcp_tool:polar",
            "mcp_tool:user..polar",
            "mcp_tool:user.m/polar",
            " mcp_tool:user.m.polar",
            "mcp_tool:user.m.polar ",
            "user m.polar",
        ] {
            let err = spec_with(bad).validate().unwrap_err();
            assert!(
                err.contains("`run`")
                    && err.contains(bad)
                    && err.contains("not a well-formed capability"),
                "capability {bad:?}: {err}"
            );
        }
        // Controls: well-formed addresses and bare ids (full
        // and last-segment) all validate.
        for good in [
            "mcp_tool:user.m.polar",
            "solver:builtin.vlm",
            "user.m.polar",
            "polar",
            "mcp_tool:user.my-mod_sweep.v2",
        ] {
            spec_with(good).validate().unwrap();
        }
        // Empty actions validate; a blank capability still
        // refuses with the existing message first.
        UiSpec {
            title: "t".to_string(),
            widgets: vec![],
            actions: vec![],
        }
        .validate()
        .unwrap();
        let err = spec_with("   ").validate().unwrap_err();
        assert!(err.contains("has no `capability` to invoke"), "{err}");
    }

    #[test]
    fn non_positive_or_non_finite_slider_step_is_refused_at_validate() {
        // The host passes step as the egui DragValue speed,
        // whose contract is finite and greater than zero:
        // zero is a dead drag, negative inverts it, NaN
        // slams the value to max, and infinity loses it.
        // validate checked min/max/value but destructured
        // step away unchecked, so refuse it here by id.
        let spec_with = |step: Option<f64>, value: f64| UiSpec {
            title: "t".to_string(),
            widgets: vec![UiWidget::SliderF64 {
                id: "alpha".to_string(),
                label: "Alpha".to_string(),
                min: -10.0,
                max: 20.0,
                step,
                value,
            }],
            actions: vec![],
        };
        for step in [
            Some(0.0),
            Some(-0.0),
            Some(-0.5),
            Some(f64::NAN),
            Some(f64::INFINITY),
            Some(f64::NEG_INFINITY),
        ] {
            let err = spec_with(step, 4.0).validate().unwrap_err();
            assert!(
                err.contains("`alpha`")
                    && err.contains("step must be finite and greater than zero"),
                "step {step:?}: {err}"
            );
        }
        // Controls: no step, ordinary, tiny, and larger than
        // the range (no upper bound) all validate, as do
        // values at either end of the range.
        for step in [None, Some(0.5), Some(1e-12), Some(100.0)] {
            spec_with(step, 4.0).validate().unwrap();
        }
        spec_with(Some(0.5), -10.0).validate().unwrap();
        spec_with(Some(0.5), 20.0).validate().unwrap();
    }

    #[test]
    fn out_of_range_slider_value_is_refused_at_validate() {
        // The host seeds its state from the declared value
        // and hands it to an egui DragValue, which clamps
        // silently into min..=max: a value outside the
        // range loses the declared default without a word.
        // validate checked finiteness and min < max but not
        // where the value sits, so refuse it here by id.
        let spec_with = |min: f64, max: f64, value: f64| UiSpec {
            title: "t".to_string(),
            widgets: vec![UiWidget::SliderF64 {
                id: "alpha".to_string(),
                label: "Alpha".to_string(),
                min,
                max,
                step: Some(0.5),
                value,
            }],
            actions: vec![],
        };
        for value in [-10.5, 20.5] {
            let err = spec_with(-10.0, 20.0, value).validate().unwrap_err();
            assert!(
                err.contains("`alpha`") && err.contains("-10..=20"),
                "value {value}: {err}"
            );
        }
        // Controls: the inclusive bounds and an interior
        // value all validate.
        for value in [-10.0, 20.0, 4.0] {
            spec_with(-10.0, 20.0, value).validate().unwrap();
        }
        // An inverted range still errors on the range
        // itself first, even though the value is also
        // outside it.
        let err = spec_with(5.0, 1.0, 2.0).validate().unwrap_err();
        assert!(err.contains("is not below max"), "{err}");
    }

    #[test]
    fn int_drag_value_outside_its_range_is_refused_at_validate() {
        // The host seeds its state from the declared value
        // and hands it to an egui DragValue, which clamps
        // silently into min..=max: a value outside the
        // range loses the declared default without a word.
        // validate checked min < max but destructured the
        // value away unchecked, so refuse it here by id.
        let spec_with = |min: i64, max: i64, value: i64| UiSpec {
            title: "t".to_string(),
            widgets: vec![UiWidget::IntDrag {
                id: "count".to_string(),
                label: "Count".to_string(),
                min,
                max,
                value,
            }],
            actions: vec![],
        };
        for (min, max, value) in [
            (-10, 20, -11),
            (-10, 20, 21),
            (-10, 20, i64::MIN),
            (-10, 20, i64::MAX),
        ] {
            let err = spec_with(min, max, value).validate().unwrap_err();
            assert!(
                err.contains("`count`")
                    && err.contains(&format!("value {value} is outside the range {min}..={max}")),
                "min {min} max {max} value {value}: {err}"
            );
        }
        // Controls: the inclusive bounds and an interior
        // value validate, as do an all-negative range and
        // the full i64 span at either end.
        for (min, max, value) in [
            (-10, 20, -10),
            (-10, 20, 20),
            (-10, 20, 4),
            (-20, -10, -20),
            (-20, -10, -10),
            (-20, -10, -15),
            (i64::MIN, i64::MAX, i64::MIN),
            (i64::MIN, i64::MAX, i64::MAX),
        ] {
            spec_with(min, max, value).validate().unwrap();
        }
        // A degenerate range still errors on the range
        // itself first.
        let err = spec_with(5, 5, 5).validate().unwrap_err();
        assert!(err.contains("is not below max"), "{err}");
    }

    #[test]
    fn non_finite_plot_xy_point_is_refused_at_validate() {
        // The host derives the plot range from the points
        // with f64::min/max, which skip NaN, and hands the
        // series to the styled plot: a NaN point vanishes
        // silently and an infinite one stretches the axes
        // past every real point. validate had no PlotXY
        // arm at all, so refuse it here by id and index,
        // mirroring the overlay position refusal.
        let spec_with = |points: Vec<[f64; 2]>| UiSpec {
            title: "t".to_string(),
            widgets: vec![UiWidget::PlotXY {
                id: "polar".to_string(),
                label: "Cl vs alpha".to_string(),
                points,
            }],
            actions: vec![],
        };
        for (points, index) in [
            (vec![[f64::NAN, 0.0]], 0),
            (vec![[0.0, f64::NAN]], 0),
            (vec![[0.0, 0.0], [f64::INFINITY, 1.0]], 1),
            (vec![[0.0, 0.0], [1.0, f64::NEG_INFINITY]], 1),
        ] {
            let err = spec_with(points).validate().unwrap_err();
            assert!(
                err.contains("`polar`") && err.contains(&format!("points[{index}] is not finite")),
                "index {index}: {err}"
            );
        }
        // Controls: empty, single, ordinary, negative and
        // extreme-but-finite points all validate.
        for points in [
            vec![],
            vec![[0.0, 0.0]],
            vec![[0.0, 0.0], [4.0, 0.44], [-2.0, -0.2]],
            vec![[f64::MIN, f64::MAX]],
        ] {
            spec_with(points).validate().unwrap();
        }
    }

    #[test]
    fn duplicate_select_option_is_refused_at_validate() {
        // The host reads a select's value back as the
        // option string itself and highlights every entry
        // equal to the current value, so two identical
        // options are indistinguishable in the readback
        // and both render selected. validate checked the
        // options are non-empty and `selected` is in range
        // but not that the options differ, so refuse the
        // duplicate here by id, mirroring the widget-id
        // refusal.
        let spec_with = |options: Vec<&str>, selected: usize| UiSpec {
            title: "t".to_string(),
            widgets: vec![UiWidget::Select {
                id: "mode".to_string(),
                label: "Mode".to_string(),
                options: options.iter().map(|o| o.to_string()).collect(),
                selected,
            }],
            actions: vec![],
        };
        for (options, selected, dup) in [
            (vec!["fast", "fast"], 0, "fast"),
            (vec!["fast", "slow", "fast"], 1, "fast"),
        ] {
            let err = spec_with(options, selected).validate().unwrap_err();
            assert!(
                err.contains("`mode`") && err.contains(&format!("option `{dup}` is used twice")),
                "dup `{dup}`: {err}"
            );
        }
        // Controls: distinct options validate, including
        // case-differing and whitespace-differing entries
        // (exact-string identity, as the host compares)
        // and a single option. A blank option is refused
        // by its own check below, not this one.
        for (options, selected) in [
            (vec!["fast", "slow"], 1),
            (vec!["Fast", "fast"], 0),
            (vec!["fast", "fast "], 0),
            (vec!["only"], 0),
        ] {
            spec_with(options, selected).validate().unwrap();
        }
        // Empty options and an out-of-range selection
        // still error on those checks first.
        let err = spec_with(vec![], 0).validate().unwrap_err();
        assert!(err.contains("a select needs options"), "{err}");
        let err = spec_with(vec!["fast", "fast"], 2).validate().unwrap_err();
        assert!(err.contains("is past the 2 options"), "{err}");
    }

    #[test]
    fn blank_select_option_is_refused_at_validate() {
        // The host renders each option as a selectable
        // label and reads the value back as the option
        // string, defaulting to "" when nothing is
        // stored, so a blank option renders as an empty
        // row whose readback is indistinguishable from
        // no selection. validate checked options are
        // non-empty, in range and distinct but not that
        // each option says anything, mirroring the
        // blank widget/action id refusals.
        let spec_with = |options: Vec<&str>, selected: usize| UiSpec {
            title: "t".to_string(),
            widgets: vec![UiWidget::Select {
                id: "mode".to_string(),
                label: "Mode".to_string(),
                options: options.iter().map(|o| o.to_string()).collect(),
                selected,
            }],
            actions: vec![],
        };
        for (options, selected, index) in [
            (vec![""], 0, 0),
            (vec!["fast", ""], 0, 1),
            (vec!["fast", "  "], 1, 1),
            (vec!["", ""], 0, 0),
        ] {
            let err = spec_with(options, selected).validate().unwrap_err();
            assert!(
                err.contains("`mode`") && err.contains(&format!("options[{index}] is blank")),
                "index {index}: {err}"
            );
        }
        // Controls: ordinary, padded-but-nonblank and
        // single options validate.
        for (options, selected) in [
            (vec!["fast", "slow"], 1),
            (vec![" fast "], 0),
            (vec!["only"], 0),
        ] {
            spec_with(options, selected).validate().unwrap();
        }
        // Empty options and an out-of-range selection
        // still error on those checks first.
        let err = spec_with(vec![], 0).validate().unwrap_err();
        assert!(err.contains("a select needs options"), "{err}");
        let err = spec_with(vec![""], 1).validate().unwrap_err();
        assert!(err.contains("is past the 1 options"), "{err}");
    }

    #[test]
    fn table_with_no_columns_is_refused_at_validate() {
        // The host renders a table as its label over a
        // grid of `columns.len().max(1)`; with no columns
        // every row must be empty to pass the row-width
        // check, so the widget renders a label over an
        // empty grid and carries no data, silently.
        // validate checked row widths against the column
        // count but not that there are columns, mirroring
        // the select needs-options refusal.
        let spec_with = |columns: Vec<&str>, rows: Vec<Vec<&str>>| UiSpec {
            title: "t".to_string(),
            widgets: vec![UiWidget::Table {
                id: "loads".to_string(),
                label: "Loads".to_string(),
                columns: columns.iter().map(|c| c.to_string()).collect(),
                rows: rows
                    .iter()
                    .map(|r| r.iter().map(|c| c.to_string()).collect())
                    .collect(),
            }],
            actions: vec![],
        };
        for rows in [vec![], vec![vec![]], vec![vec![], vec![]]] {
            let err = spec_with(vec![], rows).validate().unwrap_err();
            assert!(
                err.contains("`loads`") && err.contains("a table needs columns"),
                "{err}"
            );
        }
        // Controls: one column with no rows, ordinary
        // tables, and blank cells all validate; a row of
        // the wrong width still errors on that check.
        for (columns, rows) in [
            (vec!["cl"], vec![]),
            (
                vec!["alpha", "cl"],
                vec![vec!["0", "0.2"], vec!["4", "0.44"]],
            ),
            (vec!["alpha", "cl"], vec![vec!["", ""]]),
        ] {
            spec_with(columns, rows).validate().unwrap();
        }
        let err = spec_with(vec!["alpha", "cl"], vec![vec!["0"]])
            .validate()
            .unwrap_err();
        assert!(err.contains("row 0 has 1 cells"), "{err}");
    }

    #[test]
    fn an_overlay_with_a_dangling_index_or_a_nan_vertex_is_refused() {
        let ok = UiOverlayOutput {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            triangles: vec![[0, 1, 2]],
            ..Default::default()
        };
        ok.validate().unwrap();

        let mut bad = ok.clone();
        bad.triangles = vec![[0, 1, 9]];
        let err = bad.validate().unwrap_err();
        assert!(err.contains("vertex 9"), "{err}");

        let mut bad = ok.clone();
        bad.positions[1] = [f32::NAN, 0.0, 0.0];
        let err = bad.validate().unwrap_err();
        assert!(err.contains("positions[1] is not finite"), "{err}");

        let mut bad = ok.clone();
        bad.scalars = vec![0.0, 1.0];
        assert!(bad.validate().unwrap_err().contains("one scalar per vertex"));

        let mut bad = ok.clone();
        bad.scalars = vec![0.0, f32::INFINITY, 0.0];
        assert!(bad.validate().unwrap_err().contains("scalars[1] is not finite"));

        let mut bad = ok.clone();
        bad.colormap_lut = vec![[0, 0, 0, 255]; 7];
        assert!(bad.validate().unwrap_err().contains("256"));
    }
}
