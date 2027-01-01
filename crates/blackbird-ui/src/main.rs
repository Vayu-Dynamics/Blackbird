// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Blackbird 3D Viewport binary (`blackbird-ui`).
//!
//! The UI shows a saved run. It opens a run file made by
//! `blackbird run` (receipt plus results), finds the case behind
//! the run by the receipt hash, and shows that case in the scene
//! panel and (when the run saved surface pressure) in the 3D view.
//! With no run file it shows the first-flight scene (NACA 0012,
//! alpha 4 deg) as a display mesh only. The UI holds no solver
//! logic of its own: Solve Current Scene calls the shared
//! `blackbird_solvers::run_scene` seam (preflight + receipt, the
//! same path as `blackbird run`) on a worker thread and shows the
//! receipt it returns; a refused scene shows the named refusal.

use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use blackbird_core::{
    load_xfoil_ref, validate_reference_library, xfoil_point_at_alpha,
    Airfoil, CaseScene, Preferences, Project, RunReceipt, UiState, Units,
    VerifyGroup,
};
use blackbird_gpu::{probe_gpu, run_lbm_gpu_bench, tier_banner, verify_tier};
use blackbird_live::cylinder::CylinderLiveStepper;
use blackbird_live::poiseuille::PoiseuilleLiveStepper;
use blackbird_live::structures::NewmarkCantileverStepper;
use blackbird_live::uvlm::UvlmWingStepper;
use blackbird_live::verify::run_live_verification;
use blackbird_live::{
    LiveCommand, LiveFrame, LiveHandle, LiveStepper, MonitorSample, ParameterUpdate,
};
use blackbird_solvers::{
    run_airfoil_gates, run_canonical_verification, run_demo_suite, run_rigid_verification,
    run_scene_verification,
    DemoSuiteResult, ProgressEvent,
};
use blackbird_structures::{
    list_materials, run_structures_verification, MaterialRecord, StressStrainCurve,
};
use blackbird_ui::cad_jobs::{Admission, JobId, JobKind, JobRecord, SharedJobRegistry};
use blackbird_ui::camera::OrbitCamera;
use blackbird_ui::gizmo::{
    GIZMO_PICK_RADIUS, GIZMO_SIZE, StandardView, apply_snap, pick_view, project_to_gizmo,
    projected_axis_ends,
};
use blackbird_ui::mesh_field::{
    ColorMap, DisplaySnapshot, PickHit, ScalarRange,
    SceneDisplay, build_display_snapshot_with_assembly, build_display_snapshot_with_terrain,
    DEFAULT_DISPLACEMENT_EXAGGERATION, build_live_snapshot, build_triangle_mesh_snapshot,
    colour_bar_ticks, map_scalar, pick_mesh,
};
use blackbird_rigid::{LiveStepper as RigidLiveStepper, RigidScene, RigidSolverSettings};
use blackbird_ui::measures::{MeasuredValue, rel_err};
use blackbird_ui::rigid_view::{demo_rigid_params, rigid_display_mesh, rigid_params_from_scene};
use blackbird_ui::run_file::{
    MatchedScene, SavedRun, case_tree_lines, find_scene_by_hash, load_run_file,
    resolve_airfoil, scene_lines,
};
use blackbird_ui::design::{
    Density, DesignTheme, ThemeKind, UI_SCALE_PRESETS, format_ui_scale, icons, step_ui_scale,
};
use blackbird_ui::ui_kit::{self, BadgeTone};
use blackbird_ui::viewport::{
    BackdropKind, ColorGrade, Lighting, TonemapMode, ViewportCallback, ViewportRenderResources,
};
use blackbird_ui::workspace::{ActionCategory, ActionId, BottomTab, Workspace};
use eframe::egui;


use blackbird_ui::app_helpers::{
    colormap_from_project_str, colormap_to_project_str, live_frame_rate_label,
    named_selection_rows, pick_readout, write_rgba_png, write_verified_screenshot_png,
    SELECTIONS_EMPTY_TEXT,
};
use blackbird_ui::autosave::{AutosaveJournal, AutosaveOutcome};
use blackbird_ui::edit_history::EditHistory;

/// Project live-mode string for a UI `LiveSimMode`.
fn live_mode_to_project_str(mode: LiveSimMode) -> &'static str {
    match mode {
        LiveSimMode::Poiseuille => "poiseuille",
        LiveSimMode::CylinderLbm => "cylinder",
        LiveSimMode::UvlmWing => "uvlm",
        LiveSimMode::NewmarkCantilever => "newmark",
    }
}

/// UI `LiveSimMode` for a project live-mode string; `"none"` (and anything
/// unknown) leaves the selector unchanged.
fn live_mode_from_project_str(name: &str) -> Option<LiveSimMode> {
    match name {
        "poiseuille" => Some(LiveSimMode::Poiseuille),
        "cylinder" => Some(LiveSimMode::CylinderLbm),
        "uvlm" => Some(LiveSimMode::UvlmWing),
        "newmark" => Some(LiveSimMode::NewmarkCantilever),
        _ => None,
    }
}

/// Stored XFoil reference `(ref_cl, ref_cd, source_label)` for an open
/// panel run, if one exists.
///
/// Returns `None` — and the receipt lines say "no stored reference" —
/// unless ALL of these hold: the run's solver is `panel_2d`; the matched
/// scene has a NACA 4-digit airfoil with code `0012` or `2412`; a stored
/// reference table is found; and the table has a point at the run's alpha
/// (exact within 0.01 deg — `xfoil_point_at_alpha`; no nearest-point
/// fallback, so a missing alpha says "no stored reference at this alpha").
/// Table search order: `<current_dir>/cases/naca{code}_re1e6/xfoil_ref.json`,
/// then `<matched scene base dir>/cases/naca{code}_re1e6/xfoil_ref.json`.
/// The source label names the table, e.g. `"XFoil NACA 0012 @ 4 deg"`.
/// Any failure returns `None`; no reference value is ever invented.
///
/// Note: the spec names this helper with `Option<&CaseScene>`, but the
/// second search path needs the matched scene's `base_dir`, which only
/// `MatchedScene` carries — hence `Option<&MatchedScene>`.
fn xfoil_reference_for_run(
    run: &SavedRun,
    matched: Option<&MatchedScene>,
) -> Option<(f64, f64, String)> {
    if run.receipt.solver != "panel_2d" {
        return None;
    }
    let matched = matched?;
    let code = match &matched.scene.airfoil {
        Some(blackbird_core::scene::AirfoilSource::Naca4 { code })
            if code == "0012" || code == "2412" =>
        {
            code.clone()
        }
        _ => return None,
    };
    let alpha = run
        .alpha_deg
        .unwrap_or(matched.scene.operating_point.angle_of_attack_deg);
    let file = format!("naca{code}_re1e6/xfoil_ref.json");
    let mut candidates: Vec<PathBuf> = Vec::new();
    if let Ok(cwd) = std::env::current_dir() {
        candidates.push(cwd.join("cases").join(&file));
    }
    candidates.push(matched.base_dir.join("cases").join(&file));
    for path in candidates {
        if let Ok(table) = load_xfoil_ref(&path) {
            // A table was found: no fallback to the other path, and no
            // nearest-point fallback — a missing alpha is "no reference".
            return xfoil_point_at_alpha(&table, alpha).map(|pt| {
                (
                    pt.cl,
                    pt.cd,
                    format!("XFoil NACA {code} @ {alpha} deg"),
                )
            });
        }
    }
    None
}

/// Draw the 3D scalar field's colour bar: a vertical ramp with tick labels.
///
/// The view used to print `Scale [Cp]: -1.500 .. 1.000` from a fixed window,
/// so the number beside the model had no relation to the colours on it. This
/// paints the ramp the surface is actually coloured with, between the run's own
/// minimum and maximum, and labels ticks (including zero when the range
/// straddles it, because a diverging ramp's neutral value is Cp = 0).
fn colour_bar(ui: &mut egui::Ui, cmap: &ColorMap, range: &ScalarRange) {
    let tk = match ui.ctx().theme() {
        egui::Theme::Dark => blackbird_ui::design::Tokens::DARK,
        egui::Theme::Light => blackbird_ui::design::Tokens::LIGHT,
    };
    const BAR_H: f32 = 132.0;
    const BAR_W: f32 = 16.0;
    const TEXT_W: f32 = 84.0;
    const TOP_GAP: f32 = 24.0;
    let (rect, _) = ui.allocate_exact_size(
        egui::vec2(BAR_W + TEXT_W, BAR_H + TOP_GAP + 6.0),
        egui::Sense::hover(),
    );
    let bar = egui::Rect::from_min_size(rect.min + egui::vec2(0.0, TOP_GAP), egui::vec2(BAR_W, BAR_H));
    let painter = ui.painter();
    let steps = 44;
    for i in 0..steps {
        let t0 = i as f32 / steps as f32;
        let t1 = (i + 1) as f32 / steps as f32;
        let c = map_scalar(t0, cmap);
        let colour = egui::Color32::from_rgb(
            (c[0].clamp(0.0, 1.0) * 255.0) as u8,
            (c[1].clamp(0.0, 1.0) * 255.0) as u8,
            (c[2].clamp(0.0, 1.0) * 255.0) as u8,
        );
        let y_lo = bar.bottom() - t0 * BAR_H;
        let y_hi = bar.bottom() - t1 * BAR_H;
        painter.rect_filled(
            egui::Rect::from_min_max(
                egui::pos2(bar.left(), y_hi),
                egui::pos2(bar.right(), y_lo),
            ),
            0.0,
            colour,
        );
    }
    painter.rect_stroke(
        bar,
        0.0,
        egui::Stroke::new(1.0, tk.border_strong),
        egui::StrokeKind::Inside,
    );
    painter.text(
        egui::pos2(bar.left(), rect.top()),
        egui::Align2::LEFT_TOP,
        &range.label,
        egui::FontId::proportional(11.5),
        tk.text_primary,
    );
    let span = range.max_val - range.min_val;
    for v in colour_bar_ticks(range.min_val, range.max_val, 5) {
        let t = if span.abs() < 1.0e-12 {
            0.5
        } else {
            ((v - range.min_val) / span).clamp(0.0, 1.0)
        };
        let y = bar.bottom() - t * BAR_H;
        painter.line_segment(
            [egui::pos2(bar.right(), y), egui::pos2(bar.right() + 4.0, y)],
            egui::Stroke::new(1.0, tk.border_strong),
        );
        painter.text(
            egui::pos2(bar.right() + 6.0, y),
            egui::Align2::LEFT_CENTER,
            format!("{v:.3}"),
            egui::FontId::monospace(10.5),
            tk.text_secondary,
        );
    }
}

/// One-line stiffness summary for a material row: `E` for isotropic,
/// `E1`/`E2` for orthotropic.
fn material_stiffness_line(rec: &MaterialRecord) -> String {
    if let Some(el) = rec.elastic {
        format!("E {:.1} GPa", el.e_pa / 1e9)
    } else if let Some(el) = rec.orthotropic_elastic {
        format!("E1 {:.1} GPa, E2 {:.1} GPa", el.e1_pa / 1e9, el.e2_pa / 1e9)
    } else {
        "no elastic data".to_string()
    }
}

/// One-line strength summary for a material row: yield/ultimate for
/// isotropic, Xt/Xc for orthotropic.
fn material_strength_line(rec: &MaterialRecord) -> String {
    if let Some(st) = &rec.strength {
        format!(
            "yield {:.0} MPa, ultimate {:.0} MPa",
            st.yield_pa / 1e6,
            st.ultimate_pa / 1e6
        )
    } else if let Some(st) = rec.orthotropic_strength {
        format!("Xt {:.0} MPa, Xc {:.0} MPa", st.xt_pa / 1e6, st.xc_pa / 1e6)
    } else {
        "no strength data".to_string()
    }
}

/// Viewport swatch colour for a material, if it carries an appearance.
fn material_swatch_color(rec: &MaterialRecord) -> Option<egui::Color32> {
    let app = rec.appearance?;
    let [r, g, b] = app.base_color_rgb;
    Some(egui::Color32::from_rgb(
        (r.clamp(0.0, 1.0) * 255.0) as u8,
        (g.clamp(0.0, 1.0) * 255.0) as u8,
        (b.clamp(0.0, 1.0) * 255.0) as u8,
    ))
}

/// Paints a small colour swatch; no colour means a muted placeholder.
fn color_swatch(ui: &mut egui::Ui, color: Option<egui::Color32>) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(16.0, 16.0), egui::Sense::hover());
    let color = color.unwrap_or(egui::Color32::DARK_GRAY);
    ui.painter().rect_filled(rect, 2.0, color);
    ui.painter().rect_stroke(
        rect,
        2.0,
        egui::Stroke::new(1.0, egui::Color32::GRAY),
        egui::StrokeKind::Middle,
    );
}

/// The built-in first-flight scene, shown when no run file is open.
/// Display only: no solve is run for it.
fn first_flight_scene() -> CaseScene {
    serde_json::from_str(include_str!("../../../crates/blackbird-core/templates/first_flight_naca0012.json"))
        .expect("first-flight template must parse")
}

/// The planform the 2D-to-3D wing display should draw.
///
/// A panel or VLM run solves a section, and the view extrudes that section
/// across a span so the pressure field can be seen in 3D. The span used to be a
/// hardcoded 2 m over 12 panels whichever scene was open, and the chord was
/// always 1 m, so a trainer with a 10 m span, a 1.5 m root and a 1.0 m tip came
/// out as a 2 m constant-chord slab. Every number now comes from the assembly
/// when the scene has one, from the solver block when it has none, and a scene
/// with neither says so in the view note.
fn display_wing(
    scene: &CaseScene,
    colormap: ColorMap,
) -> (blackbird_ui::mesh_field::WingDisplay, Option<String>) {
    /// Panels for a span: one per `DISPLAY_SPAN_SEGMENT_M`, within the mesher's
    /// range. A solver panel count is the wrong number here — the trainer's
    /// 9 VLM panels across 10 m rendered as nine 1.1 m strips.
    fn panels_for(span_m: f32) -> usize {
        let n = (span_m / blackbird_ui::mesh_field::DISPLAY_SPAN_SEGMENT_M).round();
        (n.max(4.0) as usize).clamp(4, blackbird_ui::mesh_field::MAX_DISPLAY_SPAN_PANELS)
    }
    // The height the case is flown at, from the one precedence authority
    // (`CaseScene::flight_height_agl_m`: scene field, then the inline wing's
    // ground clearance, then the wind's evaluation height). The terrain is
    // zero-mean, so this is a height above its mean plane - the same datum the
    // orographic decay uses. A case that states none is drawn on the plane.
    let height_m = scene.flight_height_agl_m().unwrap_or(0.0) as f32;
    if let Some(ac) = &scene.aircraft {
        if let Some(wing) = ac.first_wing() {
            if let blackbird_core::aircraft::ComponentParams::Wing {
                span_m,
                root_chord_m,
                tip_chord_m,
                sweep_deg,
                dihedral_deg,
                ..
            } = &wing.params
            {
                let display = blackbird_ui::mesh_field::WingDisplay::tapered(
                    *span_m as f32,
                    panels_for(*span_m as f32),
                    *root_chord_m as f32,
                    *tip_chord_m as f32,
                    colormap.clone(),
                )
                // Sweep and dihedral are part of the planform the assembly
                // names. Drawing them keeps the view from showing an
                // unswept flat wing for a swept, raised one.
                .with_angles(*sweep_deg as f32, *dihedral_deg as f32)
                .at_height(height_m);
                // A VLM or propwash assembly wing is drawn as its validated CAD
                // body (display_parts), which is the surface the solver's
                // station list describes. The zero-thickness sheet would then be
                // a second, hidden description of the same wing, so it is
                // suppressed. A section run (panel_2d) keeps the sheet: its Cp
                // lives on it.
                let solved_as_body = matches!(
                    scene.solver,
                    blackbird_core::SolverChoice::Vlm { .. }
                        | blackbird_core::SolverChoice::Propwash { .. }
                );
                let display = if solved_as_body {
                    display.without_sheet()
                } else {
                    display
                };
                if display.planform_is_usable() {
                    return (display, None);
                }
                // The assembly parsed, so its numbers should be usable. If they
                // are not, the run itself will refuse them; say the view is a
                // stand-in so the drawing is not mistaken for the model.
                return (
                    blackbird_ui::mesh_field::WingDisplay::new(2.0, panels_for(2.0), colormap)
                        .at_height(height_m),
                    Some(format!(
                        "Wing planform is not usable (span {span_m} m, root chord \
                         {root_chord_m} m, tip chord {tip_chord_m} m); the view shows a 2 m \
                         rectangular section instead."
                    )),
                );
            }
        }
    }
    // No assembly, but the solver block may still name a wing: a `vlm` or
    // `propwash` case states span, chords and (now) sweep and dihedral. Those are
    // the numbers `scene_run` puts on the lattice, so they are the numbers the
    // view must draw.
    let (inline_wing, _angles) = match &scene.solver {
        blackbird_core::SolverChoice::Vlm { wing }
        | blackbird_core::SolverChoice::Propwash { wing, .. } => (Some(wing), ()),
        _ => (None, ()),
    };
    if let Some(w) = inline_wing {
        let display = blackbird_ui::mesh_field::WingDisplay::tapered(
            w.span_m as f32,
            panels_for(w.span_m as f32),
            w.root_chord_m as f32,
            w.tip_chord_m as f32,
            colormap.clone(),
        )
        .with_angles(w.sweep_deg as f32, w.dihedral_deg as f32)
        .at_height(height_m);
        if display.planform_is_usable() {
            return (display, None);
        }
        return (
            blackbird_ui::mesh_field::WingDisplay::new(2.0, panels_for(2.0), colormap.clone())
                .at_height(height_m),
            Some(format!(
                "Wing planform is not usable (span {} m, root chord {} m, tip chord {} m); \
                 the view shows a 2 m rectangular section instead.",
                w.span_m, w.root_chord_m, w.tip_chord_m
            )),
        );
    }
    // No wing anywhere: a 2 m section is a display aid, labelled as one below.
    (
        blackbird_ui::mesh_field::WingDisplay::new(2.0, panels_for(2.0), colormap)
            .at_height(height_m),
        None,
    )
}




/// The view draws the numbers the solver integrates.
///
/// `display_wing` is the one place a scene's planform becomes display geometry.
/// It used to draw a 2 m unit-chord slab for every case and, later, a correct
/// span with the wrong chords; both were wings nobody had asked for. These gates
/// hold the two ends together: the scene's span and chords, and the sweep and
/// dihedral `scene_run` puts on the station lattice.
#[cfg(test)]
mod display_wing_tests {
    use super::*;

    fn vlm_scene(wing: &str) -> CaseScene {
        let json = format!(
            r#"{{"schema_version":"0.1.0","case_name":"draw",
                "operating_point":{{"angle_of_attack_deg":4.0,"reynolds_number":1000000.0}},
                "solver":{{"kind":"vlm","wing":{{"span_m":10.0,"root_chord_m":1.5,
                  "tip_chord_m":1.0,"n_span":8,"n_chord":2{wing}}}}}}}"#
        );
        CaseScene::from_json_str(&json).expect("valid scene")
    }

    #[test]
    fn the_view_draws_the_scene_span_chords_and_angles() {
        let scene = vlm_scene(r#","sweep_deg":25.0,"dihedral_deg":7.0"#);
        let (wing, note) = display_wing(&scene, ColorMap::Viridis);
        assert!(note.is_none(), "a usable scene must not carry a note: {note:?}");
        assert!((wing.span_m - 10.0).abs() < 1e-6);
        assert!((wing.root_chord_m - 1.5).abs() < 1e-6);
        assert!((wing.tip_chord_m - 1.0).abs() < 1e-6);
        assert!((wing.sweep_deg - 25.0).abs() < 1e-6);
        assert!((wing.dihedral_deg - 7.0).abs() < 1e-6);
        assert!(wing.planform_is_usable());

        // No angles stated is the flat sheet, exactly: an older scene's view is
        // unchanged, and no note is invented for it.
        let straight = vlm_scene("");
        let (flat, note) = display_wing(&straight, ColorMap::Viridis);
        assert_eq!(flat.sweep_deg, 0.0);
        assert_eq!(flat.dihedral_deg, 0.0);
        assert!((flat.span_m - 10.0).abs() < 1e-6);
        assert!(note.is_none());
    }

    /// A scene with no wing still gets the labelled 2 m aid, and a scene whose
    /// wing cannot scale a section gets the aid *and* the reason.
    #[test]
    fn a_scene_without_a_usable_wing_says_so() {
        let panel = CaseScene::from_json_str(
            r#"{"schema_version":"0.1.0","case_name":"p",
                "airfoil":{"kind":"naca4","code":"0012"},
                "operating_point":{"angle_of_attack_deg":4.0,"reynolds_number":1000000.0}}"#,
        )
        .expect("valid scene");
        let (aid, note) = display_wing(&panel, ColorMap::Turbo);
        assert!((aid.span_m - 2.0).abs() < 1e-6);
        assert!(note.is_none(), "a panel case is a section, not a bad planform");

        // Not JSON: a duplicate `tip_chord_m` key is the sort of thing a scene
        // reader should not be handed. The struct is built and then edited, which
        // is what a caller with a programmatic planform ends up doing.
        let mut bad = vlm_scene("");
        if let blackbird_core::SolverChoice::Vlm { wing } = &mut bad.solver {
            wing.tip_chord_m = 0.0;
        }
        let (aid, note) = display_wing(&bad, ColorMap::Viridis);
        assert!((aid.span_m - 2.0).abs() < 1e-6);
        let text = note.expect("an unusable planform must report why");
        assert!(
            text.contains("tip chord 0") || text.contains("0 m"),
            "the note must name the numbers: {text}"
        );
    }
}

/// The viewport light a scene asks for, and what drove the cloud drift.
///
/// A scene with no `lighting` block keeps the built-in light, so old scenes look
/// the same. A block that states a cloud advection or wavelength of zero means
/// what it says: the fields are optional, so "still air" and "not mentioned"
/// are different, and a stated zero is used as zero instead of being read as
/// "unset" and replaced with the default.
///
/// A scene that states `wind` moves its clouds at that wind's speed. The two used
/// to be unrelated: `scene_run` solved the turbulence the scene declared, and the
/// shadow overhead drifted at whatever `lighting.cloud_advection_m_s` happened to
/// be — default 10 m/s, or nothing at all — so the view showed weather the solve
/// was not using. The stated `lighting.cloud_advection_m_s` still wins, because a
/// render override is a decision the case made on purpose; with no override the
/// mean wind at the flight height is used, which is the number
/// `scene_run::wind_effects` evaluates the shear and the gust scale at.
///
/// The wind's `length_scale_m` is deliberately *not* used as the cloud
/// wavelength. It is the Dryden integral length scale of the turbulence, not the
/// spacing of a cloud pattern, and equating the two would invent a cloud size out
/// of a gust statistic. The pattern **heading** follows the wind's bearing:
/// `direction_deg` is blow-from, so `Lighting::bearing_from_wind` turns it into
/// the travel bearing the shader's `u.cloud_deck.xy` projects the pattern onto.
fn lighting_from_scene(scene: &CaseScene) -> (Lighting, Option<String>) {
    let mut light = Lighting::default();
    let mut note: Option<String> = None;

    // Cloud drift and heading from the case's own wind, when it declares one.
    if let Some(wind) = scene.wind.as_ref() {
        match wind.to_wind_config(1.0) {
            Ok(cfg) => {
                let z = scene.flight_height_agl_m().unwrap_or(wind.flight_height_m);
                let mean = cfg.mean_speed_at(z);
                // A stated transport speed is the air's own speed past the model;
                // the shear law's value is the mean wind at the height the case
                // flies. Either is a real wind speed; a non-finite one is not, and
                // is left out rather than drawn.
                let drift = wind.advection_m_s.unwrap_or(mean);
                let bearing = Lighting::bearing_from_wind(wind.direction_deg);
                if drift.is_finite() && drift >= 0.0 && bearing.is_finite() {
                    light.cloud_advection_m_s = drift as f32;
                    light.cloud_bearing_deg = bearing;
                    note = Some(format!(
                        "Cloud drift {drift:.3} m/s and heading {bearing:.1} deg\
                         (toward) from the scene's wind ({} at {z:.1} m; wind\
                         blows from {:.1} deg); the length scale is not used as a\
                         cloud wavelength.",
                        if wind.advection_m_s.is_some() {
                            "stated advection"
                        } else {
                            "mean speed"
                        },
                        wind.direction_deg
                    ));
                }
            }
            Err(e) => {
                note = Some(format!(
                    "Cloud drift is not taken from the scene's wind ({e}); the\
                     default is drawn instead."
                ));
            }
        }
    }

    let Some(spec) = scene.lighting else {
        return (light, note);
    };
    if let Some(sun) = spec.sun {
        light.sun_from_place = Some(sun);
    }
    if let Some(az) = spec.sun_azimuth_deg {
        light.sun_azimuth_deg = az as f32;
    }
    if let Some(el) = spec.sun_elevation_deg {
        light.sun_elevation_deg = el as f32;
    }
    light.cloud_cover = spec.cloud_cover as f32;
    if let Some(v) = spec.cloud_advection_m_s {
        light.cloud_advection_m_s = v as f32;
        note = Some(format!(
            "Cloud drift {v:.3} m/s is stated by the case's lighting block and overrides the \
scene's wind."
        ));
    }
    if let Some(v) = spec.cloud_wavelength_m {
        light.cloud_wavelength_m = v as f32;
    }
    light.time_s = spec.time_s as f32;
    (light, note)
}

/// Resolve a scene's ground description into a display terrain.
///
/// A case that names hills must be drawn on those hills, or the view is showing
/// a different world from the one that was solved. `TerrainSpec::to_terrain` is
/// the single authority for whether the numbers are a terrain at all, so an
/// invalid spec is reported and the flat shadow-catcher quad is used *with the
/// reason attached* rather than quietly substituting a plane that looks fine.
fn scene_terrain(
    scene: &CaseScene,
) -> (
    Option<blackbird_core::ground::Terrain>,
    Option<String>,
) {
    let Some(spec) = scene.terrain.as_ref() else {
        return (None, None);
    };
    match spec.to_terrain() {
        Ok(t) => (Some(t), None),
        Err(e) => (
            None,
            Some(format!(
                "Ground spec is invalid ({e}); the view shows a flat plane, not the terrain \
                 the case names."
            )),
        ),
    }
}

/// Builds the display mesh for the first-flight scene from its saved
/// geometry. The scene carries no solved pressure field, so the surface is
/// drawn at the ramp's neutral colour and the returned range says so rather
/// than quoting a made-up Cp window. This path renders geometry only and
/// writes no receipt.
fn first_flight_snapshot(colormap: ColorMap) -> (Arc<DisplaySnapshot>, CaseScene, ScalarRange) {
    let scene = first_flight_scene();
    let foil = Airfoil::naca4("0012", 65).expect("NACA 0012");
    let (wing, _planform_note) = display_wing(&scene, colormap);
    let (terrain, _note) = scene_terrain(&scene);
    let (snap, range) = build_display_snapshot_with_terrain(
        1,
        &foil,
        &[],
        scene.operating_point.angle_of_attack_deg,
        0.0,
        wing,
        terrain.as_ref(),
    );
    // No solve has run, so there is no `cl` to seed the schematic flow field
    // with. Drawing it anyway would put uniform air through a wing at incidence.
    let mut snap = snap;
    snap.drop_schematic_flow(
        "Streamlines and the mid-span slice are built from a bound-vortex model seeded by a \
         solved cl, and no solve has run; open a saved run file to see a flow field.",
    );
    (Arc::new(snap), scene, range)
}

/// Parse a typed file path from a dialog text field. Empty input is
/// a named refusal the caller must surface — previously Open/Save
/// Project and Open Run silently ignored an empty path, so the
/// click looked dead.
fn path_from_text(text: &str, what: &str) -> Result<PathBuf, String> {
    let trimmed = text.trim();
    if trimmed.is_empty() {
        return Err(format!(
            "path_empty: type a {what} file path first (no file picker yet)"
        ));
    }
    Ok(PathBuf::from(trimmed))
}

#[cfg(test)]
mod path_from_text_tests {
    use super::path_from_text;
    use std::path::PathBuf;

    #[test]
    fn empty_typed_path_refuses_by_name_instead_of_silent_noop() {
        for text in ["", "   ", "\t"] {
            let err = path_from_text(text, "project").unwrap_err();
            assert!(err.contains("path_empty"), "{err}");
            assert!(err.contains("project"), "{err}");
        }
        assert_eq!(
            path_from_text("  runs/a.json ", "run").unwrap(),
            PathBuf::from("runs/a.json")
        );
    }
}

/// Which project dialog is open, if any. No file picker dependency:
/// the user types the project path into a text field.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum ProjectDialogMode {
    Open,
    Save,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum LiveSimMode {
    Poiseuille,
    CylinderLbm,
    UvlmWing,
    NewmarkCantilever,
}

/// A loaded mod `live_stepper` capability selected in the live-mode picker.
#[derive(Clone, Debug, PartialEq, Eq)]
struct LiveModMode {
    /// The capability address passed to `SharedLiveHost::stepper`.
    address: String,
    /// The picker label, remembering which extension answers it.
    label: String,
}

/// What the live-mode picker asks for: a first-party mode (which runs a
/// mod instead while a loaded mod overrides that slot) or a specific mod
/// `live_stepper` capability.
#[derive(Clone, Debug, PartialEq, Eq)]
enum LiveSelection {
    Builtin(LiveSimMode),
    Mod { address: String },
}

/// Rects of the widgets the probe clicks, from the last real frame.
/// The probe injects events at these points. It never guesses
/// screen coordinates.
#[derive(Clone, Copy, Debug, Default)]
struct ProbeRects {
    start_live: Option<egui::Rect>,
    path_field: Option<egui::Rect>,
    open_run: Option<egui::Rect>,
}

/// Egui plugin for the probe. It puts pointer and text events into
/// the next frame input, so the real frame handlers and widgets
/// run. It sets no app state itself.
struct ProbePlugin {
    state: Arc<std::sync::Mutex<ProbePluginState>>,
}

#[derive(Default)]
struct ProbePluginState {
    /// Event batches to inject, each with the counter value at
    /// which it fires. Separate batches give the text field a
    /// frame with focus before text arrives.
    pending: Vec<(u64, Vec<egui::Event>)>,
    /// Input hooks seen so far.
    counter: u64,
}

impl egui::Plugin for ProbePlugin {
    fn debug_name(&self) -> &'static str {
        "blackbird-mode-probe"
    }

    fn input_hook(&mut self, _ctx: &egui::Context, input: &mut egui::RawInput) {
        let mut st = self.state.lock().unwrap();
        st.counter += 1;
        let counter = st.counter;
        let mut rest = Vec::new();
        for (due, events) in st.pending.drain(..) {
            if counter >= due {
                input.events.extend(events);
            } else {
                rest.push((due, events));
            }
        }
        st.pending = rest;
    }
}

impl LiveSimMode {
    fn label(self) -> &'static str {
        match self {
            LiveSimMode::Poiseuille => "Poiseuille Channel (CPU LBM)",
            LiveSimMode::CylinderLbm => "Cylinder Re=100 (GPU LBM)",
            LiveSimMode::UvlmWing => "3D Wing Wake (UVLM)",
            LiveSimMode::NewmarkCantilever => "Cantilever Beam (Newmark)",
        }
    }

    /// The first-party `live_stepper` slot this mode represents. A mod that
    /// overrides this slot is what the mode runs; unloading it restores the
    /// crate's own stepper.
    fn slot_id(self) -> &'static str {
        match self {
            LiveSimMode::Poiseuille => "builtin.poiseuille",
            LiveSimMode::CylinderLbm => "builtin.cylinder",
            LiveSimMode::UvlmWing => "builtin.uvlm_wing",
            LiveSimMode::NewmarkCantilever => "builtin.newmark_cantilever",
        }
    }
}

enum DemoUiMsg {
    Event(ProgressEvent),
    Done(Result<DemoSuiteResult, String>),
}

/// Tabs of the Tests window (F3): what to test, how to test, when to test.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum TestsTab {
    What,
    How,
    When,
}

/// Per-group outcome shown in the Tests window: never a single
/// all-green line only.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum TestStatus {
    Passed,
    Failed,
    Skipped,
}

struct TestGroupResult {
    group: VerifyGroup,
    status: TestStatus,
    summary: String,
    duration_ms: f64,
}

enum TestUiMsg {
    GroupFinished(TestGroupResult),
    Done(bool),
}

/// Runs one verify group on the Tests worker thread and returns its
/// status plus a one-line summary. No UI state is touched here.
fn run_test_group(group: VerifyGroup, root: &Path) -> (TestStatus, String) {
    match group {
        VerifyGroup::Canonical => {
            let rep = run_canonical_verification();
            let passed = rep.cases.iter().filter(|c| c.passed).count();
            let total = rep.cases.len();
            (
                if rep.all_passed {
                    TestStatus::Passed
                } else {
                    TestStatus::Failed
                },
                format!("{passed}/{total} cases passed"),
            )
        }
        VerifyGroup::Airfoil => match run_airfoil_gates(root) {
            Ok(gates) => {
                let g0012 = gates.iter().find(|g| g.airfoil == "NACA 0012");
                let g2412 = gates.iter().find(|g| g.airfoil == "NACA 2412");
                let passed = gates.iter().all(|g| g.passed);
                let summary = match (g0012, g2412) {
                    (Some(a), Some(b)) => format!(
                        "0012 max Cl err {:.1}% (gate 3%), 2412 {:.1}%",
                        a.max_cl_rel_err * 100.0,
                        b.max_cl_rel_err * 100.0
                    ),
                    _ => "airfoil gates incomplete".to_string(),
                };
                (
                    if passed {
                        TestStatus::Passed
                    } else {
                        TestStatus::Failed
                    },
                    summary,
                )
            }
            Err(e) => (TestStatus::Failed, format!("airfoil gates failed: {e}")),
        },
        VerifyGroup::Scene => {
            let rep = run_scene_verification(root);
            let passed = rep.cases.iter().filter(|c| c.passed).count();
            let total = rep.cases.len();
            (
                if rep.all_passed {
                    TestStatus::Passed
                } else {
                    TestStatus::Failed
                },
                format!("{passed}/{total} cases passed"),
            )
        }
        VerifyGroup::Structures => {
            let rep = run_structures_verification(Some(&root.join("materials")));
            let passed = rep.cases.iter().filter(|c| c.passed).count();
            let total = rep.cases.len();
            (
                if rep.all_passed {
                    TestStatus::Passed
                } else {
                    TestStatus::Failed
                },
                if rep.all_passed {
                    "all passed".to_string()
                } else {
                    format!("{passed}/{total} cases passed")
                },
            )
        }
        VerifyGroup::Live => {
            let rep = run_live_verification();
            let passed = rep.cases.iter().filter(|c| c.passed).count();
            let total = rep.cases.len();
            (
                if rep.all_passed {
                    TestStatus::Passed
                } else {
                    TestStatus::Failed
                },
                if rep.all_passed {
                    "all passed".to_string()
                } else {
                    format!("{passed}/{total} gates passed")
                },
            )
        }
        VerifyGroup::Tier => match probe_gpu() {
            Ok(report) => {
                let value = verify_tier(&report);
                let banner = value["banner"].as_str().unwrap_or("").to_string();
                // A report with no boolean verdict is not "not all passed":
                // it means the tier probe's own output stopped carrying
                // `all_passed`, which is a different fault and is named.
                match value["all_passed"].as_bool() {
                    Some(true) => (TestStatus::Passed, format!("banner: {banner}")),
                    Some(false) => (
                        TestStatus::Failed,
                        format!("banner: {banner} — a tier check failed"),
                    ),
                    None => (
                        TestStatus::Failed,
                        "the tier report carried no all_passed verdict".to_string(),
                    ),
                }
            }
            Err(e) => (TestStatus::Failed, format!("GPU probe failed: {e}")),
        },
        VerifyGroup::GpuLbmBench => match run_lbm_gpu_bench(32, 32, 32, 5) {
            Ok(b) => {
                // A throughput of zero is a bench that moved no data. The old
                // `>= 0.0` marked it passed, so the one number that proves the
                // bench did nothing was the number that let it through.
                let passed = b.mlups.is_finite() && b.mlups > 0.0;
                (
                    if passed {
                        TestStatus::Passed
                    } else {
                        TestStatus::Failed
                    },
                    if passed {
                        format!("MLUPS {:.1}", b.mlups)
                    } else {
                        format!("MLUPS {:.1} — the bench reported no throughput", b.mlups)
                    },
                )
            }
            Err(blackbird_gpu::GpuError::NoAdapter) => {
                (TestStatus::Skipped, "skipped — no adapter".to_string())
            }
            Err(e) => (TestStatus::Failed, format!("GPU bench failed: {e}")),
        },
        VerifyGroup::Demo => match run_demo_suite(root, |_| {}) {
            Ok(suite) => {
                let passed = suite.solvers.iter().filter(|s| s.passed).count();
                let total = suite.solvers.len();
                (
                    if suite.all_passed {
                        TestStatus::Passed
                    } else {
                        TestStatus::Failed
                    },
                    format!("{passed}/{total} solvers, {:.1} ms", suite.total_wall_ms),
                )
            }
            Err(e) => (TestStatus::Failed, format!("demo suite failed: {e}")),
        },
        VerifyGroup::ReferenceLibrary => match validate_reference_library(root) {
            Ok(report) => {
                let summary = report
                    .entries
                    .iter()
                    .filter(|e| !e.provenance_complete)
                    .map(|e| e.id.as_str())
                    .collect::<Vec<_>>()
                    .join(", ");
                (
                    if report.all_ok {
                        TestStatus::Passed
                    } else {
                        TestStatus::Failed
                    },
                    if summary.is_empty() {
                        format!("{}/{} entries ok", report.entries_ok, report.entries_checked)
                    } else {
                        format!(
                            "{}/{} entries ok; incomplete provenance: {summary}",
                            report.entries_ok, report.entries_checked
                        )
                    },
                )
            }
            Err(e) => (
                TestStatus::Failed,
                format!("reference library failed to load: {e}"),
            ),
        },
        VerifyGroup::Rigid => {
            // R3 XPBD evolution gates (free-fall, resting box+sphere),
            // run through the real solver in blackbird-solvers::verify.
            let rep = run_rigid_verification();
            let passed = rep.cases.iter().filter(|c| c.passed).count();
            let total = rep.cases.len();
            (
                if rep.all_passed {
                    TestStatus::Passed
                } else {
                    TestStatus::Failed
                },
                format!("{passed}/{total} cases passed"),
            )
        }
    }
}

/// Fresh-app test-group selection: all groups except Live (slow —
/// minutes in release). Shared by the app default and by project
/// load when a project stores an empty `test_groups` list.
const DEFAULT_TEST_SELECTED: [bool; 10] =
    [true, true, true, true, false, true, true, true, true, true];

/// A shell heavy job admitted to the registry queue, waiting for the
/// HeavyCpu slot. Payloads are captured at submit (scene snapshot,
/// verify selection/root), so queued work describes what was submitted.
enum PendingShellJob {
    Solve {
        id: JobId,
        scene: Box<CaseScene>,
        base_dir: PathBuf,
    },
    Demo {
        id: JobId,
    },
    Verify {
        id: JobId,
        selected: [bool; 10],
        stop_on_first_failure: bool,
        root: PathBuf,
    },
}

impl PendingShellJob {
    fn id(&self) -> JobId {
        match self {
            Self::Solve { id, .. } | Self::Demo { id } | Self::Verify { id, .. } => *id,
        }
    }
    fn kind(&self) -> JobKind {
        match self {
            Self::Solve { .. } => JobKind::SceneSolve,
            Self::Demo { .. } => JobKind::DemoSuite,
            Self::Verify { .. } => JobKind::VerifyGroups,
        }
    }
}

struct BlackbirdApp {
    /// The open saved run, if any. Drives the case tree and views.
    run: Option<SavedRun>,
    /// The case matched to the open run by receipt hash, if found.
    /// Kept as `MatchedScene` (not just the scene) so its `base_dir`
    /// can resolve the stored XFoil reference table for the run.
    matched_scene: Option<MatchedScene>,
    /// Stored XFoil reference for the open run, computed once when the
    /// run opens (`xfoil_reference_for_run`): `(ref_cl, ref_cd, source)`.
    /// The source string is leaked once per run open so it can serve as
    /// the `&'static str` that `MeasuredValue::reference_source` takes;
    /// one small string per opened run, never per frame.
    run_xfoil_ref: Option<(f64, f64, &'static str)>,
    /// True when the shown 3D geometry is not part of the open run.
    geometry_is_demo: bool,
    /// Bumped on every successful open so the viewport re-uploads.
    snapshot_version: u64,
    /// Optional `--scene <file>` candidate for the hash lookup.
    scene_path: Option<PathBuf>,
    /// The built-in first-flight scene, shown before any run opens.
    demo_scene: CaseScene,
    /// Undo/redo and dirty-state history for inspector edits.
    edit_history: EditHistory,
    /// Debounced autosave journal for the dirty scene (P1-2 slice).
    autosave: AutosaveJournal,
    /// Startup recovery offer: journal path, or a named corrupt-journal
    /// error the user can discard. `None` once decided.
    autosave_recovery: Option<Result<PathBuf, String>>,
    /// Unsaved-changes close prompt is showing.
    close_prompt: bool,
    /// User chose Discard & close; let the next close request through.
    allow_close: bool,
    camera: OrbitCamera,
    show_streamlines: bool,
    show_slice: bool,
    show_wireframe: bool,
    show_grid: bool,
    flat_shading: bool,
    clip_enabled: bool,
    clip_z: f32,
    /// Deflection exaggeration for the structural display. 1.0 is true scale;
    /// the colour-bar label always prints the factor in force.
    displacement_exaggeration: f32,
    /// Sun and sky lighting for the 3D view (one state, one upload).
    lighting: Lighting,
    colormap: ColorMap,
    scalar_range: ScalarRange,
    show_contour: bool,
    snapshot: Arc<DisplaySnapshot>,
    logs: Vec<String>,
    hover_hit: Option<PickHit>,
    last_frame_ms: f32,
    render_scale: f32,
    screenshot_out: Option<PathBuf>,
    /// Requested capture size from `--screenshot-size` (item 20): the
    /// capture path resizes the viewport to this before the screenshot,
    /// so the picture is taken at the stated size.
    screenshot_size: Option<(u32, u32)>,
    frames_rendered: u32,
    screenshot_requested: bool,
    /// Text field for the run-file path (Open Run box).
    run_path_text: String,
    /// Text field for the project-file path (Project dialog).
    project_path_text: String,
    /// Open project dialog, if any.
    project_dialog: Option<ProjectDialogMode>,
    /// The persisted preferences loaded at startup.
    preferences: Preferences,
    /// Where preference changes persist (injectable for tests).
    preferences_path: PathBuf,
    /// Settings window open, if any.
    settings_dialog: bool,
    /// Draft edited in the Settings window; saved on Save.
    settings_draft: Preferences,
    /// Materials window open, if any.
    materials_dialog: bool,
    /// Text field for the materials directory (Materials window).
    materials_dir_text: String,
    /// Built-in materials loaded from the materials directory.
    materials: Vec<MaterialRecord>,
    /// Last materials load failure, if any.
    materials_error: Option<String>,
    /// Name of the material selected in the Materials window.
    materials_selected: Option<String>,
    /// Named Selections window open, if any (F12).
    selections_dialog: bool,
    /// Live solver handle (Phase L0-L4).
    /// The chosen mode shown in the selector, and the mode the
    /// live solver actually runs. The selector writes the first.
    /// `spawn_live_mode` sets the second. Keeping them apart lets
    /// the frame handler detect a real mode change.
    live_mode: LiveSimMode,
    live_active_mode: Option<LiveSimMode>,
    /// The mod `live_stepper` selected in the picker, if any. `None` selects
    /// the builtin `live_mode`. Kept separate so unloading the mod falls back
    /// to the builtin the user last had instead of leaving no selection.
    live_mod: Option<LiveModMode>,
    /// The mod capability address the running worker calls, when a dynamic
    /// stepper is what runs (an additive mod, or a mod overriding the
    /// selected builtin slot). `None` means the first-party stepper runs.
    live_active_mod: Option<String>,
    /// The running stepper's time step, for the real-time readout. Builtins
    /// set it at spawn; a dynamic stepper reports its `describe` `dt_s`.
    live_dt_s: f64,
    /// The last worker error already written to the log, so one refusal is
    /// reported once instead of every frame. A non-finite mod answer ends the
    /// worker through this channel; the log names the path.
    live_error_shown: Option<String>,
    live_handle: Option<LiveHandle>,
    live_running: bool,
    live_speed: f64,
    live_body_fx: f64,
    live_inlet_u: f64,
    live_aoa_deg: f64,
    live_gust_amp: f64,
    live_tip_load_n: f64,
    live_frame_needs_camera: bool,
    /// Probe state for the UI harness (`--mode-probe <file>`).
    /// The harness drives the real `ui` frames. It records only
    /// the states the frame handler sets. The probe writes no
    /// app state. See `probe_ui`.
    mode_probe: Option<PathBuf>,
    /// Live rects captured from the real widgets, for the harness
    /// clicks. Each click target is read from the last frame.
    probe_rects: ProbeRects,
    mode_probe_step: u32,
    live_latest_frame: Option<LiveFrame>,
    live_monitors: Vec<MonitorSample>,
    tier_banner_text: String,
    demo_rx: Option<std::sync::mpsc::Receiver<DemoUiMsg>>,
    demo_running: bool,
    demo_completed_solvers: usize,
    demo_status: String,
    demo_result: Option<DemoSuiteResult>,
    /// Tests window open, if any.
    tests_dialog: bool,
    /// Unified Workbench Studio window open (Phase P8).
    workbench_dialog: bool,
    /// Unified Workbench Studio state (Phase P8).
    workbench_state: blackbird_ui::workbench::WorkbenchState,
    /// Interactive CAD/CAE Bracket Workbench window open (Milestone 2).
    cad_panel_dialog: bool,
    /// Interactive CAD/CAE Bracket Workbench state (Milestone 2).
    cad_panel: blackbird_ui::cad_panel::CadPanelState,
    /// Exact bracket structural results view (real OCCT -> Gmsh -> solver data).
    bracket_results: blackbird_ui::bracket_results::BracketResultsState,
    /// Active tab in the Tests window.
    tests_tab: TestsTab,
    /// One checkbox per verify group, in `VerifyGroup::all()` order.
    test_selected: [bool; 10],
    /// Stop the run after the first failed group.
    stop_on_first_failure: bool,
    /// A test run is in progress on the worker thread.
    tests_running: bool,
    tests_rx: Option<std::sync::mpsc::Receiver<TestUiMsg>>,
    /// Per-group results of the last (or running) test run.
    tests_results: Vec<TestGroupResult>,
    /// One-line status of the test run.
    tests_status: String,
    /// Rigid live tier (R9): the stepper owns scene+solver; the
    /// UI only calls it and renders its summary/body poses.
    rigid_live: Option<RigidLiveStepper>,
    /// Rigid Bodies (Live) window open.
    rigid_dialog: bool,
    /// Advance the rigid stepper each frame while true.
    rigid_running: bool,
    /// Where the rigid scene came from (scene block vs demo).
    rigid_source: String,
    /// Extensions Manager window open. The manager boots the extension host
    /// lazily the first time it opens, so a view of a saved run never loads a
    /// mod unless the user asks for the window.
    extensions_dialog: bool,
    /// Personalised launcher window open, if any.
    launcher_dialog: bool,
    launcher_panel: blackbird_ui::launcher_panel::LauncherPanel,
    /// The manager itself: the registry, the loaded panels, the 3D overlays.
    extensions: blackbird_ui::extensions_manager::ExtensionsManager,
    /// The snapshot as the scene built it, before any mod overlay was
    /// composited. Kept so an unload restores the unmodded picture exactly
    /// instead of accumulating one overlay on top of the last.
    base_snapshot: Arc<DisplaySnapshot>,
    /// The overlay set the current `snapshot` was composed from, so a frame
    /// does not re-compose what it already shows.
    overlay_drawn: Option<u64>,
    /// Extensions probe state (`--extensions-probe <file>`), if any.
    extensions_probe: Option<ExtensionProbe>,
    /// Versioning panel window open, and its state (backed by `blackbird-vcs`).
    versioning_dialog: bool,
    versioning: blackbird_ui::versioning_panel::VersioningPanel,
    /// Remote jobs panel window open, and its state (backed by `blackbird-remote`).
    remote_dialog: bool,
    remote: blackbird_ui::remote_panel::RemotePanel,
    /// Phase-3 acceptance probe (`--phase3-probe <file>`), if any.
    phase3_probe: Option<Phase3Probe>,
    /// Active workspace tab (Slice 2 shell). Curates docked-panel
    /// visibility; capabilities stay reachable via the action registry.
    workspace: blackbird_ui::workspace::Workspace,
    /// Command-palette state (Ctrl+K / F3). Data only; rendering in `ui()`.
    palette: blackbird_ui::workspace::PaletteState,
    /// The action registry (one table: menu, toolbar, palette, shortcuts).
    actions: Vec<blackbird_ui::workspace::ActionDef>,
    /// Active design system theme (Dark/Light, density, UI zoom scale).
    design: DesignTheme,
    /// Viewport backdrop mode (MatchTheme / StudioDark / StudioLight / OutdoorSky).
    backdrop: BackdropKind,
    /// Per-frame PBR viewport color grading (exposure, contrast, saturation, tonemap).
    color_grade: ColorGrade,
    /// Pending flag: apply `self.design` to egui context on the next frame pass.
    design_dirty: bool,
    /// User-toggled docked panel visibility.
    show_left_panel: bool,
    show_right_panel: bool,
    show_bottom_panel: bool,
    /// Active tab inside the bottom dock.
    bottom_tab: BottomTab,
    /// Body selected in the outliner tree.
    selected_body: Option<String>,
    /// Filter query for the bottom Console tab.
    console_filter: String,
    /// About dialog open flag.
    about_dialog: bool,
    /// Start Here / first-model guide window open.
    start_dialog: bool,
    /// Transient notice shown in the status bar (message, expires_at).
    status_notice: Option<(String, Instant)>,
    /// Text queued for the system clipboard (CopyDiagnostics); drained
    /// in `ui()` where the egui context is available.
    pending_clipboard: Option<String>,
    /// Solve-current-scene worker channel (same pattern as the demo
    /// suite: a RANS/LBM scene must not freeze the frame loop).
    solve_rx: Option<std::sync::mpsc::Receiver<Result<blackbird_ui::solve_panel::SolveOutcome, String>>>,
    solve_running: bool,
    solve_state: blackbird_ui::solve_panel::ShellSolveState,
    solve_snapshot: Option<blackbird_ui::solve_panel::ShellSolveSnapshot>,
    solve_cancel: blackbird_core::CancelToken,
    /// Last solve status/refusal line, shown in Residuals + Agent tabs.
    solve_status: String,
    /// Last finished solve of the current scene, if any this session.
    last_solve: Option<blackbird_ui::solve_panel::SolveOutcome>,
    /// Every dispatched registry action, for the Agent tab.
    action_log: blackbird_ui::solve_panel::ActionLog,
    /// The one shell job registry (PR-36b): CAD, scene solve, demo,
    /// verify, workbench and extension builds all admit through it.
    job_registry: SharedJobRegistry,
    /// Shell jobs queued in the registry, FIFO.
    pending_shell_jobs: VecDeque<PendingShellJob>,
    solve_job_id: Option<JobId>,
    demo_job_id: Option<JobId>,
    demo_cancel: blackbird_core::CancelToken,
    tests_job_id: Option<JobId>,
    tests_cancel: blackbird_core::CancelToken,
}

/// State of the Phase-3 acceptance harness (`--phase3-probe <file>`).
///
/// Drives the two new panels through their real library paths against a
/// temp two-branch versioning store and a loopback worker, opens the
/// Extensions Manager, and writes one screenshot per panel plus the
/// viewport (`ui_phase3_*.png`) beside the log file. See `phase3_probe_ui`.
struct Phase3Probe {
    log: PathBuf,
    project_root: PathBuf,
    step: u32,
    /// Frame the current step was entered on (the view is held until its
    /// screenshot lands, so a late callback cannot capture the next panel).
    step_frame: u64,
    finished: bool,
    failures: Vec<String>,
    worker: Option<blackbird_remote::WorkerHandle>,
    token_env: String,
    start_frame: u64,
    started: Option<std::time::Instant>,
    job_id: String,
    vcs_branches: usize,
    vcs_commits: usize,
    vcs_diff_fields: usize,
    vcs_conflicts: usize,
    worker_profile: String,
    adapter: String,
    shots: Vec<String>,
    provenance: String,
}

/// State of the extensions harness (`--extensions-probe <file>`).
///
/// The harness drives the real manager (boot, load, reload, unload) and the
/// real frame loop's overlay recomposition, asserts the overlay changes the
/// picture, that a reload swaps the composed geometry, and that unload
/// restores the base snapshot bit-identically. It logs each step beside the
/// probe file and writes screenshots (`ui_ext_base.png`, `ui_ext_loaded.png`,
/// `ui_ext_unloaded.png`, `ui_ext_reloaded.png`). See `extensions_probe_ui`.
struct ExtensionProbe {
    /// Where the step lines are appended; `<file>.with_extension("done")`
    /// receives the final verdict.
    log: PathBuf,
    /// Fixture project root (`extensions/` lives under it).
    project_root: PathBuf,
    step: u32,
    base_fingerprint: u64,
    base_version: u64,
    base_vertex_count: usize,
    loaded_fingerprint: u64,
    loaded_vertex_count: usize,
    /// Set once the verdict has been written, so the frames between the
    /// `Close` command and the window actually closing do not append the
    /// `done` line again.
    finished: bool,
    failures: Vec<String>,
}

/// The id of the declarative mod the extensions probe writes and loads.
const PROBE_EXT_ID: &str = "user.ui_probe";

/// What the binary was asked to start with.
///
/// These are verification and inspection routes, not simulation inputs: they
/// choose what the window opens and what `--screenshot-out` captures. Grouped
/// because they travel together from `main` through `BlackbirdApp::new` and
/// nowhere else.
#[derive(Debug, Clone, Default)]
struct StartArgs {
    screenshot_out: Option<PathBuf>,
    run_path: Option<PathBuf>,
    scene_path: Option<PathBuf>,
    mode_probe: Option<PathBuf>,
    /// Extensions probe log path (`--extensions-probe <file>`).
    extensions_probe: Option<PathBuf>,
    /// Phase-3 acceptance probe log path (`--phase3-probe <file>`).
    phase3_probe: Option<PathBuf>,
    /// Saved bracket document opened in the structural results view at start
    /// (`--bracket-doc <file>`).
    bracket_document: Option<PathBuf>,
    open_materials: bool,
    select_material: Option<String>,
    /// `(azimuth_deg, elevation_deg)` for the starting camera.
    ///
    /// Every shipped view looks *down* at the model: the default elevation is
    /// 24 deg and the half-FOV is 22.5 deg, so the horizon never enters a
    /// screenshot. That meant no picture could verify the sky at all — the
    /// cloud deck, the below-horizon gradient and the sun's aureole were
    /// unreachable from `--screenshot-out`. An angle is a stated number, so it
    /// is parsed and refused by name rather than nudged.
    camera_deg: Option<(f32, f32)>,
    rigid_live_flag: bool,
    /// Requested capture size `(width_px, height_px)` from
    /// `--screenshot-size WxH` (item 20).
    ///
    /// The capture path sizes the viewport to this before frame 4, so the
    /// screenshot is taken at the stated size rather than whatever the
    /// window manager chose. `None` keeps the default 1000x650 window.
    screenshot_size: Option<(u32, u32)>,
    /// Starting workspace from `--workspace <name>` (Slice 2 evidence path:
    /// screenshot a non-default workspace). `None` = Model.
    start_workspace: Option<blackbird_ui::workspace::Workspace>,
    /// Open the command palette at start (--open-palette): puts the
    /// fuzzy-search surface in the frame a screenshot captures.
    open_palette: bool,
    /// Open the personalised launcher at start (--open-launcher).
    open_launcher: bool,
    /// Deterministic UI state-machine probe for screenshot verification
    /// (`--probe-state solve-running|invalid-input|stale-results|save-reopen`).
    probe_state: Option<String>,
    /// Optional theme override (`--theme dark|light`).
    theme: Option<ThemeKind>,
    /// Optional UI zoom scale override (`--ui-scale 0.85..=2.0`).
    ui_scale: Option<f32>,
    /// Optional density override (`--density compact|comfortable`).
    density: Option<Density>,
    /// Optional viewport backdrop override (`--backdrop ...`).
    backdrop: Option<BackdropKind>,
    /// Positional file argument (desktop-entry `%F`, drag-and-drop, or a
    /// plain path on the command line): routed by content to the run,
    /// project, or scene opener. Ignored when --run/--scene is given.
    positional_path: Option<PathBuf>,
}

impl BlackbirdApp {
    /// Whether any modal or overlay dialog window is currently open.
    /// Used to hide viewport-floating chrome such as the orientation gizmo
    /// so it never paints over a dialog.
    fn any_modal_open(&self) -> bool {
        self.launcher_dialog
            || self.palette.open
            || self.project_dialog.is_some()
            || self.settings_dialog
            || self.materials_dialog
            || self.selections_dialog
            || self.tests_dialog
            || self.workbench_dialog
            || self.cad_panel_dialog
            || self.rigid_dialog
            || self.extensions_dialog
            || self.versioning_dialog
            || self.remote_dialog
            || self.about_dialog
            || self.start_dialog
    }

    /// Installs a scene snapshot, remembering the unmodded picture.
    ///
    /// Every geometry path goes through here so a mod overlay is always
    /// composed on top of the *scene*, never on top of the previous frame's
    /// composite: an unload that returned to the old snapshot would otherwise
    /// leave one overlay's vertices behind.
    fn adopt_snapshot(&mut self, snap: Arc<DisplaySnapshot>) {
        self.base_snapshot = Arc::clone(&snap);
        self.snapshot = snap;
        self.overlay_drawn = None;
    }

    fn new(cc: &eframe::CreationContext<'_>, start: StartArgs) -> Self {
        // Design system: bundled fonts registered once at startup. Theme,
        // density, and scale are applied below after loading preferences
        // (with optional CLI overrides).
        cc.egui_ctx.set_fonts(blackbird_ui::design::font_definitions());
        let StartArgs {
            screenshot_out,
            run_path,
            scene_path,
            mode_probe,
            extensions_probe,
            phase3_probe,
            bracket_document,
            open_materials,
            select_material,
            camera_deg,
            rigid_live_flag,
            screenshot_size,
            start_workspace,
            open_palette,
            open_launcher,
            probe_state,
            theme: cli_theme,
            ui_scale: cli_scale,
            density: cli_density,
            backdrop: cli_backdrop,
            positional_path,
        } = start;
        let extensions_probe = extensions_probe.map(|log| {
            // Start a clean log: appending to a previous run's lines would
            // make the verdict ambiguous to a reader.
            let _ = std::fs::remove_file(&log);
            let _ = std::fs::remove_file(log.with_extension("done"));
            ExtensionProbe {
                project_root: extensions_probe_project(&log),
                log,
                step: 0,
                base_fingerprint: 0,
                base_version: 0,
                base_vertex_count: 0,
                loaded_fingerprint: 0,
                loaded_vertex_count: 0,
                finished: false,
                failures: Vec::new(),
            }
        });
        let phase3_probe = phase3_probe.map(|log| {
            let _ = std::fs::remove_file(&log);
            let _ = std::fs::remove_file(log.with_extension("done"));
            let project_root = phase3_probe_project(&log);
            for view in ["viewport", "extensions", "versioning", "remote"] {
                let _ = std::fs::remove_file(phase3_probe_shot(&log, view));
            }
            Phase3Probe {
                project_root,
                log,
                step: 0,
                step_frame: 0,
                finished: false,
                failures: Vec::new(),
                worker: None,
                token_env: format!("BLACKBIRD_UI_PHASE3_TOKEN_{}", std::process::id()),
                start_frame: 0,
                started: Some(std::time::Instant::now()),
                job_id: String::new(),
                vcs_branches: 0,
                vcs_commits: 0,
                vcs_diff_fields: 0,
                vcs_conflicts: 0,
                worker_profile: String::new(),
                adapter: String::new(),
                shots: Vec::new(),
                provenance: String::new(),
            }
        });
        let extensions_root = extensions_probe
            .as_ref()
            .map(|p| p.project_root.clone())
            .unwrap_or_else(|| std::env::current_dir().unwrap_or_else(|_| PathBuf::from(".")));
        if mode_probe.is_some() {
            cc.egui_ctx.add_plugin(ProbePlugin {
                state: Arc::new(std::sync::Mutex::new(ProbePluginState::default())),
            });
        }
        if let Some(render_state) = &cc.wgpu_render_state {
            let res = ViewportRenderResources::new(&render_state.device, render_state.target_format);
            render_state.renderer.write().callback_resources.insert(res);
        }

        let tier_banner_text = probe_gpu()
            .map(|r| tier_banner(&r))
            .unwrap_or_else(|e| format!("Tier: cpu_fallback - probe failed ({e})"));
        let (preferences, prefs_warning) = Preferences::load();
        let mut design = DesignTheme::from_prefs(
            &preferences.theme,
            &preferences.density,
            preferences.ui_scale,
        );
        if let Some(k) = cli_theme {
            design.kind = k;
        }
        if let Some(d) = cli_density {
            design.density = d;
        }
        if let Some(s) = cli_scale {
            design.scale = s.clamp(
                blackbird_ui::design::UI_SCALE_MIN,
                blackbird_ui::design::UI_SCALE_MAX,
            );
        }
        design.apply(&cc.egui_ctx);
        let backdrop = cli_backdrop
            .unwrap_or_else(|| BackdropKind::from_pref(&preferences.viewport_backdrop));
        let colormap = colormap_from_project_str(&preferences.default_colormap)
            .unwrap_or(ColorMap::Viridis);
        // The startup live mode follows the preferences default
        // ("poiseuille" on fresh preferences), not the old hardcoded
        // `LiveSimMode::UvlmWing`.
        let live_mode = live_mode_from_project_str(&preferences.default_live_mode)
            .unwrap_or(LiveSimMode::UvlmWing);
        let project_dir = preferences.default_project_dir.clone().unwrap_or_else(|| {
            std::env::current_dir()
                .map(|p| p.display().to_string())
                .unwrap_or_else(|_| ".".to_string())
        });
        let project_path_text = PathBuf::from(project_dir)
            .join("project.blackbird.json")
            .display()
            .to_string();
        let (snap, demo_scene, demo_range) = first_flight_snapshot(colormap.clone());
        // The unmodded picture, kept apart from `snapshot`: a mod overlay is
        // composed on top of this every time the set changes, so an unload
        // restores exactly the scene and never stacks one overlay on another.
        let base_snapshot = Arc::clone(&snap);
        let mut app = Self {
            run: None,
            matched_scene: None,
            run_xfoil_ref: None,
            geometry_is_demo: true,
            snapshot_version: 1,
            scene_path: scene_path.clone(),
            edit_history: EditHistory::new(demo_scene.clone()),
            demo_scene,
            camera: {
                let mut cam = OrbitCamera::default();
                // `frame_bounds` sets the target and the distance but never the
                // viewing direction, so an angle stated here survives the scene
                // and run loads that follow.
                if let Some((az, el)) = camera_deg {
                    cam.azimuth_rad = az.to_radians();
                    cam.elevation_rad = el.to_radians();
                }
                cam
            },
            show_streamlines: true,
            show_slice: true,
            show_wireframe: false,
            show_grid: true,
            flat_shading: false,
            clip_enabled: false,
            clip_z: 0.0,
            displacement_exaggeration: DEFAULT_DISPLACEMENT_EXAGGERATION,
            lighting: Lighting::default(),
            colormap,
            scalar_range: demo_range,
            show_contour: true,
            snapshot: snap,
            logs: vec!["Opened Blackbird viewport. No run file open; showing the first-flight scene (display mesh only, no solve).".to_string()],
            hover_hit: None,
            last_frame_ms: 16.0,
            render_scale: 1.0,
            screenshot_out,
            screenshot_size,
            frames_rendered: 0,
            screenshot_requested: false,
            run_path_text: run_path
                .as_ref()
                .map(|p| p.display().to_string())
                .unwrap_or_default(),
            project_path_text,
            project_dialog: None,
        autosave: AutosaveJournal::new(AutosaveJournal::default_path()),
        autosave_recovery: None,
        close_prompt: false,
        allow_close: false,
            preferences: preferences.clone(),
            preferences_path: Preferences::path(),
            settings_dialog: false,
            settings_draft: preferences.clone(),
            materials_dialog: false,
            materials_dir_text: "materials".to_string(),
            materials: Vec::new(),
            materials_error: None,
            materials_selected: None,
            selections_dialog: false,
            live_mode,
            live_active_mode: None,
            live_mod: None,
            live_active_mod: None,
            live_dt_s: 0.001,
            live_error_shown: None,
            live_handle: None,
            live_running: false,
            live_speed: 1.0,
            live_body_fx: 1e-5,
            live_inlet_u: 0.05,
            live_aoa_deg: 4.0,
            live_gust_amp: 0.0,
            live_tip_load_n: -1000.0,
            live_frame_needs_camera: false,
            live_latest_frame: None,
            live_monitors: Vec::new(),
            mode_probe,
            probe_rects: ProbeRects::default(),
            mode_probe_step: 0,
            tier_banner_text,
            demo_rx: None,
            demo_running: false,
            demo_completed_solvers: 0,
            demo_status: String::new(),
            demo_result: None,
            tests_dialog: false,
            workbench_dialog: false,
            workbench_state: blackbird_ui::workbench::WorkbenchState::default(),
            cad_panel_dialog: false,
            cad_panel: blackbird_ui::cad_panel::CadPanelState::default(),
            bracket_results: blackbird_ui::bracket_results::BracketResultsState::new(),
            tests_tab: TestsTab::What,
            // All groups selected except Live (slow — minutes in release).
            test_selected: DEFAULT_TEST_SELECTED,
            stop_on_first_failure: false,
            tests_running: false,
            tests_rx: None,
            tests_results: Vec::new(),
            tests_status: String::new(),
            rigid_live: None,
            rigid_dialog: false,
            rigid_running: false,
            rigid_source: String::new(),
            extensions_dialog: false,
            launcher_dialog: false,
            launcher_panel: blackbird_ui::launcher_panel::LauncherPanel::new(),
            extensions: blackbird_ui::extensions_manager::ExtensionsManager::new(extensions_root),
            base_snapshot,
            overlay_drawn: None,
            extensions_probe,
            versioning_dialog: false,
            versioning: blackbird_ui::versioning_panel::VersioningPanel::new(
                std::env::current_dir().unwrap_or_else(|_| PathBuf::from(".")),
            ),
            remote_dialog: false,
            remote: blackbird_ui::remote_panel::RemotePanel::new(),
            phase3_probe,
            workspace: blackbird_ui::workspace::Workspace::Model,
            palette: blackbird_ui::workspace::PaletteState::default(),
            actions: blackbird_ui::workspace::default_actions(),
            design,
            backdrop,
            color_grade: ColorGrade::default(),
            design_dirty: false,
            show_left_panel: preferences.show_left_panel,
            show_right_panel: preferences.show_right_panel,
            show_bottom_panel: preferences.show_bottom_panel,
            bottom_tab: BottomTab::Residuals,
            selected_body: None,
            console_filter: String::new(),
            about_dialog: false,
            start_dialog: true,
            status_notice: None,
            pending_clipboard: None,
            solve_rx: None,
            solve_running: false,
            solve_state: blackbird_ui::solve_panel::ShellSolveState::Idle,
            solve_snapshot: None,
            solve_cancel: blackbird_core::CancelToken::new(),
            solve_status: String::new(),
            last_solve: None,
            action_log: blackbird_ui::solve_panel::ActionLog::new(),
            job_registry: SharedJobRegistry::default(),
            pending_shell_jobs: VecDeque::new(),
            solve_job_id: None,
            demo_job_id: None,
            demo_cancel: blackbird_core::CancelToken::new(),
            tests_job_id: None,
            tests_cancel: blackbird_core::CancelToken::new(),
        };
        // One registry for every heavy owner (PR-36b).
        app.cad_panel.set_job_registry(app.job_registry.clone());
        app.workbench_state
            .set_job_registry(app.job_registry.clone());
        app.extensions.set_job_registry(app.job_registry.clone());
        if let Some(warning) = prefs_warning {
            app.report_visible_error(warning);
        }
        app.autosave_recovery = app.autosave.pending_recovery();
        if app.autosave_recovery.is_some() {
            app.logs.push(
                "Autosave journal found from a previous session — recover or discard it."
                    .to_string(),
            );
        }

        if let Some(path) = &run_path {
            app.open_run_file(path);
        }
        if let Some(path) = &bracket_document {
            app.bracket_results.open = true;
            if let Err(e) = app.bracket_results.open_saved_model(path) {
                app.report_visible_error(format!("Bracket results view: {e}"));
            }
        }
        // `--scene` only used to seed `scene_path`, which is consulted when a
        // run is opened. Started with `--scene` alone, the window kept the
        // first-flight demo, so a screenshot of it showed the wrong geometry.
        if app.run.is_none() {
            if let Some(path) = &scene_path {
                app.open_scene_file(path);
            }
        }
        if app.run.is_none() && scene_path.is_none() {
            if let Some(path) = &positional_path {
                app.open_positional_file(path);
            }
        }
        if rigid_live_flag {
            // Screenshot/proof path: settled state, stated in the log.
            app.start_rigid_live(120);
        }
        // A screenshot needs a way to open a window: `--open-materials` plus
        // `--select-material` is what puts a stress-strain chart on screen for
        // `--screenshot-out` to capture. Without it the only way to look at that
        // plot was to click through the menu by hand, which is why its layout
        // problems survived so long.
        if open_materials {
            app.materials_dialog = true;
            app.load_materials();
            if let Some(name) = select_material {
                app.materials_selected = Some(name);
            }
        }
        // Slice 2 evidence flags: start in a stated workspace and/or with
        // the palette open, so `--screenshot-out` can prove both surfaces.
        if let Some(w) = start_workspace {
            app.workspace = w;
            app.show_left_panel = w.show_outliner();
            app.show_right_panel = w.show_inspector();
            app.show_bottom_panel = w.show_console();
            app.bottom_tab = match w {
                Workspace::Solve => BottomTab::Residuals,
                Workspace::Results => BottomTab::CpPlot,
                Workspace::Agent => BottomTab::Agent,
                _ => BottomTab::Console,
            };
        }
        if open_palette {
            app.palette.open();
        }
        if open_launcher {
            app.launcher_dialog = true;
        }
        if let Some(state) = probe_state.as_deref() {
            app.apply_probe_state(state);
        }
        // Start Here is the plain first-launch welcome. An explicit file,
        // proof/screenshot surface, or requested window is already the
        // user's stated destination, so do not cover it.
        if run_path.is_some()
            || scene_path.is_some()
            || bracket_document.is_some()
            || rigid_live_flag
            || app.screenshot_out.is_some()
            || app.mode_probe.is_some()
            || probe_state.is_some()
            || open_materials
            || open_palette
            || open_launcher
            || start_workspace.is_some()
        {
            app.start_dialog = false;
        }
        app
    }

    /// Drives the real UI state machine into a named state for deterministic
    /// screenshot verification (`--probe-state`).
    fn apply_probe_state(&mut self, state: &str) {
        use blackbird_ui::solve_panel::ShellSolveState;
        use blackbird_ui::workspace::Workspace;
        match state {
            "solve-running" => {
                self.workspace = Workspace::Solve;
                self.show_left_panel = true;
                self.show_right_panel = true;
                self.show_bottom_panel = true;
                self.bottom_tab = BottomTab::Residuals;
                self.solve_state = ShellSolveState::Running;
                self.solve_running = true;
                self.solve_status = format!(
                    "Solving '{}' ({})…",
                    self.demo_scene.case_name,
                    self.demo_scene.solver.name()
                );
                self.logs.push(self.solve_status.clone());
            }
            "invalid-input" => {
                self.workspace = Workspace::Solve;
                self.show_left_panel = true;
                self.show_right_panel = true;
                self.show_bottom_panel = true;
                self.bottom_tab = BottomTab::Residuals;
                self.solve_state = ShellSolveState::Failed;
                self.solve_running = false;
                self.solve_status =
                    "Preflight refused: invalid input (bad_reynolds: Reynolds number must be finite and > 0)."
                        .to_string();
                self.logs.push(self.solve_status.clone());
            }
            "stale-results" => {
                self.workspace = Workspace::Solve;
                self.show_left_panel = true;
                self.show_right_panel = true;
                self.show_bottom_panel = true;
                self.bottom_tab = BottomTab::Residuals;
                self.solve_state = ShellSolveState::Stale;
                self.solve_running = false;
                self.solve_status =
                    "STALE: scene changed during solve; numbers describe the spawn snapshot, not the current scene. Solve again."
                        .to_string();
                self.logs.push(self.solve_status.clone());
            }
            "save-reopen" => {
                self.workspace = Workspace::Model;
                self.show_left_panel = true;
                self.show_right_panel = true;
                self.show_bottom_panel = true;
                self.bottom_tab = BottomTab::Console;
                let path = std::env::temp_dir().join("blackbird_probe_state.blackbird.json");
                self.save_project_file(&path);
                self.open_project_file(&path);
            }
            other => {
                self.logs.push(format!("Unknown --probe-state {other:?}"));
            }
        }
    }

    /// Records an error where a first-run user can actually see it:
    /// the log, the status bar, and the bottom dock opened on Console.
    /// Open failures used to log only, and the dock is hidden by
    /// default, so a bad --scene/--run path silently left the demo
    /// scene on screen as if it were the requested file.
    fn report_visible_error(&mut self, msg: String) {
        self.logs.push(msg.clone());
        self.set_status_notice(msg);
        self.show_bottom_panel = true;
        self.bottom_tab = BottomTab::Console;
    }

    /// Opens a positional file argument by content: a saved run
    /// (`receipt` key), a project (`schema_version` + `scene`), or a
    /// scene. The desktop entry passes `%F` this way; before this the
    /// path was silently ignored and the demo scene opened instead.
    /// An unreadable/unparseable file falls through to the scene
    /// opener, which names the read/parse failure.
    fn open_positional_file(&mut self, path: &std::path::Path) {
        let kind = std::fs::read_to_string(path)
            .ok()
            .and_then(|raw| {
                let raw = raw.strip_prefix('\u{feff}').unwrap_or(&raw);
                serde_json::from_str::<serde_json::Value>(raw).ok()
            })
            .map(|v| classify_positional_json(&v));
        match kind {
            Some(PositionalKind::Run) => self.open_run_file(path),
            Some(PositionalKind::Project) => self.open_project_file(path),
            _ => self.open_scene_file(path),
        }
    }

    /// Shows a scene file in the viewport: the drawn wing, the terrain and the
    /// planform note come from the scene itself. No solve is run.
    fn open_scene_file(&mut self, path: &std::path::Path) {
        let raw = match std::fs::read_to_string(path) {
            Ok(s) => s,
            Err(e) => {
                self.report_visible_error(format!(
                    "Could not read scene {}: {e}",
                    path.display()
                ));
                return;
            }
        };
        let scene = match CaseScene::from_json_str(&raw) {
            Ok(s) => s,
            Err(e) => {
                self.report_visible_error(format!(
                    "Could not parse scene {}: {e}",
                    path.display()
                ));
                return;
            }
        };
        let dir = path.parent().unwrap_or(Path::new("."));
        // A VLM scene of an aircraft assembly names no section: the assembly
        // carries the planform, not an airfoil file. Saying so and drawing NACA
        // 0012 beats refusing to show a wing the scene does describe.
        let (foil, foil_note) = match resolve_airfoil(&scene, dir) {
            Ok(f) => (f, None),
            Err(e) => match blackbird_core::Airfoil::naca4("0012", 65) {
                Ok(f) => (
                    f,
                    Some(format!(
                        "Scene names no airfoil section ({e}); the drawn section is NACA 0012.                          The planform, the ground and the light are the scene's own numbers."
                    )),
                ),
                Err(e) => {
                    self.report_visible_error(format!(
                        "Could not build a display section: {e}"
                    ));
                    return;
                }
            },
        };
        self.run = None;
        self.matched_scene = None;
        self.run_xfoil_ref = None;
        self.last_solve = None;
        self.solve_status.clear();
        self.demo_scene = scene.clone();
        let (light, cloud_note) = lighting_from_scene(&scene);
        self.lighting = light;
        if let Some(note) = cloud_note {
            self.logs.push(note);
        }
        self.snapshot_version += 1;
        let alpha = scene.operating_point.angle_of_attack_deg;
        let (wing, planform_note) = display_wing(&scene, self.colormap.clone());
        let (terrain, terrain_note) = scene_terrain(&scene);
        let (snap, range) = build_display_snapshot_with_assembly(
            self.snapshot_version,
            &foil,
            &[],
            alpha,
            0.0,
            wing,
            SceneDisplay {
                terrain: terrain.as_ref(),
                assembly: scene.aircraft.as_ref(),
                flight_height_m: scene.flight_height_agl_m(),
                show_actuator_disks: false,
            },
        );
        // Opening a scene is not a solve, so there is no `cl` to seed the
        // schematic flow field with. Draw the geometry and say the flow needs a
        // run, rather than putting a uniform freestream through the wing.
        let mut snap = snap;
        snap.drop_schematic_flow(
            "Streamlines and the mid-span slice are built from a bound-vortex model seeded by a \
             solved cl, and this scene was opened without a run; open a saved run file to see a \
             flow field.",
        );
        let assembly_note = snap.assembly_note().map(str::to_string);
        let height_note = snap.terrain_note().map(str::to_string);
        let snap = Arc::new(snap);
        {
            let (lo, hi) = snap.framing_bounds();
            self.camera.frame_bounds(lo, hi);
        }
        self.adopt_snapshot(snap);
        self.scalar_range = range;
        self.geometry_is_demo = false;
        for note in planform_note
            .into_iter()
            .chain(terrain_note)
            .chain(foil_note)
            .chain(assembly_note)
            .chain(height_note)
        {
            self.logs.push(note);
        }
        // Item 2: the ground under the wing is not decoration. Print the upwash
        // the VLM will actually turn into station incidence, so the picture and
        // the solver number can be read together.
        //
        // This used to print `atan(peak slope)` and call it "the slope the ground
        // adds to the wing". That is the `z = 0` contact limit, and on this very
        // case (8 m hills, 90 m wavelength) it printed 30.73 deg while the solver
        // applied 0.71 deg at the stated 30 m height. A view that quotes a number
        // 43x the one solved is worse than a view that quotes none, so the decay
        // is the same `blackbird_core` function the solver calls.
        if let Some(t) = &terrain {
            let cell = t.extent_m / (t.nx.max(2) - 1) as f64;
            let mut peak_slope = 0.0_f64;
            let mut ix = 0;
            while ix < t.nx.saturating_sub(1) {
                let x = -0.5 * t.extent_m + (ix as f64 + 0.5) * cell;
                let mut iy = 0;
                while iy < t.ny {
                    let y = -0.5 * t.extent_m + (iy as f64 + 0.5) * cell;
                    let slope = (t.height_at(x + cell, y) - t.height_at(x, y)) / cell;
                    peak_slope = peak_slope.max(slope.abs());
                    iy += 3;
                }
                ix += 3;
            }
            let wavelength = scene
                .terrain
                .as_ref()
                .map(|s| s.hill_wavelength_m)
                .unwrap_or(0.0);
            match scene.flight_height_agl_m() {
                Some(height) => {
                    // The height-decayed field is the Poisson solution over this
                    // ground, not one `exp(-2*pi*z/L)` factor: the terrain sums
                    // ripples of three wavelengths and each dies at its own rate.
                    // Same method the solver evaluates per station, so the log
                    // and the run cannot quote different physics.
                    let (peak_rad, probes) = t.peak_orographic_incidence_rad(height, 256);
                    let peak_deg = peak_rad.to_degrees();
                    let contact_deg = peak_slope.atan().to_degrees();
                    // A comparison, not a floor in front of the division: a level
                    // ground has no contact angle and no ratio to report, and a
                    // field that decays to zero incidence at this height has none
                    // either.
                    let ratio = if contact_deg > 0.0 && peak_deg > 0.0 {
                        contact_deg / peak_deg
                    } else {
                        1.0
                    };
                    self.logs.push(format!(
                        "Terrain {}x{} over {:.0} m, wavelength {wavelength:.0} m: steepest surface \
                         slope |dh/dx| {peak_slope:.4} = {contact_deg:.2} deg (the z = 0 contact \
                         limit). At the stated {height:.0} m the height-decayed field peaks at \
                         {peak_deg:.2} deg over {probes} probe points, {ratio:.0}x less. The solve \
                         samples it along the span stations, and the peak it actually applied is \
                         in the run's `terrain.peak_incidence_deg`.",
                        t.nx,
                        t.ny,
                        t.extent_m,
                    ));
                }
                None => self.logs.push(format!(
                    "Terrain {}x{} over {:.0} m, wavelength {wavelength:.0} m: steepest surface \
                     slope |dh/dx| {peak_slope:.4} = {:.2} deg at ground level. The case states no \
                     flight height, so the orographic upwash has no decay to apply and `run` \
                     will refuse it (terrain_without_flight_height). Add flight_height_m to the \
                     scene.",
                    t.nx,
                    t.ny,
                    t.extent_m,
                    peak_slope.atan().to_degrees()
                )),
            }
        }
        self.logs.push(format!(
            "Opened scene '{}' from {} ({}), drawn without a solve",
            scene.case_name,
            path.display(),
            scene.solver.name()
        ));
    }

    /// Undo the last inspector edit. Restores the previous scene snapshot,
    /// rebuilds the display, and clears any run receipt that described it.
    fn undo_edit(&mut self) -> bool {
        if self.edit_history.undo(&mut self.demo_scene) {
            self.logs.push("Undo: restored the previous scene edit.".to_string());
            self.rebuild_snapshot_after_edit();
            true
        } else {
            self.logs.push("Undo: nothing to undo.".to_string());
            false
        }
    }

    /// Redo the last undone inspector edit.
    fn redo_edit(&mut self) -> bool {
        if self.edit_history.redo(&mut self.demo_scene) {
            self.logs.push("Redo: re-applied the scene edit.".to_string());
            self.rebuild_snapshot_after_edit();
            true
        } else {
            self.logs.push("Redo: nothing to redo.".to_string());
            false
        }
    }

    /// Rebuild the display snapshot from `demo_scene` after an inspector
    /// edit. Camera stays put (editing must not yank the view); any open
    /// run receipt is cleared because it no longer describes this
    /// geometry — keeping it would quote coefficients for a wing that
    /// no longer exists.
    fn rebuild_snapshot_after_edit(&mut self) {
        if self.last_solve.take().is_some() {
            self.solve_status =
                "Geometry edited after the last solve; solve again for current numbers."
                    .to_string();
        }
        self.rebuild_snapshot_from_current_scene(
            &[],
            0.0,
            Some(
                "Geometry was edited in the inspector and has not been solved; \
                 streamlines need a run of the edited scene."
                    .to_string(),
            ),
        );
        if self.run.is_some() {
            self.run = None;
            self.matched_scene = None;
            self.run_xfoil_ref = None;
            self.logs.push(
                "Inspector edit: previous run receipt cleared (geometry changed).".to_string(),
            );
        }
    }

    /// Rebuild the display snapshot from `demo_scene` (the current
    /// scene), optionally carrying a solve's Cp surface and headline
    /// `cl` (the schematic flow seed). `flow_note` drops the schematic
    /// flow with that explanation when there is no solved `cl` to seed
    /// it — a uniform stream through a lifting wing would be a lie.
    fn rebuild_snapshot_from_current_scene(
        &mut self,
        cp_pairs: &[(f64, f64)],
        cl: f64,
        flow_note: Option<String>,
    ) {
        let scene = self.demo_scene.clone();
        let base_dir = self
            .matched_scene
            .as_ref()
            .map(|m| m.base_dir.clone())
            .unwrap_or_else(|| PathBuf::from("."));
        let (foil, foil_note) = match resolve_airfoil(&scene, &base_dir) {
            Ok(f) => (f, None),
            Err(e) => match blackbird_core::Airfoil::naca4("0012", 65) {
                Ok(f) => (f, Some(format!(
                    "Scene rebuild: scene names no airfoil section ({e}); drawn section is NACA 0012."
                ))),
                Err(e) => {
                    self.logs.push(format!("Scene rebuild failed: {e}"));
                    return;
                }
            },
        };
        self.snapshot_version += 1;
        let alpha = scene.operating_point.angle_of_attack_deg;
        let (wing, planform_note) = display_wing(&scene, self.colormap.clone());
        let (terrain, terrain_note) = scene_terrain(&scene);
        let (snap, range) = build_display_snapshot_with_assembly(
            self.snapshot_version,
            &foil,
            cp_pairs,
            alpha,
            cl,
            wing,
            SceneDisplay {
                terrain: terrain.as_ref(),
                assembly: scene.aircraft.as_ref(),
                flight_height_m: scene.flight_height_agl_m(),
                show_actuator_disks: false,
            },
        );
        let mut snap = snap;
        if let Some(note) = &flow_note {
            snap.drop_schematic_flow(note);
        }
        let assembly_note = snap.assembly_note().map(str::to_string);
        self.adopt_snapshot(Arc::new(snap));
        self.scalar_range = range;
        self.geometry_is_demo = false;
        for note in planform_note.into_iter().chain(terrain_note).chain(foil_note).chain(assembly_note) {
            self.logs.push(note);
        }
    }

    /// The scene Solve Current Scene runs, and the folder its relative
    /// paths resolve against. With a run open that is the case matched
    /// to the receipt (the geometry on screen); if that case was never
    /// found, solving the unrelated built-in scene under the run's name
    /// would be a silent substitution, so it refuses by name instead.
    fn current_scene_for_solve(&self) -> Result<(CaseScene, PathBuf), String> {
        if self.run.is_some() {
            return match &self.matched_scene {
                Some(m) => Ok((m.scene.clone(), m.base_dir.clone())),
                None => Err(
                    "Solve refused: run_open_scene_not_found — a saved run is open but the                      case behind its receipt was not found, so there is no current scene to                      solve. Open the scene file (or edit in the inspector) first."
                        .to_string(),
                ),
            };
        }
        let base_dir = self
            .scene_path
            .as_ref()
            .and_then(|p| p.parent().map(Path::to_path_buf))
            .unwrap_or_else(|| PathBuf::from("."));
        Ok((self.demo_scene.clone(), base_dir))
    }

    /// Records a finished shell job in the registry, frees its slot,
    /// and promotes the next queued shell job (other owners observe
    /// their own promotion on poll).
    fn finish_shell_job(
        &mut self,
        id: Option<JobId>,
        kind: JobKind,
        outcome: &str,
        message: Option<String>,
    ) {
        if let Some(id) = id {
            self.job_registry.finish(id);
            self.job_registry
                .record(JobRecord::new(id, kind, outcome, message));
        }
        self.promote_pending_shell_jobs();
    }

    fn promote_pending_shell_jobs(&mut self) {
        loop {
            let Some(index) = self
                .pending_shell_jobs
                .iter()
                .position(|pending| self.job_registry.is_running(pending.id()))
            else {
                return;
            };
            let Some(pending) = self.pending_shell_jobs.remove(index) else {
                return;
            };
            match pending {
                PendingShellJob::Solve {
                    id,
                    scene,
                    base_dir,
                } => self.spawn_solve(id, *scene, base_dir),
                PendingShellJob::Demo { id } => self.spawn_demo(id),
                PendingShellJob::Verify {
                    id,
                    selected,
                    stop_on_first_failure,
                    root,
                } => self.spawn_verify(id, selected, stop_on_first_failure, root),
            }
        }
    }

    fn shell_job_queued(&self, kind: JobKind) -> Option<usize> {
        self.pending_shell_jobs
            .iter()
            .find(|pending| pending.kind() == kind)
            .and_then(|pending| self.job_registry.queue_position(pending.id()))
    }

    /// Solve Current Scene through the shell registry (HeavyCpu): runs
    /// now, queues FIFO behind another heavy owner, or refuses by name
    /// when the queue is full. The outcome lands in `poll_solve`.
    fn start_solve_current_scene(&mut self) {
        if self.solve_running || self.shell_job_queued(JobKind::SceneSolve).is_some() {
            let msg = "Solve refused: solve_already_running — wait for the current solve."
                .to_string();
            self.solve_status = msg.clone();
            self.logs.push(msg.clone());
            self.set_status_notice(msg);
            return;
        }
        let (scene, base_dir) = match self.current_scene_for_solve() {
            Ok(pair) => pair,
            Err(msg) => {
                self.solve_state = blackbird_ui::solve_panel::ShellSolveState::Failed;
                self.solve_status = msg.clone();
                self.logs.push(msg.clone());
                self.set_status_notice(msg);
                self.show_bottom_panel = true;
                self.bottom_tab = BottomTab::Residuals;
                return;
            }
        };
        let snapshot = match blackbird_ui::solve_panel::ShellSolveSnapshot::capture(&scene, &base_dir) {
            Ok(snap) => snap,
            Err(msg) => { self.solve_status = msg.clone(); self.logs.push(msg); return; }
        };
        self.solve_snapshot = Some(snapshot);
        self.solve_cancel = blackbird_core::CancelToken::new();
        self.show_bottom_panel = true;
        self.bottom_tab = BottomTab::Residuals;
        let id = JobId::next();
        match self.job_registry.admit(id, JobKind::SceneSolve.class()) {
            Admission::Running => self.spawn_solve(id, scene, base_dir),
            Admission::Queued { position } => {
                self.solve_state = blackbird_ui::solve_panel::ShellSolveState::Queued;
                self.solve_status = format!(
                    "Solve queued at position {position} in the shell registry (job {id}); \
                     it starts when the HeavyCpu slot frees."
                );
                self.logs.push(self.solve_status.clone());
                self.pending_shell_jobs.push_back(PendingShellJob::Solve {
                    id,
                    scene: Box::new(scene),
                    base_dir,
                });
            }
            Admission::Refused { reason } => {
                self.job_registry.record(JobRecord::new(
                    id,
                    JobKind::SceneSolve,
                    "refused",
                    Some(reason.clone()),
                ));
                self.solve_state = blackbird_ui::solve_panel::ShellSolveState::Failed;
                self.solve_status = reason.clone();
                self.logs.push(reason.clone());
                self.set_status_notice(reason);
            }
        }
    }

    fn spawn_solve(&mut self, id: JobId, scene: CaseScene, base_dir: PathBuf) {
        self.solve_job_id = Some(id);
        self.solve_state = blackbird_ui::solve_panel::ShellSolveState::Running;
        self.solve_status = format!(
            "Solving '{}' ({})…",
            scene.case_name,
            scene.solver.name()
        );
        self.logs.push(self.solve_status.clone());
        let (tx, rx) = std::sync::mpsc::channel();
        self.solve_rx = Some(rx);
        self.solve_running = true;
        let cancel = self.solve_cancel.clone();
        let spawned = std::thread::Builder::new()
            .name("bb-shell-solve".to_string())
            .spawn(move || {
                let res = if cancel.is_cancelled() {
                    Err("solve_cancelled_before_start".to_string())
                } else {
                    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        blackbird_ui::solve_panel::solve_current_scene_cancellable(&scene, &base_dir, &cancel)
                    })) {
                        Ok(res) => res,
                        Err(payload) => Err(format!("solve_worker_panicked: {}",
                            payload.downcast_ref::<&str>().copied()
                                .or_else(|| payload.downcast_ref::<String>().map(|s| s.as_str()))
                                .unwrap_or("unknown panic payload"))),
                    }
                };
                let _ = tx.send(res);
            });
        if let Err(e) = spawned {
            self.solve_rx = None;
            self.solve_running = false;
            self.solve_state = blackbird_ui::solve_panel::ShellSolveState::Failed;
            self.solve_status = format!("Solve failed: could not spawn worker: {e}");
            self.logs.push(self.solve_status.clone());
            let job_id = self.solve_job_id.take();
            let msg = self.solve_status.clone();
            self.finish_shell_job(job_id, JobKind::SceneSolve, "failed", Some(msg));
        }
    }

    /// Cancels a queued solve without spawning it, or requests
    /// cancellation of the running solve (typed Cancelling until the
    /// worker returns; Ok-after-cancel is discarded).
    fn cancel_solve(&mut self) {
        if let Some(index) = self
            .pending_shell_jobs
            .iter()
            .position(|pending| pending.kind() == JobKind::SceneSolve)
        {
            if let Some(pending) = self.pending_shell_jobs.remove(index) {
                self.job_registry.cancel_queued(pending.id());
                self.job_registry.record(JobRecord::new(
                    pending.id(),
                    JobKind::SceneSolve,
                    "cancelled",
                    Some("cancelled while queued".into()),
                ));
                self.solve_state = blackbird_ui::solve_panel::ShellSolveState::Cancelled;
                self.solve_status =
                    "Solve cancelled while queued; it never ran.".to_string();
                self.logs.push(self.solve_status.clone());
            }
            return;
        }
        if !self.solve_running { return; }
        self.solve_cancel.cancel();
        self.solve_state = blackbird_ui::solve_panel::ShellSolveState::Cancelling;
        self.solve_status = "Cancelling solve… outcome will be discarded when the worker returns.".to_string();
        self.logs.push(self.solve_status.clone());
    }

    fn poll_solve(&mut self) {
        self.promote_pending_shell_jobs();
        let Some(rx) = &self.solve_rx else { return };
        let res = match rx.try_recv() {
            Ok(res) => res,
            Err(std::sync::mpsc::TryRecvError::Empty) => return,
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                // Worker died without sending (panic outside catch):
                // Failed, never Running/IDLE forever.
                self.solve_rx = None; self.solve_running = false;
                self.solve_state = blackbird_ui::solve_panel::ShellSolveState::Failed;
                self.solve_status = "Solve failed: solve_worker_disconnected — worker ended without a result.".to_string();
                self.logs.push(self.solve_status.clone());
                let job_id = self.solve_job_id.take();
                let msg = self.solve_status.clone();
                self.finish_shell_job(job_id, JobKind::SceneSolve, "failed", Some(msg));
                return;
            }
        };
        self.solve_rx = None;
        self.solve_running = false;
        let cancel_requested = self.solve_cancel.is_cancelled();
        match res {
            Ok(outcome) => {
                let current = self.current_scene_for_solve().ok();
                let current_hash = current.as_ref().and_then(|(scene, _)| scene.canonical_hash().ok());
                // Fail closed: no snapshot => Stale, never Current.
                let verdict = Some(match &self.solve_snapshot {
                    Some(snap) => blackbird_ui::solve_panel::classify_shell_ingest(snap, current_hash.as_deref(), current.as_ref().map(|(_, b)| b.as_path()), cancel_requested),
                    None if cancel_requested => blackbird_ui::solve_panel::ShellIngestVerdict::Cancelled,
                    None => blackbird_ui::solve_panel::ShellIngestVerdict::Stale,
                });
                match verdict {
                    Some(blackbird_ui::solve_panel::ShellIngestVerdict::Cancelled) => {
                        self.solve_state = blackbird_ui::solve_panel::ShellSolveState::Cancelled;
                        self.solve_status = "Solve cancelled; outcome discarded, previous results unchanged.".to_string();
                        self.logs.push(self.solve_status.clone());
                        let job_id = self.solve_job_id.take();
                        self.finish_shell_job(job_id, JobKind::SceneSolve, "cancelled", None);
                        return;
                    }
                    Some(blackbird_ui::solve_panel::ShellIngestVerdict::Stale) => {
                        // Edit/open during solve: retain outcome labelled
                        // Stale; do not overwrite current scene/run.
                        self.solve_state = blackbird_ui::solve_panel::ShellSolveState::Stale;
                        let mut lines = outcome.headline_lines();
                        lines.insert(0, "STALE: scene changed during solve; numbers describe the spawn snapshot, not the current scene. Solve again.".to_string());
                        for line in &lines { self.logs.push(line.clone()); }
                        self.solve_status = lines.join(" | ");
                        self.last_solve = Some(outcome);
                        let job_id = self.solve_job_id.take();
                        self.finish_shell_job(job_id, JobKind::SceneSolve, "completed_stale", None);
                        return;
                    }
                    _ => { self.solve_state = blackbird_ui::solve_panel::ShellSolveState::Completed; }
                }
                let lines = outcome.headline_lines();
                for line in &lines {
                    self.logs.push(line.clone());
                }
                self.solve_status = lines.join(" | ");
                self.set_status_notice(lines[0].clone());
                self.action_log.record("Solve finished", lines[0].clone());
                self.demo_scene = outcome.scene.clone();
                self.matched_scene = Some(MatchedScene {
                    scene: outcome.scene.clone(),
                    base_dir: outcome.base_dir.clone(),
                });
                self.run_xfoil_ref =
                    xfoil_reference_for_run(&outcome.run, self.matched_scene.as_ref()).map(
                        |(ref_cl, ref_cd, source)| {
                            (
                                ref_cl,
                                ref_cd,
                                Box::leak(source.into_boxed_str()) as &'static str,
                            )
                        },
                    );
                let cp_pairs: Vec<(f64, f64)> =
                    outcome.run.cp_surface.iter().map(|p| (p.x, p.cp)).collect();
                let cl = outcome.run.receipt.headline_coefficients.cl;
                let solver = outcome.run.receipt.solver.clone();
                self.run = Some(outcome.run.clone());
                self.last_solve = Some(outcome);
                let flow_note = (cl == 0.0).then(|| {
                    format!(
                        "Solver {solver} reported cl = 0, so there is no bound-vortex \
                         strength to seed streamlines with; the schematic flow is off."
                    )
                });
                self.rebuild_snapshot_from_current_scene(&cp_pairs, cl, flow_note);
                let job_id = self.solve_job_id.take();
                self.finish_shell_job(job_id, JobKind::SceneSolve, "completed", None);
            }
            Err(msg) => {
                self.solve_state = if cancel_requested {
                    blackbird_ui::solve_panel::ShellSolveState::Cancelled
                } else { blackbird_ui::solve_panel::ShellSolveState::Failed };
                self.solve_status = msg.clone();
                self.logs.push(msg.clone());
                self.set_status_notice(msg.clone());
                self.action_log.record("Solve refused", msg.clone());
                let job_id = self.solve_job_id.take();
                self.finish_shell_job(
                    job_id,
                    JobKind::SceneSolve,
                    if cancel_requested { "cancelled" } else { "failed" },
                    Some(msg),
                );
            }
        }
    }

    /// Opens a saved run file. On success the case tree, receipt,
    /// and 2D views switch to that run. On failure the current view
    /// stays and the reason goes to the log. No solve is run.
    fn open_run_file(&mut self, path: &std::path::Path) {
        match load_run_file(path) {
            Ok(run) => {
                let rid = run.receipt.run_id.clone();
                let cp = run.cp_surface.len();
                self.logs.push(format!(
                    "Opened run {} from {} (solver {}, Cp points {})",
                    rid,
                    path.display(),
                    run.receipt.solver,
                    cp
                ));
                self.apply_run(run);
            }
            Err(e) => {
                self.report_visible_error(format!(
                    "Could not open run file {}: {e}",
                    path.display()
                ));
            }
        }
    }

    /// Current camera/view state as a project `UiState`.
    fn current_ui_state(&self) -> UiState {
        UiState {
            camera_azimuth_deg: self.camera.azimuth_rad.to_degrees() as f64,
            camera_elevation_deg: self.camera.elevation_rad.to_degrees() as f64,
            camera_distance: self.camera.distance as f64,
            // A project file names only a built-in ramp. While a mod LUT is
            // selected the saved default stays `viridis`; the mod LUT itself
            // is a live selection offered while its mod is loaded.
            colormap: colormap_to_project_str(&self.colormap)
                .unwrap_or("viridis")
                .to_string(),
            clip_enabled: self.clip_enabled,
            clip_plane: self.clip_z as f64,
            live_mode: live_mode_to_project_str(self.live_mode).to_string(),
        }
    }

    /// Applies a project's saved UI state to the current view.
    fn apply_ui_state(&mut self, ui_state: &UiState) {
        self.camera.azimuth_rad = (ui_state.camera_azimuth_deg as f32).to_radians();
        self.camera.elevation_rad = (ui_state.camera_elevation_deg as f32).to_radians();
        self.camera.distance = ui_state.camera_distance as f32;
        if let Some(cm) = colormap_from_project_str(&ui_state.colormap) {
            self.colormap = cm;
        }
        self.clip_enabled = ui_state.clip_enabled;
        self.clip_z = ui_state.clip_plane as f32;
        if let Some(mode) = live_mode_from_project_str(&ui_state.live_mode) {
            self.live_mode = mode;
        }
    }

    /// Opens a project file: validates it through the core library,
    /// sets the scene and UI state from it, and logs the load report.
    /// No solve is run.
    fn open_project_file(&mut self, path: &Path) {
        match Project::load_with_recovery(path) {
            Ok(report) => {
                if report.recovered_from_backup {
                    self.logs.push(format!(
                        "Recovered project {} from backup {} (the main file was missing or corrupt).",
                        path.display(),
                        Project::backup_path(path).display()
                    ));
                }
                let project = report.project;
                let hash = project.scene_hash().unwrap_or_else(|_| "?".to_string());
                self.stop_live_mode();
                // A project takes over the scene panel, so any open
                // run is closed; the project scene is what is shown.
                self.run = None;
                self.matched_scene = None;
                self.run_xfoil_ref = None;
                let scene = project.scene.clone();
                self.demo_scene = scene.clone();
                self.edit_history.reset(&scene);
                // Rebuild the 3D view from the project scene's airfoil
                // when one resolves; otherwise keep the last geometry.
                if let Ok(foil) = resolve_airfoil(&scene, path.parent().unwrap_or(Path::new("."))) {
                    self.snapshot_version += 1;
                    let alpha = scene.operating_point.angle_of_attack_deg;
                    let (wing, planform_note) = display_wing(&scene, self.colormap.clone());
                    let (terrain, terrain_note) = scene_terrain(&scene);
                    let (snap, range) = build_display_snapshot_with_assembly(
                        self.snapshot_version,
                        &foil,
                        &[],
                        alpha,
                        0.0,
                        wing,
                        SceneDisplay {
                            terrain: terrain.as_ref(),
                            assembly: scene.aircraft.as_ref(),
                            flight_height_m: scene.flight_height_agl_m(),
                            show_actuator_disks: false,
                        },
                    );
                    let assembly_note = snap.assembly_note().map(str::to_string);
                    let height_note = snap.terrain_note().map(str::to_string);
                    let snap = Arc::new(snap);
                    {
            let (lo, hi) = snap.framing_bounds();
            self.camera.frame_bounds(lo, hi);
        }
                    self.adopt_snapshot(snap);
                    self.scalar_range = range;
                    self.geometry_is_demo = false;
                    if let Some(note) = planform_note {
                        self.logs.push(note);
                    }
                    if let Some(note) = terrain_note {
                        self.logs.push(note);
                    }
                    if let Some(note) = assembly_note {
                        self.logs.push(note);
                    }
                    if let Some(note) = height_note {
                        self.logs.push(note);
                    }

                }
                self.apply_ui_state(&project.ui_state);
                self.apply_test_groups(&project.settings.test_groups);
                self.logs.push(format!(
                    "Opened project '{}' from {} (scene '{}', hash {hash}, {} run refs)",
                    project.project_name,
                    path.display(),
                    project.scene.case_name,
                    project.runs.len()
                ));
                for missing in &report.missing_runs {
                    self.logs
                        .push(format!("Project warning: run file missing: {missing}"));
                }
                self.project_path_text = path.display().to_string();
                // Opening a project supersedes any autosave journal.
                // (Recovery re-opens the journal itself, then restores
                // dirty state; see the recovery dialog.)
                if self.autosave_recovery.is_none() {
                    if let Err(e) = self.autosave.clear() {
                        self.logs.push(e);
                    }
                }
            }
            Err(e) => {
                self.report_visible_error(format!(
                    "Could not open project {}: {e}",
                    path.display()
                ));
            }
        }
    }

    /// Current scene plus UI state as a project (manual save and
    /// autosave journal share this exact construction).
    fn current_project(&self) -> Project {
        let mut project = Project::new(&self.demo_scene.case_name, self.demo_scene.clone());
        project.ui_state = self.current_ui_state();
        // The test selection is stored as group names; an empty vec
        // means the fresh-app default (all groups except Live). Only
        // a selection equal to the default is stored as empty — any
        // other selection is stored explicitly, so "all groups
        // selected" (Live on) survives a save/load round-trip instead
        // of silently dropping Live on load.
        let names: Vec<String> = self
            .selected_group_names()
            .iter()
            .map(|name| name.to_string())
            .collect();
        let default_names: Vec<String> = VerifyGroup::all()
            .iter()
            .zip(DEFAULT_TEST_SELECTED.iter())
            .filter(|(_, selected)| **selected)
            .map(|(group, _)| group.name().to_string())
            .collect();
        project.settings.test_groups = if names == default_names {
            Vec::new()
        } else {
            names
        };
        project
    }

    /// Saves the current scene plus current UI state as a project file.
    fn save_project_file(&mut self, path: &Path) {
        let project = self.current_project();
        match project.save(path) {
            Ok(()) => {
                let hash = project.scene_hash().unwrap_or_else(|_| "?".to_string());
                self.logs.push(format!(
                    "Saved project '{}' to {} (scene hash {hash})",
                    project.project_name,
                    path.display()
                ));
                self.edit_history.mark_saved(&self.demo_scene);
                self.project_path_text = path.display().to_string();
                if let Err(e) = self.autosave.clear() {
                    self.logs.push(e);
                }
            }
            Err(e) => {
                self.report_visible_error(format!(
                    "Could not save project {}: {e}",
                    path.display()
                ));
            }
        }
    }

    /// (Re)loads the built-in materials from the directory named in
    /// `materials_dir_text` ("materials" by default). Display only:
    /// no solve, no file is written.
    fn load_materials(&mut self) {
        let dir = self.materials_dir_text.trim();
        let dir_path = if dir.is_empty() {
            PathBuf::from("materials")
        } else {
            PathBuf::from(dir)
        };
        match list_materials(Some(&dir_path)) {
            Ok(records) => {
                self.materials = records;
                self.materials_error = None;
            }
            Err(e) => {
                self.materials = Vec::new();
                self.materials_error = Some(format!("{e}"));
            }
        }
    }

    /// Materials library window: one row per built-in material
    /// (name, category, density, stiffness, strength, weakness,
    /// colour swatch); clicking a row shows the full record below
    /// the list. Display only.
    fn show_materials_window(&mut self, ui: &mut egui::Ui) {
        // The window is sized so the whole chart, including its y-axis title and
        // the x-axis, is on screen at the default window size. It used to be
        // 560 px wide with auto-width content: the equipment list rows carried a
        // full sentence of "weakness" text, so the window grew past the screen,
        // the plot ran off the right edge and its bottom fell below the window.
        let t = self.design.tokens();
        egui::Window::new("Materials")
            .frame(
                egui::Frame::window(ui.style())
                    .fill(t.bg_elevated)
                    .stroke(egui::Stroke::new(1.0, t.border_strong))
                    .shadow(t.window_shadow()),
            )
            .default_width(760.0)
            .default_height(620.0)
            .max_width(980.0)
            .resizable(true)
            .show(ui, |ui| {
            ui.set_max_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.label("Materials directory:");
                ui.text_edit_singleline(&mut self.materials_dir_text);
                if ui.button("Reload").clicked() {
                    self.load_materials();
                }
                if ui.button("Close").clicked() {
                    self.materials_dialog = false;
                }
            });
            if let Some(err) = &self.materials_error {
                ui.colored_label(egui::Color32::RED, err);
            }
            if self.materials.is_empty() && self.materials_error.is_none() {
                ui.label("No materials loaded.");
            }
            let mut clicked: Option<String> = None;
            egui::ScrollArea::vertical()
                // 150 px: six materials at a glance, and the chart below still
                // lands inside a 620 px window instead of half off the bottom.
                .max_height(150.0)
                .show(ui, |ui| {
                    for rec in &self.materials {
                        // Wrapping, one row per material, and **no** weakness
                        // sentence: it is prose, and inline it made every row
                        // wider than the screen. It has a full-width line in the
                        // detail pane below, where it wraps instead of clipping.
                        ui.horizontal_wrapped(|ui| {
                            color_swatch(ui, material_swatch_color(rec));
                            let selected = self
                                .materials_selected
                                .as_deref()
                                .is_some_and(|name| name == rec.name);
                            if ui.selectable_label(selected, &rec.name).clicked() {
                                clicked = Some(rec.name.clone());
                            }
                            ui.label(&rec.category);
                            ui.label(format!("{:.0} kg/m³", rec.rho_kg_m3));
                            ui.label(material_stiffness_line(rec));
                            ui.label(material_strength_line(rec));
                        });
                        ui.separator();
                    }
                });
            if let Some(name) = clicked {
                self.materials_selected = Some(name);
            }
            if let Some(selected) = &self.materials_selected {
                if let Some(rec) = self.materials.iter().find(|r| &r.name == selected) {
                    ui.separator();
                    // The detail carries a paragraph, two plots and a readout -
                    // taller than a 620 px window. It used to be laid out with
                    // no scroll, so the chart's x-axis and the readout simply
                    // fell off the bottom of the window and could not be reached.
                    let detail_height = ui.available_height().max(160.0);
                    egui::ScrollArea::vertical()
                        .id_salt("materials_detail")
                        .max_height(detail_height)
                        .show(ui, |ui| {
                    ui.heading(&rec.name);
                    ui.label(format!("Category: {}", rec.category));
                    ui.label(format!("Source: {}", rec.source));
                    ui.label(format!("Density: {:.0} kg/m³", rec.rho_kg_m3));
                    ui.label(material_stiffness_line(rec));
                    ui.label(material_strength_line(rec));
                    // The chart goes directly under the two numbers it plots, and
                    // *above* the prose. Below it, the weakness paragraph pushed
                    // the plot's own axes past the bottom of the window, so a
                    // screenshot of the default state showed half a chart.
                    ui.separator();
                    // The engineering stress-strain curve, fitted with
                    // Ramberg-Osgood from this record's own E, yield and
                    // ultimate numbers. A material without an isotropic
                    // strength block (the composite) has no single uniaxial
                    // curve and says so instead of drawing a straight line.
                    match StressStrainCurve::from_material(rec, 160) {
                        Ok(curve) => {
                            let cfg = blackbird_ui::styled_plot::StyledPlotConfig {
                                height: 200.0,
                                ..Default::default()
                            };
                            blackbird_ui::styled_plot::stress_strain_plot(
                                ui,
                                "materials_stress_strain",
                                &curve,
                                &rec.name,
                                &cfg,
                            );
                            ui.label(format!(
                                "Ramberg-Osgood: n = {:.4}, K = {} | model peak {} \
                                 ({:.3}% from the catalogue ultimate)",
                                curve.n,
                                blackbird_ui::styled_plot::format_si(curve.k_pa, "Pa"),
                                blackbird_ui::styled_plot::format_si(
                                    curve.model_peak_stress_pa(),
                                    "Pa"
                                ),
                                curve.fit_residual.abs() * 100.0
                            ));
                        }
                        Err(err) => {
                            ui.colored_label(
                                egui::Color32::LIGHT_YELLOW,
                                format!("No uniaxial stress-strain curve: {err}"),
                            );
                        }
                    }
                    if let Some(weakness) = &rec.weakness {
                        ui.label(format!("Weakness: {weakness}"));
                    }
                    if let Some(appearance) = rec.appearance {
                        ui.horizontal(|ui| {
                            color_swatch(ui, material_swatch_color(rec));
                            ui.label(format!("Appearance: roughness {:.2}", appearance.roughness));
                        });
                    }
                    match rec.thermal {
                        Some(t) => {
                            ui.label(format!(
                                "Thermal: alpha {:.2e} /K, k {:.1} W/mK, cp {:.0} J/kgK",
                                t.alpha_per_k, t.k_w_mk, t.cp_j_kgk
                            ));
                        }
                        None => {
                            ui.label("Thermal: no thermal data");
                        }
                    }
                    match &rec.sn_curve {
                        Some(pts) => {
                            ui.label(format!("S-N curve: {} points", pts.len()));
                        }
                        None => {
                            ui.label("S-N curve: none");
                        }
                    }
                        });
                }
            }
        });
    }

    /// Named Selections window (F12): one row per named selection of
    /// the currently loaded scene (the matched scene for an open run,
    /// else the first-flight demo scene) — name, target kind + target
    /// name, resolved status, and any material assignment. Read-only:
    /// editing is via the CLI (`blackbird selection add/remove`).
    fn show_named_selections_window(&mut self, ui: &mut egui::Ui) {
        let scene = self
            .matched_scene
            .as_ref()
            .map(|matched| &matched.scene)
            .unwrap_or(&self.demo_scene);
        let rows = named_selection_rows(scene);
        let t = self.design.tokens();
        egui::Window::new("Named Selections")
            .frame(
                egui::Frame::window(ui.style())
                    .fill(t.bg_elevated)
                    .stroke(egui::Stroke::new(1.0, t.border_strong))
                    .shadow(t.window_shadow()),
            )
            // Five labels plus the material on one row: the default window is
            // narrower than that, so the row was clipped mid-word and the
            // resolved/unresolved flag could be cut off entirely.
            .default_width(520.0)
            .resizable(true)
            .show(ui, |ui| {
            ui.label("Read-only: edit selections with `blackbird selection add/remove`.");
            if rows.is_empty() {
                ui.label(SELECTIONS_EMPTY_TEXT);
                return;
            }
            egui::ScrollArea::vertical()
                .max_height(220.0)
                .show(ui, |ui| {
                    for row in &rows {
                        ui.horizontal(|ui| {
                            ui.label(&row.name);
                            ui.label(row.target_kind);
                            ui.label(&row.target_name);
                            if row.resolved {
                                ui.colored_label(egui::Color32::GREEN, "resolved");
                            } else {
                                ui.colored_label(egui::Color32::RED, "unresolved");
                            }
                            match &row.material {
                                Some(material) => {
                                    ui.label(format!("material: {material}"));
                                }
                                None => {
                                    ui.label("no material");
                                }
                            }
                        });
                        if let Some(reason) = &row.reason {
                            ui.colored_label(egui::Color32::RED, reason);
                        }
                        ui.separator();
                    }
                });
        });
    }

    /// Tests window (F3): three tabs — What to test (one checkbox per
    /// verify group), How to test (detected tier, run options, the
    /// equivalent CLI command), When to test (Run now only; scheduling
    /// is a later slice). The run happens on a worker thread via mpsc,
    /// same pattern as the demo suite, and the results list shows a
    /// PASS/FAIL/SKIPPED line per group. The selection is stored in
    /// the project on save; a plain app restart keeps it only via a
    /// project.
    fn show_tests_window(&mut self, ui: &mut egui::Ui) {
        let t = self.design.tokens();
        egui::Window::new("Tests")
            .frame(
                egui::Frame::window(ui.style())
                    .fill(t.bg_elevated)
                    .stroke(egui::Stroke::new(1.0, t.border_strong))
                    .shadow(t.window_shadow()),
            )
            .show(ui, |ui| {
            ui.horizontal(|ui| {
                for (tab, label) in [
                    (TestsTab::What, "What to test"),
                    (TestsTab::How, "How to test"),
                    (TestsTab::When, "When to test"),
                ] {
                    if ui.selectable_label(self.tests_tab == tab, label).clicked() {
                        self.tests_tab = tab;
                    }
                }
                if ui.button("Close").clicked() {
                    self.tests_dialog = false;
                }
            });
            ui.separator();
            match self.tests_tab {
                TestsTab::What => {
                    for (idx, group) in VerifyGroup::all().iter().enumerate() {
                        let mut note = String::new();
                        if *group == VerifyGroup::Live {
                            note = " (slow — minutes in release)".to_string();
                        } else if *group == VerifyGroup::GpuLbmBench {
                            note = " (skipped on machines without a GPU adapter)".to_string();
                        }
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut self.test_selected[idx], group.name());
                            ui.label(format!("{}{}", group.label(), note));
                        });
                    }
                    ui.label(
                        "The selection is stored in the project on save; a plain app \
                        restart keeps it only via a project.",
                    );
                }
                TestsTab::How => {
                    ui.label("Detected tier:");
                    ui.colored_label(egui::Color32::LIGHT_BLUE, &self.tier_banner_text);
                    ui.checkbox(&mut self.stop_on_first_failure, "Stop on first failure");
                    ui.label("Equivalent CLI command:");
                    let names = self.selected_group_names();
                    let cli_line = if names.len() == VerifyGroup::all().len() {
                        "blackbird verify".to_string()
                    } else {
                        format!("blackbird verify --group {}", names.join(","))
                    };
                    ui.label(cli_line);
                }
                TestsTab::When => {
                    let any_selected = self.test_selected.iter().any(|s| *s);
                    ui.horizontal(|ui| {
                        if ui
                            .add_enabled(
                                !self.tests_running
                                    && self.shell_job_queued(JobKind::VerifyGroups).is_none()
                                    && any_selected,
                                egui::Button::new("Run now"),
                            )
                            .clicked()
                        {
                            self.start_test_run();
                            ui.ctx().request_repaint();
                        }
                        if ui
                            .add_enabled(
                                self.tests_running
                                    || self.shell_job_queued(JobKind::VerifyGroups).is_some(),
                                egui::Button::new("Cancel"),
                            )
                            .clicked()
                        {
                            self.cancel_test_run();
                        }
                    });
                    ui.label(
                        "Scheduled and on-change runs come from the daemon queue in a later slice.",
                    );
                }
            }
            if self.tests_running || self.shell_job_queued(JobKind::VerifyGroups).is_some() || !self.tests_results.is_empty() {
                ui.separator();
                ui.label(&self.tests_status);
                for result in &self.tests_results {
                    let mark = match result.status {
                        TestStatus::Passed => "PASS",
                        TestStatus::Failed => "FAIL",
                        TestStatus::Skipped => "SKIPPED",
                    };
                    ui.label(format!(
                        "  [{}] {} — {} ({:.0} ms)",
                        mark,
                        result.group.name(),
                        result.summary,
                        result.duration_ms
                    ));
                }
            }
        });
    }

    /// Shows an opened run in the 3D view and the scene panel.
    ///
    /// When the case behind the run is found by receipt hash and
    /// carries an airfoil, the 3D view is rebuilt from that
    /// airfoil plus the run's saved Cp values. Panel runs show
    /// their saved values; other runs show that case geometry with
    /// Cp 0. When no case is found, or the case has no airfoil,
    /// the last geometry stays and the panel says so in plain
    /// words. No solve is run here.
    fn apply_run(&mut self, run: SavedRun) {
        // A saved run takes over the 3D view, so stop the live
        // solver first. The two modes never share the view.
        self.stop_live_mode();
        self.rigid_running = false;
        self.rigid_dialog = false;
        let matched = find_scene_by_hash(&run.receipt.scene_hash, self.scene_path.as_deref());
        let mut built_run_geometry = false;
        let geometry_note = match &matched {
            Some(m) => {
                let scene = m.scene.clone();
                match resolve_airfoil(&scene, &m.base_dir) {
                    Ok(foil) => {
                        self.snapshot_version += 1;
                        let cp_pairs: Vec<(f64, f64)> =
                            run.cp_surface.iter().map(|p| (p.x, p.cp)).collect();
                        let alpha = run.alpha_deg.unwrap_or(0.0);
                        let cl = run.receipt.headline_coefficients.cl;
                        let (wing, planform_note) = display_wing(&scene, self.colormap.clone());
                        let (terrain, terrain_note) = scene_terrain(&scene);
                        let (snap, range) = build_display_snapshot_with_assembly(
                            self.snapshot_version,
                            &foil,
                            &cp_pairs,
                            alpha,
                            cl,
                            wing,
                            SceneDisplay {
                                terrain: terrain.as_ref(),
                                assembly: scene.aircraft.as_ref(),
                                flight_height_m: scene.flight_height_agl_m(),
                                show_actuator_disks: false,
                            },
                        );
                        let assembly_note = snap.assembly_note().map(str::to_string);
                        let height_note = snap.terrain_note().map(str::to_string);
                        let snap = Arc::new(snap);
                        let n = run.cp_surface.len();
                        {
            let (lo, hi) = snap.framing_bounds();
            self.camera.frame_bounds(lo, hi);
        }
                        self.adopt_snapshot(snap);
                        self.scalar_range = range;
                        built_run_geometry = true;
                        let mut note = if n > 0 {
                            format!(
                                "3D view shows this run: saved Cp ({n} points) on {} from the matched case.",
                                foil.name
                            )
                        } else {
                            format!(
                                "3D view shows {} from the matched case. This run saved no surface data.",
                                foil.name
                            )
                        };
                        if let Some(planform) = planform_note {
                            note.push(' ');
                            note.push_str(&planform);
                        }
                        if let Some(ground) = terrain_note {
                            note.push(' ');
                            note.push_str(&ground);
                        }
                        if let Some(assembly) = assembly_note {
                            note.push(' ');
                            note.push_str(&assembly);
                        }
                        if let Some(height) = height_note {
                            note.push(' ');
                            note.push_str(&height);
                        }

                        note
                    }
                    Err(reason) => format!("Could not load case geometry: {reason}"),
                }
            }
            None => "3D geometry is not part of this run.".to_string(),
        };
        if !built_run_geometry {
            // Show the built-in first-flight mesh, never the
            // geometry of an earlier run. The panel says in plain
            // words that this geometry is not part of this run.
            self.snapshot_version += 1;
            let (mut snap, _, range) = first_flight_snapshot(self.colormap.clone());
            if let Some(s) = Arc::get_mut(&mut snap) {
                s.version = self.snapshot_version;
            }
            {
            let (lo, hi) = snap.framing_bounds();
            self.camera.frame_bounds(lo, hi);
        }
            self.adopt_snapshot(snap);
            self.scalar_range = range;
        }
        self.geometry_is_demo = !built_run_geometry;
        self.logs.push(geometry_note);
        if matched.is_some() && run.cp_surface.is_empty() {
            self.logs.push(
                "This run saved no surface pressure data (panel runs only).".to_string(),
            );
        }
        // The matched case is the geometry on screen, so it is also the
        // current scene the inspector edits and Solve Current Scene runs.
        if let Some(m) = &matched {
            self.demo_scene = m.scene.clone();
        }
        self.matched_scene = matched;
        self.last_solve = None;
        self.solve_status.clear();
        // Stored XFoil reference for the receipt panel, looked up once
        // here (not per frame): the file read happens at run-open only.
        self.run_xfoil_ref = xfoil_reference_for_run(&run, self.matched_scene.as_ref()).map(
            |(ref_cl, ref_cd, source)| {
                (
                    ref_cl,
                    ref_cd,
                    Box::leak(source.into_boxed_str()) as &'static str,
                )
            },
        );
        self.run = Some(run);
    }

    /// The receipt shown in the case tree: the saved run's receipt,
    /// or none before a run opens.
    fn shown_receipt(&self) -> Option<&RunReceipt> {
        self.run.as_ref().map(|r| &r.receipt)
    }

    /// Names of the currently selected verify groups, in
    /// `VerifyGroup::all()` order.
    fn selected_group_names(&self) -> Vec<&'static str> {
        VerifyGroup::all()
            .iter()
            .enumerate()
            .filter(|(idx, _)| self.test_selected[*idx])
            .map(|(_, g)| g.name())
            .collect()
    }

    /// Applies a project's stored test-group selection: empty means
    /// the fresh-app default (all except Live); otherwise only the
    /// named groups are selected. Unknown names are ignored.
    fn apply_test_groups(&mut self, test_groups: &[String]) {
        if test_groups.is_empty() {
            self.test_selected = DEFAULT_TEST_SELECTED;
            return;
        }
        for (idx, group) in VerifyGroup::all().iter().enumerate() {
            self.test_selected[idx] = test_groups.iter().any(|name| name == group.name());
        }
    }

    /// Project root for a verify test run, resolved before the worker
    /// thread spawns so the groups run from the open project's root
    /// and find its `cases/` — not from the process CWD, which is
    /// wherever the UI happened to be launched from. Chain, in order:
    /// the directory containing the loaded project file (when
    /// `project_path_text` names an existing file), the preferred
    /// default project directory when set, then `"."` as last resort.
    /// A bare filename in the CWD has an empty parent, which also
    /// falls through to `"."`.
    fn resolve_test_run_root(
        project_path_text: &str,
        default_project_dir: Option<&str>,
    ) -> PathBuf {
        let trimmed = project_path_text.trim();
        if !trimmed.is_empty() {
            let path = Path::new(trimmed);
            if path.is_file() {
                if let Some(parent) = path.parent() {
                    if !parent.as_os_str().is_empty() {
                        return parent.to_path_buf();
                    }
                }
                return PathBuf::from(".");
            }
        }
        match default_project_dir {
            Some(dir) if !dir.trim().is_empty() => PathBuf::from(dir.trim()),
            _ => PathBuf::from("."),
        }
    }

    /// Starts the selected verify groups through the shell registry
    /// (HeavyCpu): runs now, queues FIFO, or refuses by name.
    fn start_test_run(&mut self) {
        if self.tests_running || self.shell_job_queued(JobKind::VerifyGroups).is_some() {
            self.tests_status =
                "Verify refused: a verify run is already running or queued.".to_string();
            return;
        }
        let selected = self.test_selected;
        let stop_on_first_failure = self.stop_on_first_failure;
        let root = Self::resolve_test_run_root(
            &self.project_path_text,
            self.preferences.default_project_dir.as_deref(),
        );
        let id = JobId::next();
        match self.job_registry.admit(id, JobKind::VerifyGroups.class()) {
            Admission::Running => self.spawn_verify(id, selected, stop_on_first_failure, root),
            Admission::Queued { position } => {
                self.tests_status = format!(
                    "Verify queued at position {position} in the shell registry (job {id})."
                );
                self.pending_shell_jobs.push_back(PendingShellJob::Verify {
                    id,
                    selected,
                    stop_on_first_failure,
                    root,
                });
            }
            Admission::Refused { reason } => {
                self.job_registry.record(JobRecord::new(
                    id,
                    JobKind::VerifyGroups,
                    "refused",
                    Some(reason.clone()),
                ));
                self.tests_status = reason;
            }
        }
    }

    fn spawn_verify(
        &mut self,
        id: JobId,
        selected: [bool; 10],
        stop_on_first_failure: bool,
        root: PathBuf,
    ) {
        self.tests_job_id = Some(id);
        self.tests_cancel = blackbird_core::CancelToken::new();
        let cancel = self.tests_cancel.clone();
        let (tx, rx) = std::sync::mpsc::channel();
        self.tests_rx = Some(rx);
        self.tests_running = true;
        self.tests_results.clear();
        self.tests_status = "Starting selected verify groups...".to_string();
        let spawned = std::thread::Builder::new()
            .name("bb-shell-verify".to_string())
            .spawn(move || {
                let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    let mut all_passed = true;
                    let mut stopped = false;
                    for (idx, group) in VerifyGroup::all().iter().enumerate() {
                        if !selected[idx] {
                            continue;
                        }
                        if stopped || cancel.is_cancelled() {
                            let _ = tx.send(TestUiMsg::GroupFinished(TestGroupResult {
                                group: *group,
                                status: TestStatus::Skipped,
                                summary: if cancel.is_cancelled() {
                                    "cancelled".to_string()
                                } else {
                                    "stopped after first failure".to_string()
                                },
                                duration_ms: 0.0,
                            }));
                            continue;
                        }
                        let t0 = Instant::now();
                        let (status, summary) = run_test_group(*group, &root);
                        let result = TestGroupResult {
                            group: *group,
                            status,
                            summary,
                            duration_ms: t0.elapsed().as_secs_f64() * 1000.0,
                        };
                        if result.status == TestStatus::Failed {
                            all_passed = false;
                            if stop_on_first_failure {
                                stopped = true;
                            }
                        }
                        let _ = tx.send(TestUiMsg::GroupFinished(result));
                    }
                    all_passed
                }));
                // Panic: drop tx without Done; poll names the disconnect.
                if let Ok(all_passed) = outcome {
                    let _ = tx.send(TestUiMsg::Done(all_passed));
                }
            });
        if let Err(e) = spawned {
            self.tests_rx = None;
            self.tests_running = false;
            self.tests_status = format!("Verify failed: could not spawn worker: {e}");
            let job_id = self.tests_job_id.take();
            let msg = self.tests_status.clone();
            self.finish_shell_job(job_id, JobKind::VerifyGroups, "failed", Some(msg));
        }
    }

    fn cancel_test_run(&mut self) {
        if let Some(index) = self
            .pending_shell_jobs
            .iter()
            .position(|pending| pending.kind() == JobKind::VerifyGroups)
        {
            if let Some(pending) = self.pending_shell_jobs.remove(index) {
                self.job_registry.cancel_queued(pending.id());
                self.job_registry.record(JobRecord::new(
                    pending.id(),
                    JobKind::VerifyGroups,
                    "cancelled",
                    Some("cancelled while queued".into()),
                ));
                self.tests_status = "Verify cancelled while queued; it never ran.".to_string();
            }
            return;
        }
        if self.tests_running && !self.tests_cancel.is_cancelled() {
            self.tests_cancel.cancel();
            self.tests_status =
                "Cancelling verify… remaining groups will be skipped.".to_string();
        }
    }

    fn poll_tests(&mut self) {
        self.promote_pending_shell_jobs();
        let Some(rx) = &self.tests_rx else { return };
        let mut finished: Option<bool> = None;
        let mut disconnected = false;
        loop {
            match rx.try_recv() {
                Ok(TestUiMsg::GroupFinished(result)) => {
                    self.tests_results.push(result);
                    let done = self.tests_results.len();
                    let total = self.test_selected.iter().filter(|s| **s).count();
                    let next_name: Option<&'static str> = VerifyGroup::all()
                        .iter()
                        .enumerate()
                        .find(|(idx, g)| {
                            self.test_selected[*idx]
                                && !self.tests_results.iter().any(|r| r.group == **g)
                        })
                        .map(|(_, g)| g.name());
                    self.tests_status = match next_name {
                        Some(name) => format!("Running {name}... ({done}/{total})"),
                        None => format!("Finishing... ({done}/{total})"),
                    };
                }
                Ok(TestUiMsg::Done(all_passed)) => {
                    finished = Some(all_passed);
                    break;
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => break,
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    disconnected = true;
                    break;
                }
            }
        }
        if disconnected && finished.is_none() {
            self.tests_rx = None;
            self.tests_running = false;
            self.tests_status =
                "Verify failed: worker stopped without an answer.".to_string();
            let job_id = self.tests_job_id.take();
            let msg = self.tests_status.clone();
            self.finish_shell_job(job_id, JobKind::VerifyGroups, "failed", Some(msg));
        } else if let Some(all_passed) = finished {
            self.tests_rx = None;
            self.tests_running = false;
            let cancelled = self.tests_cancel.is_cancelled();
            self.tests_status = if cancelled {
                "Verify cancelled; remaining groups skipped.".to_string()
            } else if all_passed {
                "All selected groups passed".to_string()
            } else {
                "One or more selected groups failed".to_string()
            };
            let job_id = self.tests_job_id.take();
            self.finish_shell_job(
                job_id,
                JobKind::VerifyGroups,
                if cancelled {
                    "cancelled"
                } else if all_passed {
                    "completed"
                } else {
                    "failed"
                },
                None,
            );
        }
    }

    /// Starts the demo suite through the shell registry (HeavyCpu).
    fn start_demo_suite(&mut self) {
        if self.demo_running || self.shell_job_queued(JobKind::DemoSuite).is_some() {
            self.demo_status =
                "Demo refused: a demo suite is already running or queued.".to_string();
            return;
        }
        let id = JobId::next();
        match self.job_registry.admit(id, JobKind::DemoSuite.class()) {
            Admission::Running => self.spawn_demo(id),
            Admission::Queued { position } => {
                self.demo_status = format!(
                    "Demo queued at position {position} in the shell registry (job {id})."
                );
                self.pending_shell_jobs
                    .push_back(PendingShellJob::Demo { id });
            }
            Admission::Refused { reason } => {
                self.job_registry.record(JobRecord::new(
                    id,
                    JobKind::DemoSuite,
                    "refused",
                    Some(reason.clone()),
                ));
                self.demo_status = reason;
            }
        }
    }

    fn spawn_demo(&mut self, id: JobId) {
        self.demo_job_id = Some(id);
        self.demo_cancel = blackbird_core::CancelToken::new();
        let (tx, rx) = std::sync::mpsc::channel();
        self.demo_rx = Some(rx);
        self.demo_running = true;
        self.demo_completed_solvers = 0;
        self.demo_status = "Starting 6-solver CPU demo...".to_string();
        self.demo_result = None;
        let spawned = std::thread::Builder::new()
            .name("bb-shell-demo".to_string())
            .spawn(move || {
                let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    run_demo_suite(std::path::Path::new("."), |ev| {
                        let _ = tx.send(DemoUiMsg::Event(ev));
                    })
                    .map_err(|e| e.to_string())
                }));
                if let Ok(res) = outcome {
                    let _ = tx.send(DemoUiMsg::Done(res));
                }
            });
        if let Err(e) = spawned {
            self.demo_rx = None;
            self.demo_running = false;
            self.demo_status = format!("Demo failed: could not spawn worker: {e}");
            let job_id = self.demo_job_id.take();
            let msg = self.demo_status.clone();
            self.finish_shell_job(job_id, JobKind::DemoSuite, "failed", Some(msg));
        }
    }

    fn cancel_demo_suite(&mut self) {
        if let Some(index) = self
            .pending_shell_jobs
            .iter()
            .position(|pending| pending.kind() == JobKind::DemoSuite)
        {
            if let Some(pending) = self.pending_shell_jobs.remove(index) {
                self.job_registry.cancel_queued(pending.id());
                self.job_registry.record(JobRecord::new(
                    pending.id(),
                    JobKind::DemoSuite,
                    "cancelled",
                    Some("cancelled while queued".into()),
                ));
                self.demo_status = "Demo cancelled while queued; it never ran.".to_string();
            }
            return;
        }
        if self.demo_running && !self.demo_cancel.is_cancelled() {
            // run_demo_suite takes no token: honest finish-then-discard.
            self.demo_cancel.cancel();
            self.demo_status =
                "Cancelling demo… the suite finishes, then its result is discarded."
                    .to_string();
        }
    }

    fn poll_demo(&mut self) {
        self.promote_pending_shell_jobs();
        let Some(rx) = &self.demo_rx else { return };
        let mut finished: Option<Result<DemoSuiteResult, String>> = None;
        let mut disconnected = false;
        loop {
            match rx.try_recv() {
                Ok(DemoUiMsg::Event(ev)) => match ev {
                    ProgressEvent::TierChosen { solver, tier } => {
                        self.demo_status = format!("Running {solver} ({tier})");
                    }
                    ProgressEvent::RunningCoefficients { solver, cl, cd, .. } => {
                        self.demo_status = format!("{solver}: Cl={cl:.4}, Cd={cd:.5}");
                    }
                    ProgressEvent::Done { solver, .. } => {
                        self.demo_completed_solvers =
                            (self.demo_completed_solvers + 1).min(6);
                        self.demo_status = format!(
                            "Finished {solver} ({}/6)",
                            self.demo_completed_solvers
                        );
                    }
                    ProgressEvent::IterationResidual { .. } => {}
                },
                Ok(DemoUiMsg::Done(res)) => {
                    finished = Some(res);
                    break;
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => break,
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    disconnected = true;
                    break;
                }
            }
        }
        if disconnected && finished.is_none() {
            self.demo_rx = None;
            self.demo_running = false;
            self.demo_status = "Demo failed: worker stopped without an answer.".to_string();
            self.logs.push(self.demo_status.clone());
            let job_id = self.demo_job_id.take();
            let msg = self.demo_status.clone();
            self.finish_shell_job(job_id, JobKind::DemoSuite, "failed", Some(msg));
        } else if let Some(res) = finished {
            self.demo_rx = None;
            self.demo_running = false;
            let cancelled = self.demo_cancel.is_cancelled();
            let job_id = self.demo_job_id.take();
            if cancelled {
                self.demo_status =
                    "Demo cancelled; result discarded.".to_string();
                self.finish_shell_job(job_id, JobKind::DemoSuite, "cancelled", None);
                return;
            }
            match res {
                Ok(suite) => {
                    self.demo_completed_solvers = suite.solvers.len();
                    self.demo_status = format!(
                        "Demo complete in {:.1} ms (all_passed={})",
                        suite.total_wall_ms, suite.all_passed
                    );
                    self.demo_result = Some(suite);
                    self.finish_shell_job(job_id, JobKind::DemoSuite, "completed", None);
                }
                Err(e) => {
                    self.demo_status = format!("Demo failed: {e}");
                    self.logs.push(format!("Demo suite failed: {e}"));
                    self.finish_shell_job(
                        job_id,
                        JobKind::DemoSuite,
                        "failed",
                        Some(e),
                    );
                }
            }
        }
    }

    /// Dispatch one registry action. The single execution path:
    /// menu items, toolbar buttons, the command palette and shortcuts all
    /// land here, so no surface can do something another cannot explain.
    fn dispatch_action(&mut self, id: ActionId) {
        use ActionId as A;
        // The Agent tab's action log: every dispatched action, from
        // whichever surface (menu, toolbar, palette, shortcut, panel
        // button), recorded under its registry label.
        let label = self
            .actions
            .iter()
            .find(|d| d.id == id)
            .map(|d| d.label.to_string())
            .unwrap_or_else(|| format!("{id:?}"));
        self.action_log.record(label, "");
        match id {
            A::StartHere => self.start_dialog = true,
            A::NewAirfoilScene => self.new_airfoil_scene(),
            A::OpenProject => self.project_dialog = Some(ProjectDialogMode::Open),
            A::SaveProject => self.project_dialog = Some(ProjectDialogMode::Save),
            A::Preferences => {
                self.settings_draft = self.preferences.clone();
                self.settings_dialog = true;
            }
            A::MaterialsLibrary => {
                self.load_materials();
                self.materials_dialog = true;
            }
            A::NamedSelections => self.selections_dialog = true,
            A::TestSelection => self.tests_dialog = true,
            A::WorkbenchStudio => self.workbench_dialog = true,
            A::CadBracketWorkbench => self.cad_panel_dialog = true,
            A::RigidBodies => {
                if self.rigid_live.is_none() {
                    self.start_rigid_live(0);
                } else {
                    self.rigid_dialog = true;
                }
            }
            A::ExtensionsManager => {
                self.extensions.ensure_booted();
                self.extensions_dialog = true;
            }
            A::Versioning => {
                self.versioning.refresh();
                self.versioning_dialog = true;
            }
            A::RemoteJobs => self.remote_dialog = true,
            A::Launcher => self.launcher_dialog = true,
            A::FrameModel => self.frame_model(),
            A::ResetLayout => self.reset_layout(),
            A::CommandPalette => self.palette.open(),
            A::SwitchWorkspace(w) => {
                self.workspace = w;
                self.show_left_panel = w.show_outliner();
                self.show_right_panel = w.show_inspector();
                self.show_bottom_panel = w.show_console();
                self.bottom_tab = match w {
                    Workspace::Solve => BottomTab::Residuals,
                    Workspace::Results => BottomTab::CpPlot,
                    Workspace::Agent => BottomTab::Agent,
                    _ => BottomTab::Console,
                };
            }
            A::RunDemoSuite => self.start_demo_suite(),
            A::SolveCurrentScene => self.start_solve_current_scene(),
            A::CancelSolve => self.cancel_solve(),
            A::ToggleTheme => {
                self.design.kind = self.design.kind.toggle();
                self.preferences.theme = self.design.kind.as_pref().to_string();
                self.design_dirty = true;
                self.set_status_notice(format!("Theme: {}", self.design.kind.label()));
                self.persist_preferences("Theme");
            }
            A::SetTheme(kind) => {
                self.design.kind = kind;
                self.preferences.theme = kind.as_pref().to_string();
                self.design_dirty = true;
                self.set_status_notice(format!("Theme: {}", kind.label()));
                self.persist_preferences("Theme");
            }
            A::ZoomIn => {
                let s = step_ui_scale(self.design.scale, 1);
                self.design.scale = s;
                self.preferences.ui_scale = s;
                self.design_dirty = true;
                self.set_status_notice(format!("UI scale: {}", format_ui_scale(s)));
                self.persist_preferences("UI scale");
            }
            A::ZoomOut => {
                let s = step_ui_scale(self.design.scale, -1);
                self.design.scale = s;
                self.preferences.ui_scale = s;
                self.design_dirty = true;
                self.set_status_notice(format!("UI scale: {}", format_ui_scale(s)));
                self.persist_preferences("UI scale");
            }
            A::ZoomReset => {
                self.design.scale = 1.0;
                self.preferences.ui_scale = 1.0;
                self.design_dirty = true;
                self.set_status_notice("UI scale: 100%".to_string());
                self.persist_preferences("UI scale");
            }
            A::SetScale(pct) => {
                let s = (pct as f32 / 100.0).clamp(
                    blackbird_ui::design::UI_SCALE_MIN,
                    blackbird_ui::design::UI_SCALE_MAX,
                );
                self.design.scale = s;
                self.preferences.ui_scale = s;
                self.design_dirty = true;
                self.set_status_notice(format!("UI scale: {}", format_ui_scale(s)));
                self.persist_preferences("UI scale");
            }
            A::ToggleDensity => {
                self.design.density = self.design.density.toggle();
                self.preferences.density = self.design.density.as_pref().to_string();
                self.design_dirty = true;
                self.set_status_notice(format!("Density: {}", self.design.density.label()));
                self.persist_preferences("Density");
            }
            A::ToggleOutliner => {
                self.show_left_panel = !self.show_left_panel;
                self.preferences.show_left_panel = self.show_left_panel;
                self.persist_preferences("Panel layout");
            }
            A::ToggleInspector => {
                self.show_right_panel = !self.show_right_panel;
                self.preferences.show_right_panel = self.show_right_panel;
                self.persist_preferences("Panel layout");
            }
            A::ToggleConsole => {
                self.show_bottom_panel = !self.show_bottom_panel;
                self.preferences.show_bottom_panel = self.show_bottom_panel;
                self.persist_preferences("Panel layout");
            }
            A::SelectBottomTab(tab) => {
                self.show_bottom_panel = true;
                self.bottom_tab = tab;
            }
            A::SetBackdrop(b) => {
                self.backdrop = b;
                self.preferences.viewport_backdrop = b.as_pref().to_string();
                self.set_status_notice(format!("Backdrop: {}", b.label()));
                self.persist_preferences("Backdrop");
            }
            A::ToggleGrid => self.show_grid = !self.show_grid,
            A::ToggleWireframe => self.show_wireframe = !self.show_wireframe,
            A::ToggleFlatShading => self.flat_shading = !self.flat_shading,
            A::ToggleContour => self.show_contour = !self.show_contour,
            A::ToggleClip => self.clip_enabled = !self.clip_enabled,
            A::ToggleStreamlines => {
                if self.snapshot.flow_note().is_none() {
                    self.show_streamlines = !self.show_streamlines;
                } else if let Some(note) = self.snapshot.flow_note() {
                    let note = note.to_string();
                    self.set_status_notice(format!("Streamlines unavailable: {note}"));
                    self.logs.push(format!("Streamlines unavailable: {note}"));
                }
            }
            A::CopyDiagnostics => {
                let summary = self.diagnostics_summary();
                self.logs.push(summary.clone());
                self.pending_clipboard = Some(summary);
                self.set_status_notice("Diagnostics copied to clipboard".to_string());
            }
            A::OpenAbout => self.about_dialog = true,
        }
    }

    fn set_status_notice(&mut self, msg: String) {
        self.status_notice = Some((msg, Instant::now() + Duration::from_secs(3)));
    }

    /// Persist preferences after a change made outside the Preferences
    /// dialog (theme/zoom/density/panels/backdrop/layout). A failed save
    /// is reported in the log and the status notice — the change then
    /// applies to this session only, and says so instead of silently
    /// reverting on restart. Returns whether the file was written.
    fn persist_preferences(&mut self, what: &str) -> bool {
        match self.preferences.save_to(&self.preferences_path) {
            Ok(()) => true,
            Err(e) => {
                self.logs.push(format!(
                    "Could not save preferences ({what}): {e}; change applies to this session only."
                ));
                self.set_status_notice(format!(
                    "{what} not saved — applies to this session only"
                ));
                false
            }
        }
    }

    fn diagnostics_summary(&self) -> String {
        format!(
            "Blackbird UI | theme={} scale={} density={} backdrop={} workspace={} | {} | frame={:.1}ms render_scale={:.2}x | modded={} ext={}",
            self.design.kind.label(),
            format_ui_scale(self.design.scale),
            self.design.density.label(),
            self.backdrop.label(),
            self.workspace.label(),
            self.tier_banner_text,
            self.last_frame_ms,
            self.render_scale,
            self.extensions.modded(),
            self.extensions.loaded_count(),
        )
    }

    /// Start a fresh built-in airfoil scene. Unsaved scene edits are
    /// never discarded silently: save first, then New.
    fn new_airfoil_scene(&mut self) {
        if self.edit_history.is_dirty(&self.demo_scene) {
            let msg = "New model refused: current scene has unsaved edits — Save Project (Ctrl+S) first, then New.".to_string();
            self.logs.push(msg.clone());
            self.set_status_notice(msg);
            return;
        }
        let (snap, scene, range) = first_flight_snapshot(self.colormap.clone());
        self.stop_live_mode();
        self.run = None;
        self.matched_scene = None;
        self.run_xfoil_ref = None;
        self.geometry_is_demo = true;
        self.snapshot_version += 1;
        self.demo_scene = scene.clone();
        self.edit_history.reset(&scene);
        self.adopt_snapshot(snap);
        self.scalar_range = range;
        self.selected_body = None;
        self.last_solve = None;
        self.solve_state = blackbird_ui::solve_panel::ShellSolveState::Idle;
        self.workspace = Workspace::Model;
        self.show_left_panel = true;
        self.show_right_panel = true;
        self.show_bottom_panel = false;
        self.start_dialog = false;
        self.frame_model();
        let msg = "New model: built-in NACA 0012 airfoil scene (display only, no solve yet). Edit in Model, then Solve Current Scene (Ctrl+Enter).".to_string();
        self.logs.push(msg.clone());
        self.set_status_notice(msg);
    }

    /// Start Here guide: the first-model paths, all dispatching the
    /// same registry actions as menu/palette/shortcuts.
    fn show_start_window(&mut self, ui: &mut egui::Ui) {
        let t = self.design.tokens();
        let mut open = self.start_dialog;
        let mut chosen: Option<ActionId> = None;
        let mut close = false;
        egui::Window::new("Start Here — make your first model")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
            .frame(
                egui::Frame::window(ui.style())
                    .fill(t.bg_elevated)
                    .stroke(egui::Stroke::new(1.0, t.border_strong))
                    .shadow(t.window_shadow()),
            )
            .show(ui, |ui| {
                ui.set_min_width(430.0);
                ui.label("Pick a starting point. Nothing here runs a solve or writes a file until you choose Solve or Save.");
                ui.add_space(6.0);
                ui_kit::card(ui, &t, self.design.density, |ui| {
                    ui.strong("1 · Airfoil scene (aero)");
                    ui.label("Built-in NACA 0012 scene. Edit it in Model/Setup, then Solve Current Scene (Ctrl+Enter) and read Results.");
                    if ui.button("New Model — Airfoil Scene  (Ctrl+N)").clicked() {
                        chosen = Some(ActionId::NewAirfoilScene);
                    }
                    ui.add_space(6.0);
                    ui.strong("2 · L-bracket part (structures)");
                    ui.label("CAD/CAE Bracket Workbench: set dimensions, material, support/load faces, mesh, then Run Structural Analysis there.");
                    if ui.button("Open CAD/CAE Bracket Workbench…").clicked() {
                        chosen = Some(ActionId::CadBracketWorkbench);
                    }
                    ui.add_space(6.0);
                    ui.strong("3 · Your existing work");
                    ui.label("Open a saved project, or save the current scene as one.");
                    ui.horizontal(|ui| {
                        if ui.button("Open Project…  (Ctrl+O)").clicked() {
                            chosen = Some(ActionId::OpenProject);
                        }
                        if ui.button("Save Project…  (Ctrl+S)").clicked() {
                            chosen = Some(ActionId::SaveProject);
                        }
                    });
                });
                ui.add_space(6.0);
                ui.small("Shortcuts: Ctrl+N new · Ctrl+O open · Ctrl+S save · Ctrl+Enter solve · Ctrl+K command palette. Reopen this guide any time: File or Help → Start Here.");
                if ui.button("Close — explore the current scene").clicked() {
                    close = true;
                }
            });
        self.start_dialog = open && !close;
        if let Some(id) = chosen {
            if id != ActionId::NewAirfoilScene {
                self.start_dialog = false;
            }
            self.dispatch_action(id);
        }
    }

    /// Frame the model in the viewport (the `F` action). One path for the
    /// button, the shortcut and the palette.
    fn frame_model(&mut self) {
        let (lo, hi) = self.snapshot.framing_bounds();
        self.camera.frame_bounds(lo, hi);
    }

    /// Reset layout: back to the Model workspace with default panel visibility,
    /// scale 100%, compact density, and palette closed.
    fn reset_layout(&mut self) {
        self.workspace = Workspace::Model;
        self.show_left_panel = true;
        self.show_right_panel = true;
        self.show_bottom_panel = false;
        self.palette.close();
        self.design.scale = 1.0;
        self.preferences.ui_scale = 1.0;
        self.design.density = blackbird_ui::design::Density::Compact;
        self.preferences.density = self.design.density.as_pref().to_string();
        self.design_dirty = true;
        self.color_grade = ColorGrade::default();
        self.preferences.left_panel_width = 264.0;
        self.preferences.right_panel_width = 296.0;
        self.preferences.bottom_panel_height = 220.0;
        self.preferences.show_left_panel = self.show_left_panel;
        self.preferences.show_right_panel = self.show_right_panel;
        self.preferences.show_bottom_panel = self.show_bottom_panel;
        self.persist_preferences("Layout");
        self.logs.push("Layout reset: Model workspace, default panels & color grade.".to_string());
        self.set_status_notice("Layout reset".to_string());
    }

    /// Opaque modal Command Palette (`Ctrl+K` / `F3`): full-width rows,
    /// category labels, right-aligned shortcut keycaps, scrim behind modal.
    fn show_command_palette(&mut self, ui: &mut egui::Ui) {
        let t = self.design.tokens();
        let query = self.palette.query.clone();
        let hits: Vec<blackbird_ui::workspace::ActionDef> =
            blackbird_ui::workspace::palette_search(&self.actions, &query)
                .into_iter()
                .copied()
                .collect();
        let mut chosen: Option<ActionId> = None;
        let mut close = false;

        // Subtle dimming scrim behind the modal so background text recedes.
        let screen = ui.ctx().content_rect();
        egui::Area::new(egui::Id::unique("palette_scrim"))
            .order(egui::Order::Middle)
            .fade_in(false)
            .fixed_pos(screen.min)
            .show(ui.ctx(), |ui| {
                let (_, resp) = ui.allocate_exact_size(screen.size(), egui::Sense::click());
                ui.painter().rect_filled(screen, 0.0, t.modal_scrim);
                if resp.clicked() {
                    close = true;
                }
            });

        egui::Area::new(egui::Id::unique("command_palette_modal"))
            .order(egui::Order::Foreground)
            .fade_in(false)
            .anchor(egui::Align2::CENTER_TOP, egui::vec2(0.0, 92.0))
            .show(ui.ctx(), |ui| {
                let modal_w = 540.0_f32.min(screen.width() - 32.0).max(300.0);
                egui::Frame::new()
                    .fill(t.bg_elevated)
                    .stroke(egui::Stroke::new(1.0, t.border_strong))
                    .corner_radius(egui::CornerRadius::same(blackbird_ui::design::Tokens::RADIUS_ELEVATED))
                    .shadow(t.popup_shadow())
                    .inner_margin(egui::Margin::same(12))
                    .show(ui, |ui| {
                        ui.set_width(modal_w);
                        ui.horizontal(|ui| {
                            ui.label(
                                egui::RichText::new(icons::PALETTE)
                                    .color(t.accent)
                                    .size(14.0),
                            );
                            let resp = ui.add(
                                egui::TextEdit::singleline(&mut self.palette.query)
                                    .hint_text("Search commands, workspaces, theme, scale…")
                                    .frame(egui::Frame::NONE)
                                    .desired_width(modal_w - 64.0),
                            );
                            resp.request_focus();
                            ui_kit::keycap(ui, "Esc", &t);
                        });
                        let (down, up, enter, esc) = ui.input(|i| {
                            (
                                i.key_pressed(egui::Key::ArrowDown),
                                i.key_pressed(egui::Key::ArrowUp),
                                i.key_pressed(egui::Key::Enter),
                                i.key_pressed(egui::Key::Escape),
                            )
                        });
                        if down {
                            self.palette.move_selection(1, hits.len());
                        }
                        if up {
                            self.palette.move_selection(-1, hits.len());
                        }
                        if esc {
                            close = true;
                        }
                        if enter {
                            if let Some(def) = self
                                .palette
                                .highlighted(&hits.iter().collect::<Vec<_>>())
                            {
                                chosen = Some(def.id);
                                close = true;
                            }
                        }
                        ui.add_space(6.0);
                        ui.painter().hline(
                            ui.max_rect().x_range(),
                            ui.cursor().top(),
                            egui::Stroke::new(1.0, t.border),
                        );
                        ui.add_space(6.0);
                        if hits.is_empty() {
                            ui.label(
                                egui::RichText::new("No matching commands.")
                                    .color(t.text_muted),
                            );
                        }
                        egui::ScrollArea::vertical()
                            .max_height(320.0)
                            .show(ui, |ui| {
                                for (i, def) in hits.iter().enumerate() {
                                    let selected = i == self.palette.selected;
                                    let display = format!(
                                        "{}  {}",
                                        def.category.label(),
                                        def.label
                                    );
                                    if ui_kit::menu_item_row(
                                        ui,
                                        &display,
                                        def.shortcut,
                                        None,
                                        selected,
                                        &t,
                                    )
                                    .clicked()
                                    {
                                        chosen = Some(def.id);
                                        close = true;
                                    }
                                }
                            });
                        ui.add_space(6.0);
                        ui.horizontal(|ui| {
                            ui.label(
                                egui::RichText::new(format!("{} commands", hits.len()))
                                    .small()
                                    .color(t.text_muted),
                            );
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    ui.label(
                                        egui::RichText::new("Enter runs · ↑↓ navigate · Ctrl+K / F3 opens")
                                            .small()
                                            .color(t.text_muted),
                                    );
                                },
                            );
                        });
                    });
            });
        if close {
            self.palette.close();
        }
        if let Some(id) = chosen {
            self.dispatch_action(id);
        }
    }

    fn show_about_window(&mut self, ui: &mut egui::Ui) {
        let t = self.design.tokens();
        let mut open = self.about_dialog;
        egui::Window::new("About Project Blackbird")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
            .frame(
                egui::Frame::window(ui.style())
                    .fill(t.bg_elevated)
                    .stroke(egui::Stroke::new(1.0, t.border_strong))
                    .shadow(t.window_shadow()),
            )
            .show(ui, |ui| {
                ui.set_min_width(360.0);
                ui.heading("Project Blackbird");
                ui.label(
                    egui::RichText::new("Aerodynamics, CFD & structural simulation platform")
                        .color(t.text_secondary),
                );
                ui.add_space(6.0);
                ui_kit::card(ui, &t, self.design.density, |ui| {
                    ui.monospace("Organization : Vayu Dynamics");
                    ui.monospace("Version      : 0.1.0");
                    ui.monospace("License      : Apache-2.0 (LICENSE)");
                    ui.monospace(format!(
                        "Theme / Scale: {} / {} ({})",
                        self.design.kind.label(),
                        format_ui_scale(self.design.scale),
                        self.design.density.label()
                    ));
                    ui.monospace(&self.tier_banner_text);
                });
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    ui_kit::status_badge(
                        ui,
                        if self.extensions.modded() {
                            blackbird_ext_abi::MODDED_MARKER
                        } else {
                            "CORE"
                        },
                        if self.extensions.modded() {
                            BadgeTone::Modded
                        } else {
                            BadgeTone::Success
                        },
                        &t,
                    );
                    ui.label(
                        egui::RichText::new("Headless-first · GUI holds no solver logic")
                            .small()
                            .color(t.text_muted),
                    );
                });
            });
        self.about_dialog = open;
    }

    /// The harness (`--mode-probe`). It runs inside the real `ui`
    /// handler, after the real widgets have done their work in
    /// this frame. It records the state the frame handler set,
    /// then queues pointer and text events for the next frame via
    /// `ProbePlugin`, at the rects of the real widgets. It sets no
    /// app state itself: the widgets read the injected events and
    /// the frame handler does the rest.
    ///
    /// Step 0 waits for frames and takes a picture. Step 1 queues
    /// a click on Start Live. Step 2 queues a click on the path
    /// field, types the run path, and clicks Open Run. Step 3
    /// queues a click on Start Live again. Step 4 records the
    /// refusal, writes the probe lines, and closes.
    fn probe_ui(&mut self, ctx: egui::Context) {
        let Some(probe) = self.mode_probe.clone() else { return };
        let frame = self.frames_rendered;
        let probe_run = match std::env::var("BB_PROBE_RUN") {
            Ok(v) if !v.trim().is_empty() => Some(v),
            _ => None,
        };
        let st = || -> Option<Arc<std::sync::Mutex<ProbePluginState>>> {
            ctx.plugin_opt::<ProbePlugin>()
                .map(|h| h.lock().state.clone())
        };
        let queue = |events: Vec<egui::Event>, due_in: u64| {
            let Some(state) = st() else { return };
            let mut s = state.lock().unwrap();
            let due = s.counter + due_in;
            s.pending.push((due, events));
        };
        let click = |rect: egui::Rect| -> Vec<egui::Event> {
            let p = rect.center();
            vec![
                egui::Event::PointerMoved(p),
                egui::Event::PointerButton {
                    pos: p,
                    button: egui::PointerButton::Primary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
                egui::Event::PointerButton {
                    pos: p,
                    button: egui::PointerButton::Primary,
                    pressed: false,
                    modifiers: egui::Modifiers::NONE,
                },
            ]
        };
        let labels = |app: &BlackbirdApp| -> (bool, &str, u64) {
            (
                app.run.is_some(),
                if app.live_handle.is_some() { "live" } else { "none" },
                app.snapshot.version,
            )
        };
        ctx.request_repaint();
        match self.mode_probe_step {
            0 if frame >= 20 => {
                let (has_run, handle, ver) = labels(self);
                let out = probe_log(&probe, "live", frame, has_run, handle, ver, self);
                self.probe_shot(ctx.clone(), &out);
                if let Some(r) = self.probe_rects.start_live {
                    queue(click(r), 3);
                }
                self.mode_probe_step = 1;
            }
            1 if frame >= 60 && self.live_handle.is_some() => {
                let (has_run, handle, ver) = labels(self);
                let out = probe_log(&probe, "after-live", frame, has_run, handle, ver, self);
                self.probe_shot(ctx.clone(), &out);
                let Some(run_path_text) = probe_run.clone() else {
                    self.finish_probe(ctx.clone(), probe.clone());
                    return;
                };
                if let Some(field) = self.probe_rects.path_field {
                    queue(click(field), 3);
                    queue(vec![egui::Event::Text(run_path_text)], 6);
                    if let Some(open) = self.probe_rects.open_run {
                        queue(click(open), 9);
                    }
                }
                self.mode_probe_step = 2;
            }
            2 if frame >= 90 && self.run.is_some() => {
                let (has_run, handle, ver) = labels(self);
                let out = probe_log(&probe, "after-open", frame, has_run, handle, ver, self);
                self.probe_shot(ctx.clone(), &out);
                if let Some(r) = self.probe_rects.start_live {
                    queue(click(r), 3);
                }
                self.mode_probe_step = 3;
            }
            3 if frame >= 120 => {
                let (has_run, handle, ver) = labels(self);
                let out = probe_log(&probe, "after-refuse", frame, has_run, handle, ver, self);
                self.probe_shot(ctx.clone(), &out);
                self.finish_probe(ctx.clone(), probe.clone());
            }
            _ => {
                if frame > 600 {
                    let (has_run, handle, ver) = labels(self);
                    let out = probe_log(&probe, "timeout", frame, has_run, handle, ver, self);
                    self.probe_shot(ctx.clone(), &out);
                    self.finish_probe(ctx.clone(), probe.clone());
                }
            }
        }
    }

    fn probe_shot(&self, ctx: egui::Context, out: &std::path::Path) {
        let out = out.to_path_buf();
        let cb = egui::ScreenshotCallback::new(move |image: Arc<egui::ColorImage>| {
            if let Some(parent) = out.parent() {
                if let Err(e) = std::fs::create_dir_all(parent) {
                    eprintln!("blackbird-ui: probe screenshot {}: {e}", out.display());
                }
            }
            if let Err(e) = write_rgba_png(
                &out,
                image.resolution()[0],
                image.resolution()[1],
                bytemuck::cast_slice(image.pixels()),
            ) {
                eprintln!("blackbird-ui: probe screenshot {} failed: {e}", out.display());
            }
        });
        ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(cb));
    }

    fn finish_probe(&mut self, ctx: egui::Context, probe: PathBuf) {
        let refused = self
            .logs
            .iter()
            .any(|l| l.contains("Live mode not started. A saved run is open in the 3D view."));
        let line = format!(
            "probe done run={} handle={} ver={} refused={}",
            self.run.is_some(),
            self.live_handle.is_some(),
            self.snapshot.version,
            refused
        );
        let _ = std::fs::write(probe.with_extension("done"), line);
        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
    }

    /// Recomputes the viewport composite from the base snapshot when the
    /// overlay set changed. Returns true when the picture changed.
    ///
    /// With no overlays the snapshot becomes the base snapshot again (the
    /// same `Arc`), so unloading the last overlay restores the scene exactly
    /// instead of leaving a copy with extra vertices.
    fn sync_overlay_snapshot(&mut self) -> bool {
        let want_overlay = self.extensions.overlay_key();
        if want_overlay == self.overlay_drawn {
            return false;
        }
        self.overlay_drawn = want_overlay;
        self.snapshot_version += 1;
        self.snapshot = match want_overlay {
            Some(_) => Arc::new(blackbird_ui::extensions_manager::compose_overlays(
                &self.base_snapshot,
                self.extensions.overlays(),
                self.colormap.clone(),
                self.snapshot_version,
            )),
            None => Arc::clone(&self.base_snapshot),
        };
        true
    }

    /// The extensions harness (`--extensions-probe <file>`). It drives the
    /// real frame loop and the real manager, one step per window of frames:
    ///
    /// 0. write the declarative fixture mod beside the probe file, capture the
    ///    base snapshot fingerprint, screenshot `ui_ext_base.png`;
    /// 1. boot the standard manager (which discovers and loads the fixture),
    ///    check the overlay changed the snapshot and marked `MODDED`,
    ///    screenshot `ui_ext_loaded.png`;
    /// 2. unload, check the snapshot is the base `Arc` again and
    ///    bit-identical, not modded and with no overlay, screenshot
    ///    `ui_ext_unloaded.png`;
    /// 3. load again, rewrite the fixture pack with the triangle moved (same
    ///    vertex count) and `reload`, check the composed fingerprint changed,
    ///    screenshot `ui_ext_reloaded.png`;
    /// 4. unload, check the base snapshot is restored bit-identically once
    ///    more;
    /// 5. write the verdict to `<file>.done` and close.
    ///
    /// Any failed check is named in `<file>.done` and exits non-zero.
    fn extensions_probe_ui(&mut self, ctx: egui::Context) {
        let Some(probe) = self.extensions_probe.as_ref() else { return };
        let step = probe.step;
        let frame = self.frames_rendered;
        let log = probe.log.clone();
        let root = probe.project_root.clone();
        let base_fp = probe.base_fingerprint;
        let base_ver = probe.base_version;
        let base_count = probe.base_vertex_count;
        let loaded_fp = probe.loaded_fingerprint;
        let loaded_count = probe.loaded_vertex_count;
        ctx.request_repaint();
        match step {
            0 if frame >= 20 => {
                let base = Arc::clone(&self.base_snapshot);
                let fp = snapshot_fingerprint(&base);
                if let Some(p) = self.extensions_probe.as_mut() {
                    p.base_fingerprint = fp;
                    p.base_version = base.version;
                    p.base_vertex_count = base.mesh_vertices.len();
                }
                self.ext_probe_check(
                    "before load: snapshot is the base Arc",
                    Arc::ptr_eq(&self.snapshot, &self.base_snapshot),
                );
                self.ext_probe_check("before load: not modded", !self.extensions.modded());
                self.ext_probe_check(
                    "before load: no overlay",
                    self.extensions.overlays().is_empty()
                        && self.extensions.overlay_key().is_none(),
                );
                if let Err(e) =
                    write_extensions_probe_mod(&root, base.bbox_min, base.bbox_max, 0.0)
                {
                    self.ext_probe_fail(&format!("fixture: {e}"));
                }
                self.ext_probe_log("base", "");
                let shot = extensions_probe_shot(&log, "base");
                self.probe_shot(ctx.clone(), &shot);
                self.extensions_probe_set_step(1);
            }
            1 if frame >= 28 => {
                self.extensions.ensure_booted();
                self.extensions_dialog = true;
                self.sync_overlay_snapshot();
                let modded = self.extensions.modded();
                let overlays = self.extensions.overlays().len();
                let loaded = self.extensions.loaded_count();
                let changed = !Arc::ptr_eq(&self.snapshot, &self.base_snapshot);
                let ver = self.snapshot.version;
                let count = self.snapshot.mesh_vertices.len();
                let fp = snapshot_fingerprint(&self.snapshot);
                if let Some(p) = self.extensions_probe.as_mut() {
                    p.loaded_fingerprint = fp;
                    p.loaded_vertex_count = count;
                }
                self.ext_probe_check("after load: MODDED badge is true", modded);
                self.ext_probe_check("after load: one overlay is loaded", overlays == 1);
                self.ext_probe_check("after load: the fixture mod is loaded", loaded == 1);
                self.ext_probe_check("after load: snapshot is not the base Arc", changed);
                self.ext_probe_check("after load: snapshot version changed", ver > base_ver);
                self.ext_probe_check(
                    "after load: overlay vertices joined the snapshot",
                    count > base_count,
                );
                self.ext_probe_check(
                    "after load: overlay key matches what was drawn",
                    self.extensions.overlay_key().is_some()
                        && self.overlay_drawn == self.extensions.overlay_key(),
                );
                self.ext_probe_log(
                    "loaded",
                    &format!(
                        "changed={changed} vertex_count={count} base_vertex_count={base_count}"
                    ),
                );
                let shot = extensions_probe_shot(&log, "loaded");
                self.probe_shot(ctx.clone(), &shot);
                self.extensions_probe_set_step(2);
            }
            2 if frame >= 36 => {
                self.extensions.unload(PROBE_EXT_ID);
                self.sync_overlay_snapshot();
                let fp = snapshot_fingerprint(&self.snapshot);
                let same_arc = Arc::ptr_eq(&self.snapshot, &self.base_snapshot);
                let restored = same_arc
                    && fp == base_fp
                    && self.snapshot.version == base_ver
                    && self.snapshot.mesh_vertices.len() == base_count;
                self.ext_probe_check(
                    "after unload: base snapshot restored bit-identically",
                    restored,
                );
                self.ext_probe_check(
                    "after unload: MODDED badge is false",
                    !self.extensions.modded(),
                );
                self.ext_probe_check(
                    "after unload: no overlays remain",
                    self.extensions.overlays().is_empty()
                        && self.extensions.overlay_key().is_none(),
                );
                self.ext_probe_check(
                    "after unload: no extension is loaded",
                    self.extensions.loaded_count() == 0,
                );
                self.ext_probe_check(
                    "after unload: overlay_drawn is none",
                    self.overlay_drawn.is_none(),
                );
                self.ext_probe_log(
                    "unloaded",
                    &format!(
                        "restored={restored} fingerprint={fp:016x} base_fingerprint={base_fp:016x}"
                    ),
                );
                let shot = extensions_probe_shot(&log, "unloaded");
                self.probe_shot(ctx.clone(), &shot);
                self.extensions_probe_set_step(3);
            }
            3 if frame >= 44 => {
                self.extensions.load(PROBE_EXT_ID);
                self.sync_overlay_snapshot();
                let fp1 = snapshot_fingerprint(&self.snapshot);
                let count1 = self.snapshot.mesh_vertices.len();
                self.ext_probe_check(
                    "after load again: modded and one overlay",
                    self.extensions.modded() && self.extensions.overlays().len() == 1,
                );
                self.ext_probe_check(
                    "after load again: the same composite comes back",
                    !Arc::ptr_eq(&self.snapshot, &self.base_snapshot)
                        && self.extensions.loaded_count() == 1
                        && fp1 == loaded_fp
                        && count1 == loaded_count,
                );
                let base = Arc::clone(&self.base_snapshot);
                if let Err(e) =
                    write_extensions_probe_mod(&root, base.bbox_min, base.bbox_max, 0.35)
                {
                    self.ext_probe_fail(&format!("fixture update: {e}"));
                }
                self.extensions.reload(PROBE_EXT_ID);
                self.sync_overlay_snapshot();
                let fp2 = snapshot_fingerprint(&self.snapshot);
                let count2 = self.snapshot.mesh_vertices.len();
                let moved = fp2 != fp1;
                self.ext_probe_check(
                    "after reload: the mod is still loaded and modded",
                    self.extensions.loaded_count() == 1
                        && self.extensions.modded()
                        && self.extensions.overlays().len() == 1,
                );
                self.ext_probe_check(
                    "after reload: still not the base Arc",
                    !Arc::ptr_eq(&self.snapshot, &self.base_snapshot),
                );
                self.ext_probe_check(
                    "after reload: same vertex count (geometry moved, not added)",
                    count2 == loaded_count,
                );
                self.ext_probe_check("after reload: composed geometry changed", moved);
                self.ext_probe_log(
                    "reloaded",
                    &format!(
                        "moved={moved} vertex_count={count2} fp_before={fp1:016x} fp_after={fp2:016x}"
                    ),
                );
                let shot = extensions_probe_shot(&log, "reloaded");
                self.probe_shot(ctx.clone(), &shot);
                self.extensions_probe_set_step(4);
            }
            4 if frame >= 52 => {
                self.extensions.unload(PROBE_EXT_ID);
                self.sync_overlay_snapshot();
                let fp = snapshot_fingerprint(&self.snapshot);
                let restored = Arc::ptr_eq(&self.snapshot, &self.base_snapshot)
                    && fp == base_fp
                    && self.snapshot.version == base_ver
                    && self.snapshot.mesh_vertices.len() == base_count;
                self.ext_probe_check(
                    "after final unload: base snapshot restored bit-identically",
                    restored,
                );
                self.ext_probe_check(
                    "after final unload: MODDED badge is false",
                    !self.extensions.modded(),
                );
                self.ext_probe_check(
                    "after final unload: loaded count is zero",
                    self.extensions.loaded_count() == 0
                        && self.extensions.overlays().is_empty()
                        && self.overlay_drawn.is_none(),
                );
                self.ext_probe_log(
                    "unloaded_after_reload",
                    &format!(
                        "restored={restored} fingerprint={fp:016x} base_fingerprint={base_fp:016x}"
                    ),
                );
                self.extensions_probe_set_step(5);
            }
            5 if frame >= 60 => {
                self.finish_extensions_probe(ctx.clone());
            }
            _ => {
                if frame > 900 {
                    self.ext_probe_fail("timed out waiting for the probe steps");
                    self.ext_probe_log("timeout", "");
                    self.finish_extensions_probe(ctx.clone());
                }
            }
        }
    }

    fn extensions_probe_set_step(&mut self, step: u32) {
        if let Some(p) = self.extensions_probe.as_mut() {
            p.step = step;
        }
    }

    fn ext_probe_fail(&mut self, why: &str) {
        if let Some(p) = self.extensions_probe.as_mut() {
            p.failures.push(why.to_string());
        }
    }

    fn ext_probe_check(&mut self, what: &str, ok: bool) {
        if !ok {
            self.ext_probe_fail(&format!("FAILED: {what}"));
        }
    }

    fn ext_probe_log(&mut self, step: &str, extra: &str) {
        let Some(p) = self.extensions_probe.as_ref() else { return };
        let log = p.log.clone();
        let line = format!(
            "ext-{step} frame={} ver={} base_ver={} overlays={} loaded={} modded={} overlay_key={} restored={} fp={:016x} base_fp={:016x} {}\n",
            self.frames_rendered,
            self.snapshot.version,
            p.base_version,
            self.extensions.overlays().len(),
            self.extensions.loaded_count(),
            self.extensions.modded(),
            self.extensions.overlay_key().is_some() || self.overlay_drawn.is_some(),
            Arc::ptr_eq(&self.snapshot, &self.base_snapshot),
            snapshot_fingerprint(&self.snapshot),
            p.base_fingerprint,
            extra,
        );
        if let Some(parent) = log.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        if let Ok(mut f) = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&log)
        {
            use std::io::Write;
            let _ = f.write_all(line.as_bytes());
        }
    }

    fn finish_extensions_probe(&mut self, ctx: egui::Context) {
        let Some(p) = self.extensions_probe.as_mut() else { return };
        if p.finished {
            return;
        }
        p.finished = true;
        let log = p.log.clone();
        let failures = p.failures.clone();
        let base_fp = p.base_fingerprint;
        let ok = failures.is_empty();
        let line = format!(
            "ext_probe done ok={ok} ver={} restored={} modded={} loaded={} overlays={} fp={:016x} base_fp={base_fp:016x} failures={}\n",
            self.snapshot.version,
            Arc::ptr_eq(&self.snapshot, &self.base_snapshot),
            self.extensions.modded(),
            self.extensions.loaded_count(),
            self.extensions.overlays().len(),
            snapshot_fingerprint(&self.snapshot),
            if failures.is_empty() {
                "none".to_string()
            } else {
                failures.join(" | ")
            },
        );
        if let Some(parent) = log.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let _ = std::fs::write(log.with_extension("done"), &line);
        if let Ok(mut f) = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&log)
        {
            use std::io::Write;
            let _ = f.write_all(line.as_bytes());
        }
        if !ok {
            // A failed harness must not exit 0: a gate that silently passes is
            // worse than one that is missing.
            std::process::exit(1);
        }
        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
    }

    fn p3_fail(&mut self, why: &str) {
        if let Some(p) = self.phase3_probe.as_mut() {
            p.failures.push(why.to_string());
        }
    }

    fn p3_check(&mut self, what: &str, ok: bool) {
        if !ok {
            self.p3_fail(&format!("FAILED: {what}"));
        }
    }

    fn p3_set_step(&mut self, step: u32) {
        let frame = self.frames_rendered as u64;
        if let Some(p) = self.phase3_probe.as_mut() {
            p.step = step;
            p.step_frame = frame;
        }
    }

    fn p3_record_shot(&mut self, name: &str) {
        if let Some(p) = self.phase3_probe.as_mut() {
            p.shots.push(name.to_string());
        }
    }

    /// The Phase-3 acceptance harness (`--phase3-probe <file>`).
    ///
    /// Builds a real two-branch history in a temp store with
    /// `blackbird-vcs`, drives the Versioning panel through its library
    /// path, starts a loopback worker (`blackbird-remote`, core profile),
    /// drives the Remote panel through health -> submit -> status -> verified
    /// result -> notebook, opens the Extensions Manager, and writes one
    /// screenshot per view (`ui_phase3_viewport/extensions/versioning/remote.png`)
    /// beside the log. The verdict goes to `<file>.done`; any failed check
    /// exits non-zero.
    fn phase3_probe_ui(&mut self, ctx: egui::Context) {
        let Some((step, step_frame, log, root, token_env, start_frame)) = self.phase3_probe.as_ref().map(|p| {
            (
                p.step,
                p.step_frame,
                p.log.clone(),
                p.project_root.clone(),
                p.token_env.clone(),
                p.start_frame,
            )
        }) else {
            return;
        };
        let frame = self.frames_rendered as u64;
        if frame < 20 {
            return;
        }
        ctx.request_repaint();
        let elapsed = frame.saturating_sub(if start_frame == 0 { frame } else { start_frame });
        match step {
            0 => {
                if let Some(p) = self.phase3_probe.as_mut() {
                    p.start_frame = frame;
                }
                // 1. Real two-branch history through `blackbird-vcs`.
                let vcs_root = root.join("vcs_project");
                let worker_root = root.join("worker_project");
                let _ = std::fs::remove_dir_all(&vcs_root);
                let _ = std::fs::remove_dir_all(&worker_root);
                if let Err(e) = std::fs::create_dir_all(&worker_root) {
                    self.p3_fail(&format!("create worker project: {e}"));
                }
                if let Err(e) = blackbird_ui::versioning_panel::build_two_branch_fixture(&vcs_root) {
                    self.p3_fail(&format!("vcs fixture: {e}"));
                }
                self.versioning.set_root(&vcs_root);
                self.versioning.diff_a = "main".to_string();
                self.versioning.diff_b = "feature".to_string();
                self.versioning.run_diff();
                self.versioning.merge_branch = "feature".to_string();
                self.versioning.run_merge();
                let branches = self.versioning.branches.len();
                let commits = self.versioning.commits.len();
                let fields = self.versioning.diff_fields().len();
                let conflicts = self
                    .versioning
                    .merge_result
                    .as_ref()
                    .map(|m| m.conflicts.len())
                    .unwrap_or(0);
                if let Some(p) = self.phase3_probe.as_mut() {
                    p.vcs_branches = branches;
                    p.vcs_commits = commits;
                    p.vcs_diff_fields = fields;
                    p.vcs_conflicts = conflicts;
                }
                self.p3_check("vcs store initialized", self.versioning.initialized);
                self.p3_check("vcs shows two branches", branches == 2);
                self.p3_check("vcs shows three commits", commits == 3);
                self.p3_check("vcs field diff names a changed scene field", fields > 0);
                self.p3_check("vcs merge reports a real conflict", conflicts > 0);
                self.p3_check(
                    "vcs commit list labels both branches",
                    self.versioning
                        .commits
                        .iter()
                        .any(|c| c.branches.iter().any(|b| b == "main"))
                        && self
                            .versioning
                            .commits
                            .iter()
                            .any(|c| c.branches.iter().any(|b| b == "feature")),
                );

                // 2. Loopback worker through `blackbird-remote`.
                let token = "ui-phase3-probe-loopback-token-xyz";
                std::env::set_var(&token_env, token);
                let mut config =
                    blackbird_remote::WorkerConfig::new("127.0.0.1:0", token, &worker_root);
                config.profile = blackbird_ext_host::BootProfile::CoreOnly;
                match blackbird_remote::start_worker(config) {
                    Ok(handle) => {
                        self.remote.url = format!("http://{}", handle.addr);
                        self.remote.token_env = token_env.clone();
                        let scene = std::env::current_dir()
                            .unwrap_or_else(|_| PathBuf::from("."))
                            .join("cases")
                            .join("aircraft_trainer")
                            .join("scene.json");
                        if !scene.exists() {
                            self.p3_fail(&format!(
                                "trainer scene not found at {}",
                                scene.display()
                            ));
                        }
                        self.remote.scene_path = scene.display().to_string();
                        self.remote.out_dir = root.join("remote_out").display().to_string();
                        self.remote.notebook_out = root.join("colab.ipynb").display().to_string();
                        if let Some(p) = self.phase3_probe.as_mut() {
                            p.worker = Some(handle);
                        }
                        let health_ok = self.remote.check_health_sync();
                        self.p3_check("worker health ok", health_ok);
                        let profile = self
                            .remote
                            .health
                            .as_ref()
                            .and_then(|h| h.get("profile"))
                            .and_then(|v| v.as_str())
                            .unwrap_or("")
                            .to_string();
                        if let Some(p) = self.phase3_probe.as_mut() {
                            p.worker_profile = profile.clone();
                        }
                        self.p3_check("worker profile is core", profile == "core");
                        let submit_ok = self.remote.submit_sync();
                        self.p3_check("remote submit accepted", submit_ok);
                        let jid = self.remote.selected_job.clone();
                        if let Some(p) = self.phase3_probe.as_mut() {
                            p.job_id = jid;
                        }
                    }
                    Err(e) => self.p3_fail(&format!("start loopback worker: {e}")),
                }

                // 3. The viewport must be showing a detailed assembly model,
                // and every displayed number carries its provenance.
                let bodies = self.snapshot.bodies.len();
                let verts = self.snapshot.mesh_vertices.len();
                self.p3_check(
                    "viewport shows a detailed assembly model",
                    bodies > 0 && verts > 100,
                );
                let adapter = probe_gpu()
                    .map(|r| r.name)
                    .unwrap_or_else(|e| format!("cpu ({e})"));
                let scene_hash = self
                    .run
                    .as_ref()
                    .map(|r| r.receipt.scene_hash.clone())
                    .or_else(|| {
                        self.matched_scene
                            .as_ref()
                            .and_then(|m| m.scene.canonical_hash().ok())
                    })
                    .unwrap_or_else(|| {
                        self.demo_scene.canonical_hash().unwrap_or_default()
                    });
                let solver = self
                    .run
                    .as_ref()
                    .map(|r| r.receipt.solver.clone())
                    .unwrap_or_else(|| format!("{:?}", self.demo_scene.solver));
                let modded = self.extensions.modded();
                let provenance = format!(
                    "solver={solver} scene_hash={} modded={modded} model_bodies={bodies} mesh_vertices={verts}",
                    &scene_hash[..scene_hash.len().min(16)]
                );
                if let Some(p) = self.phase3_probe.as_mut() {
                    p.adapter = adapter;
                    p.provenance = provenance;
                }
                self.p3_record_shot("viewport");
                let shot = phase3_probe_shot(&log, "viewport");
                self.probe_shot(ctx.clone(), &shot);
                self.p3_set_step(10);
            }
            // Each screenshot request is held until the PNG actually exists:
            // egui's screenshot callback lands a frame or more after the
            // request, so switching windows in the same frame captured the
            // wrong panel.
            10 if frame.saturating_sub(step_frame) >= 4 => {
                self.extensions.ensure_booted();
                self.extensions.window_pos = Some([60.0, 70.0]);
                self.extensions_dialog = true;
                self.versioning_dialog = false;
                self.remote_dialog = false;
                self.p3_set_step(11);
            }
            11 if frame.saturating_sub(step_frame) >= 8 => {
                self.p3_record_shot("extensions");
                let shot = phase3_probe_shot(&log, "extensions");
                self.probe_shot(ctx.clone(), &shot);
                self.p3_set_step(12);
            }
            12 if frame.saturating_sub(step_frame) >= 3 => {
                let shot = phase3_probe_shot(&log, "extensions");
                if shot.exists() {
                    self.extensions_dialog = false;
                    self.versioning.window_pos = Some([60.0, 70.0]);
                    self.versioning_dialog = true;
                    self.p3_set_step(13);
                }
            }
            13 if frame.saturating_sub(step_frame) >= 8 => {
                self.p3_record_shot("versioning");
                let shot = phase3_probe_shot(&log, "versioning");
                self.probe_shot(ctx.clone(), &shot);
                self.p3_set_step(14);
            }
            14 if frame.saturating_sub(step_frame) >= 3 => {
                let shot = phase3_probe_shot(&log, "versioning");
                if shot.exists() {
                    self.versioning_dialog = false;
                    self.remote.window_pos = Some([60.0, 70.0]);
                    self.remote_dialog = true;
                    self.p3_set_step(15);
                }
            }
            15 if frame.saturating_sub(step_frame) >= 8 => {
                self.p3_set_step(16);
            }
            16 => {
                let _ = elapsed;
                let state = self
                    .remote
                    .job_status
                    .as_ref()
                    .and_then(|v| v.get("status"))
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string();
                if state != "done" && state != "failed" && state != "cancelled" {
                    let waited = self
                        .phase3_probe
                        .as_ref()
                        .and_then(|p| p.started)
                        .map(|t| t.elapsed().as_secs_f64())
                        .unwrap_or(0.0);
                    if waited > 120.0 {
                        self.p3_fail("timeout waiting for remote job to finish");
                        self.p3_set_step(18);
                    } else if frame.is_multiple_of(4) || self.remote.job_status.is_none() {
                        let _ = self.remote.status_sync();
                    }
                } else {
                    self.p3_check("remote job finished done", state == "done");
                    if state == "done" {
                        self.p3_check("progress reached 1.0", self.remote.progress >= 1.0);
                        let ok = self.remote.fetch_result_sync();
                        self.p3_check("result fetched and verified", ok);
                        if let Some(v) = self.remote.verified.clone() {
                            self.p3_check(
                                "receipt names the remote worker",
                                v.bundle.receipt.worker.is_some(),
                            );
                            self.p3_check(
                                "verification reports two standard artifacts",
                                v.verification.artifacts.len() == 2
                                    && v.verification.artifacts.iter().all(|a| a.ok),
                            );
                            self.p3_check(
                                "results hash matches the receipt",
                                v.bundle.receipt.results_hash == v.verification.results_hash,
                            );
                            self.p3_check(
                                "saved verified result exists",
                                v.saved_path.as_ref().is_some_and(|p| p.exists()),
                            );
                        }
                        let nb_ok = self.remote.generate_notebook_sync();
                        self.p3_check("colab notebook generated", nb_ok);
                        let nb_path = PathBuf::from(&self.remote.notebook_out);
                        if let Ok(text) = std::fs::read_to_string(&nb_path) {
                            match blackbird_ui::remote_panel::validate_notebook_text(&text) {
                                Ok(summary) => {
                                    self.remote.notebook_validation = Some(summary);
                                }
                                Err(e) => self.p3_fail(&format!("notebook validation: {e}")),
                            }
                        } else {
                            self.p3_fail("notebook output file missing after generation");
                        }
                    }
                    self.p3_record_shot("remote");
                    let shot = phase3_probe_shot(&log, "remote");
                    self.probe_shot(ctx.clone(), &shot);
                    self.p3_set_step(17);
                }
            }
            17 if frame.saturating_sub(step_frame) >= 3 => {
                let shot = phase3_probe_shot(&log, "remote");
                if shot.exists() {
                    self.p3_set_step(18);
                }
            }
            18 if frame.saturating_sub(step_frame) >= 3 => {
                self.finish_phase3_probe(ctx.clone());
            }
            _ => {}
        }
    }

    fn finish_phase3_probe(&mut self, ctx: egui::Context) {
        let Some(p) = self.phase3_probe.as_ref() else { return };
        if p.finished {
            return;
        }
        let log = p.log.clone();
        let failures = p.failures.clone();
        let ok = failures.is_empty();
        let v = self.remote.verified.as_ref();
        let verified = v.map(|r| r.verification.verified).unwrap_or(false);
        let results_hash = v
            .map(|r| r.verification.results_hash.clone())
            .unwrap_or_default();
        let artifacts = v.map(|r| r.verification.artifacts.len()).unwrap_or(0);
        let solver = v
            .map(|r| r.bundle.receipt.solver.clone())
            .unwrap_or_default();
        let scene_hash = v
            .map(|r| r.bundle.receipt.scene_hash.clone())
            .unwrap_or_default();
        let receipt_modded = v
            .map(|r| !r.bundle.receipt.extensions_applied.is_empty())
            .unwrap_or(false);
        let log_tail = self.remote.log.iter().rev().take(4).cloned().collect::<Vec<_>>();
        let line = format!(
            "phase3_probe done ok={ok} vcs_branches={} vcs_commits={} vcs_diff_fields={} vcs_conflicts={} \
             worker_profile={} worker_job={} worker_verified={verified} results_hash={results_hash} \
             artifacts={artifacts} solver={solver} scene_hash={} receipt_modded={receipt_modded} \
             adapter={} {} shots={} notebook={} log_tail={} failures={}\n",
            p.vcs_branches,
            p.vcs_commits,
            p.vcs_diff_fields,
            p.vcs_conflicts,
            p.worker_profile,
            p.job_id,
            if scene_hash.len() > 16 { &scene_hash[..16] } else { &scene_hash },
            p.adapter,
            p.provenance,
            p.shots.join(","),
            self.remote.notebook_validation.as_deref().unwrap_or("none"),
            log_tail.join(" | "),
            if failures.is_empty() { "none".to_string() } else { failures.join(" | ") },
        );
        if let Some(probe) = self.phase3_probe.as_mut() {
            probe.finished = true;
        }
        if let Some(parent) = log.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let _ = std::fs::write(log.with_extension("done"), &line);
        if let Ok(mut f) = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&log)
        {
            use std::io::Write;
            let _ = f.write_all(line.as_bytes());
        }
        if let Some(p) = self.phase3_probe.as_mut() {
            // Drop the worker handle explicitly before exit so its threads stop.
            p.worker = None;
        }
        if !ok {
            std::process::exit(1);
        }
        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
    }

    /// Stops the live solver. Safe to call when no solver runs.
    fn stop_live_mode(&mut self) {
        self.live_running = false;
        self.live_latest_frame = None;
        self.live_active_mode = None;
        self.live_active_mod = None;
        self.live_error_shown = None;
        if let Some(old) = self.live_handle.take() {
            let _ = old.send(LiveCommand::Shutdown);
        }
    }

    /// The selection the picker asks for right now.
    fn live_selection(&self) -> LiveSelection {
        match &self.live_mod {
            Some(m) => LiveSelection::Mod {
                address: m.address.clone(),
            },
            None => LiveSelection::Builtin(self.live_mode),
        }
    }

    /// The selection the running worker was spawned for, if any. A builtin
    /// selection stays `Builtin` even while an overriding mod answers it.
    fn active_live_selection(&self) -> Option<LiveSelection> {
        match (self.live_active_mode, &self.live_active_mod) {
            (Some(mode), _) => Some(LiveSelection::Builtin(mode)),
            (None, Some(address)) => Some(LiveSelection::Mod {
                address: address.clone(),
            }),
            (None, None) => None,
        }
    }

    /// Spawns whatever the picker currently selects. A builtin mode routes
    /// through a loaded overriding mod inside `spawn_live_mode`.
    fn spawn_live_selection(&mut self, start_running: bool) {
        match self.live_mod.clone() {
            Some(choice) => self.spawn_live_mod(choice, start_running),
            None => self.spawn_live_mode(self.live_mode, start_running),
        }
    }

    /// Reconciles the picker with the loaded mods. Returns the running flag
    /// to respawn with when the worker must be replaced: the user picked a
    /// different mode, or the mod stepper that was running was unloaded.
    ///
    /// The UI frame handler calls this each frame after the combo box; the
    /// test calls it directly so the unload fallback is proved without a
    /// window.
    fn reconcile_live_selection(&mut self, handle_present: bool) -> Option<bool> {
        let booted = self.extensions.is_booted();
        // A selected mod that is no longer loaded falls back to the builtin
        // mode before the picker compares selections.
        let mut stale_selection = false;
        if booted {
            if let Some(m) = &self.live_mod {
                if !self
                    .extensions
                    .live_steppers()
                    .iter()
                    .any(|c| c.address == m.address)
                {
                    let stale = self.live_mod.take().expect("checked above");
                    stale_selection = true;
                    self.logs.push(format!(
                        "Live mod {} is no longer loaded; using {}.",
                        stale.label,
                        self.live_mode.label()
                    ));
                }
            }
        }
        let active_mod_gone = booted
            && self
                .live_active_mod
                .as_ref()
                .map(|a| {
                    !self
                        .extensions
                        .live_steppers()
                        .iter()
                        .any(|c| c.address == *a)
                })
                .unwrap_or(false);
        if active_mod_gone && !stale_selection {
            self.logs.push(format!(
                "Mod override of {} unloaded; restoring the builtin stepper.",
                self.live_mode.label()
            ));
        }
        if !handle_present {
            return None;
        }
        let selection_changed = self.active_live_selection().as_ref() != Some(&self.live_selection());
        if selection_changed || active_mod_gone {
            // A mode change restarts running (the old behaviour); an unload
            // fallback keeps whether the session was running or paused.
            let start_running = if active_mod_gone {
                self.live_running
            } else {
                true
            };
            return Some(start_running);
        }
        None
    }

    /// Starts a dynamic stepper (a mod `live_stepper`) on the shared registry.
    /// The caller has already stopped any old worker and set `live_running`.
    fn start_dynamic_live(
        &mut self,
        address: String,
        builtin_mode: Option<LiveSimMode>,
        start_running: bool,
    ) {
        // Selecting a mod through the picker has booted the manager; an
        // override is only ever known after boot, so this never boots a
        // manager that was not already interested in mods.
        let host = self.extensions.live_host();
        self.live_active_mod = None;
        match host.stepper(&address) {
            Ok(stepper) => {
                self.live_dt_s = stepper.dt_s();
                self.live_active_mod = Some(address);
                self.live_handle = Some(LiveHandle::spawn(stepper, start_running));
            }
            Err(e) => {
                let label = self
                    .live_mod
                    .as_ref()
                    .map(|m| m.label.clone())
                    .or_else(|| builtin_mode.map(|m| m.label().to_string()))
                    .unwrap_or_else(|| address.clone());
                self.logs
                    .push(format!("Failed to start live mod {label}: {e}"));
                self.live_running = false;
            }
        }
        if let Some(h) = &self.live_handle {
            let _ = h.send(LiveCommand::SetSpeed(self.live_speed));
        }
    }

    /// Spawns one selected mod `live_stepper` capability.
    fn spawn_live_mod(&mut self, choice: LiveModMode, start_running: bool) {
        if self.run.is_some() {
            self.logs.push(
                "Live mode not started. A saved run is open in the 3D view."
                    .to_string(),
            );
            return;
        }
        self.stop_live_mode();
        self.live_mod = Some(choice.clone());
        self.live_active_mode = None;
        self.live_active_mod = None;
        self.live_monitors.clear();
        self.live_latest_frame = None;
        self.live_frame_needs_camera = true;
        self.live_running = start_running;
        self.start_dynamic_live(choice.address, None, start_running);
    }


    /// Starts the rigid live tier (R9): the loaded scene's rigid
    /// solver block when it has one, else the labelled built-in
    /// demo rigid scene. `pre_steps` substeps run immediately
    /// (the `--rigid-live` screenshot path states 120, so the
    /// picture shows the settled stack and swung pendulum, and
    /// the log says so). The UI holds no simulation logic: the
    /// stepper steps, this renders its summary and body poses.
    fn start_rigid_live(&mut self, pre_steps: usize) {
        self.stop_live_mode();
        // Edges separate resting bodies that share the speed-0
        // colour; the user can toggle wireframe off again.
        self.show_wireframe = true;
        let (params, source) = match rigid_params_from_scene(&self.demo_scene) {
            Some(params) if !params.bodies.is_empty() => (
                params,
                format!("rigid solver block of scene '{}'", self.demo_scene.case_name),
            ),
            _ => (
                demo_rigid_params(),
                "built-in demo rigid scene (loaded scene has no rigid solver block)"
                    .to_string(),
            ),
        };
        let scene = match RigidScene::from_params(&params) {
            Ok(scene) => scene,
            Err(e) => {
                self.logs.push(format!("Rigid live not started: {e}"));
                return;
            }
        };
        let mut live = match RigidLiveStepper::with_default_ring(
            scene,
            RigidSolverSettings::default(),
        ) {
            Ok(live) => live,
            Err(e) => {
                self.logs.push(format!("Rigid live not started: {e}"));
                return;
            }
        };
        for _ in 0..pre_steps {
            if let Err(e) = live.step() {
                self.logs.push(format!("Rigid live pre-step failed: {e}"));
                break;
            }
        }
        self.rigid_source = source.clone();
        self.rigid_live = Some(live);
        self.rigid_dialog = true;
        self.rigid_running = false;
        self.geometry_is_demo = false;
        self.refresh_rigid_snapshot(true);
        self.logs.push(format!(
            "Rigid live started from {source}; {pre_steps} substep(s) pre-stepped. \
             Headline cl/cd/cm stay 0.0: this solver computes no aero coefficients."
        ));
    }

    /// Rebuilds the 3D display snapshot from the rigid stepper's
    /// current body poses (display triangulation only).
    fn refresh_rigid_snapshot(&mut self, frame_camera: bool) {
        let Some(live) = &self.rigid_live else {
            return;
        };
        let mesh = rigid_display_mesh(live.scene());
        self.snapshot_version += 1;
        let (snap, range) = build_triangle_mesh_snapshot(
            self.snapshot_version,
            &mesh.positions,
            &mesh.triangles,
            Some(&mesh.scalars),
            &mesh.label,
            self.colormap.clone(),
        );
        if frame_camera {
            // Frame the bounded bodies, not the display mesh: the
            // plane quad and terrain grid would push the camera so
            // far back the bodies vanish behind the panel.
            let mut min = glam::Vec3::splat(f32::INFINITY);
            let mut max = glam::Vec3::splat(f32::NEG_INFINITY);
            for body in &live.scene().bodies {
                if matches!(body.shape, blackbird_rigid::RigidShape::Plane { .. }) {
                    continue;
                }
                let pos = glam::Vec3::new(
                    body.position_m.x as f32,
                    body.position_m.y as f32,
                    body.position_m.z as f32,
                );
                min = min.min(pos - glam::Vec3::splat(0.75));
                max = max.max(pos + glam::Vec3::splat(0.75));
            }
            if min.x.is_finite() {
                // A three-quarter view reads as 3D in the proof
                // screenshot; the user can orbit from there.
                self.camera.azimuth_rad = 0.9;
                self.camera.elevation_rad = 0.55;
                self.camera.frame_bounds(min, max);
                // Shift the bodies left of the summary window,
                // which opens over the viewport's right side.
                self.camera.pan(-260.0, 0.0);
            } else {
                self.camera.frame_bounds(snap.bbox_min, snap.bbox_max);
            }
        }
        self.adopt_snapshot(Arc::new(snap));
        self.scalar_range = range;
    }

    /// Rigid Bodies (Live) window (R9): the labelled LiveSummary
    /// plus Step / Run / Step back / Reset controls. All numbers
    /// come from the stepper's summary; nothing is computed here.
    fn show_rigid_window(&mut self, ui: &mut egui::Ui) {
        let Some(live) = &self.rigid_live else {
            self.rigid_dialog = false;
            return;
        };
        let summary = live.summary();
        let mut open = true;
        let mut action: Option<&'static str> = None;
        let t = self.design.tokens();
        egui::Window::new("Rigid Bodies (Live)")
            .frame(
                egui::Frame::window(ui.style())
                    .fill(t.bg_elevated)
                    .stroke(egui::Stroke::new(1.0, t.border_strong))
                    .shadow(t.window_shadow()),
            )
            .open(&mut open)
            .default_pos([1080.0, 70.0])
            .default_width(430.0)
            .show(ui, |ui| {
                ui.label(format!("Source: {}", self.rigid_source));
                ui.label(&summary.label);
                ui.label(format!(
                    "step {}  t = {:.3} s  dt = {:.5} s  step-back available: {}",
                    summary.step_index,
                    summary.simulated_time_s,
                    summary.dt_s,
                    summary.step_back_available
                ));
                ui.label(format!(
                    "contacts {}  candidate pairs {}  max penetration {:.4} m  \
                     sleeping {}  broken joints {}  CCD hits {}  collider contacts {}",
                    summary.contact_points,
                    summary.candidate_pairs,
                    summary.max_penetration_m,
                    summary.sleeping_bodies,
                    summary.broken_joints,
                    summary.ccd_hits,
                    summary.static_collider_contacts
                ));
                ui.label(format!(
                    "headline cl/cd/cm = {:.1}/{:.1}/{:.1} ({})",
                    summary.headline_cl,
                    summary.headline_cd,
                    summary.headline_cm,
                    summary.headline_note
                ));
                ui.separator();
                egui::Grid::new("rigid_bodies_grid")
                    .striped(true)
                    .show(ui, |ui| {
                        ui.label("body");
                        ui.label("state");
                        ui.label("position [m]");
                        ui.label("velocity [m/s]");
                        ui.end_row();
                        for body in &summary.bodies {
                            ui.label(&body.name);
                            ui.label(&body.state);
                            ui.label(format!(
                                "({:.2}, {:.2}, {:.2})",
                                body.position_m[0], body.position_m[1], body.position_m[2]
                            ));
                            ui.label(format!(
                                "({:.2}, {:.2}, {:.2})",
                                body.velocity_m_s[0],
                                body.velocity_m_s[1],
                                body.velocity_m_s[2]
                            ));
                            ui.end_row();
                        }
                    });
                if !summary.joints.is_empty() {
                    ui.separator();
                    for joint in &summary.joints {
                        ui.label(format!(
                            "joint {} ({}) broken={} force {:.1} N torque {:.1} N·m",
                            joint.name, joint.kind, joint.broken, joint.force_n,
                            joint.torque_nm
                        ));
                    }
                }
                for warning in &summary.warnings {
                    ui.colored_label(egui::Color32::YELLOW, warning);
                }
                ui.separator();
                ui.horizontal(|ui| {
                    if ui
                        .button(if self.rigid_running { "Pause" } else { "Run" })
                        .clicked()
                    {
                        action = Some("run_pause");
                    }
                    if ui.button("Step").clicked() {
                        action = Some("step");
                    }
                    if ui
                        .add_enabled(
                            summary.step_back_available > 0,
                            egui::Button::new("Step back"),
                        )
                        .clicked()
                    {
                        action = Some("step_back");
                    }
                    if ui.button("Reset").clicked() {
                        action = Some("reset");
                    }
                    if ui.button("Snapshot hash").clicked() {
                        action = Some("hash");
                    }
                });
                ui.label(
                    "Plane bodies draw as a finite quad on the surface (display window, \
                     not a physical extent).",
                );
            });
        if !open {
            self.rigid_dialog = false;
            self.rigid_running = false;
        }
        match action {
            Some("run_pause") => self.rigid_running = !self.rigid_running,
            Some("step") => {
                self.rigid_running = false;
                if let Some(live) = &mut self.rigid_live {
                    if let Err(e) = live.step() {
                        self.logs.push(format!("Rigid step failed: {e}"));
                    }
                }
                self.refresh_rigid_snapshot(false);
            }
            Some("step_back") => {
                self.rigid_running = false;
                if let Some(live) = &mut self.rigid_live {
                    if let Err(e) = live.step_back(1) {
                        self.logs.push(format!("Rigid step-back failed: {e}"));
                    }
                }
                self.refresh_rigid_snapshot(false);
            }
            Some("reset") => {
                self.rigid_running = false;
                if let Some(live) = &mut self.rigid_live {
                    if let Err(e) = live.reset() {
                        self.logs.push(format!("Rigid reset failed: {e}"));
                    }
                }
                self.refresh_rigid_snapshot(false);
            }
            Some("hash") => {
                if let Some(live) = &self.rigid_live {
                    let snapshot = live.snapshot();
                    self.logs.push(format!(
                        "Rigid snapshot step {} hash {} ({} JSON bytes)",
                        snapshot.step_index,
                        snapshot.state_hash(),
                        snapshot.to_json().len()
                    ));
                }
            }
            _ => {}
        }
    }

    fn spawn_live_mode(&mut self, mode: LiveSimMode, start_running: bool) {
        // Live mode and a saved run are two modes of one view.
        // Refuse live mode while a saved run is open. Open a run
        // while live mode runs instead stops the live solver;
        // see `apply_run`.
        if self.run.is_some() {
            self.logs.push(
                "Live mode not started. A saved run is open in the 3D view."
                    .to_string(),
            );
            return;
        }
        self.stop_live_mode();
        self.live_mode = mode;
        self.live_mod = None;
        self.live_active_mode = Some(mode);
        self.live_active_mod = None;
        self.live_monitors.clear();
        self.live_latest_frame = None;
        self.live_frame_needs_camera = true;
        self.live_running = start_running;
        // A loaded mod that overrides this builtin slot is what the slot
        // answers: the builtin mode runs the mod, and unloading the mod
        // brings the first-party stepper back (the frame handler respawns
        // when `live_active_mod` stops resolving).
        if let Some(address) = self.extensions.edited_live_stepper(mode.slot_id()) {
            self.start_dynamic_live(address, Some(mode), start_running);
            return;
        }
        match mode {
            LiveSimMode::Poiseuille => {
                self.live_dt_s = 0.001;
                let stepper = PoiseuilleLiveStepper::new(8, 21, 4, 1.0, self.live_body_fx, 0.001);
                self.live_handle = Some(LiveHandle::spawn(stepper, start_running));
            }
            LiveSimMode::CylinderLbm => {
                self.live_dt_s = 0.01;
                match CylinderLiveStepper::new(256, 128, 1, 100.0, self.live_inlet_u, 40, 0.01) {
                    Ok(stepper) => {
                        self.live_handle = Some(LiveHandle::spawn(stepper, start_running));
                    }
                    Err(e) => {
                        self.logs.push(format!("Failed to start live Cylinder LBM: {e}"));
                        self.live_running = false;
                    }
                }
            }
            LiveSimMode::UvlmWing => {
                self.live_dt_s = 0.02;
                match UvlmWingStepper::new(6.0, 1.0, 10, 4, self.live_aoa_deg, 20.0, 0.02) {
                    Ok(stepper) => {
                        self.live_handle = Some(LiveHandle::spawn(stepper, start_running));
                    }
                    Err(e) => {
                        self.logs.push(format!("Failed to start live UVLM wing: {e}"));
                        self.live_running = false;
                    }
                }
            }
            LiveSimMode::NewmarkCantilever => {
                self.live_dt_s = 0.001;
                match NewmarkCantileverStepper::new(
                    1.0,
                    0.05,
                    0.1,
                    200.0e9,
                    0.29,
                    7850.0,
                    self.live_tip_load_n,
                    10,
                    0.15,
                    0.001,
                ) {
                    Ok(stepper) => {
                        self.live_handle = Some(LiveHandle::spawn(stepper, start_running));
                    }
                    Err(e) => {
                        self.logs.push(format!("Failed to start live Cantilever: {e}"));
                        self.live_running = false;
                    }
                }
            }
        }
        if let Some(h) = &self.live_handle {
            let _ = h.send(LiveCommand::SetSpeed(self.live_speed));
        }
    }
}

impl eframe::App for BlackbirdApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let t0 = Instant::now();
        // The scene clock, not the wall clock: advancing it every frame is what
        // moves the cloud shadow, so a weather block with cloud in it is not a
        // still photograph. The scene has no wind field of its own - the drift
        // speed is the lighting block's `cloud_advection_m_s`, and a stated zero
        // means the shadow really is still.
        if self.lighting.cloud_cover > 0.0 {
            self.lighting.time_s += (self.last_frame_ms / 1000.0).min(0.1);
            // ...and the clock only advances when a frame is drawn. egui redraws
            // on input, so without this the weather advanced exactly as often as
            // the user moved the mouse: the deck and its shadow sat still between
            // clicks, which is the same defect as animating a still frame. The
            // interval is deliberately coarse - a pattern 400 m wide drifting at
            // 10 m/s completes a cycle in 40 s, so 16 fps of weather is far more
            // than the motion needs and leaves the GPU most of its time.
            ui.ctx().request_repaint_after(Duration::from_millis(WEATHER_FRAME_MS));
        }
        let ctx = ui.ctx().clone();
        if let Some(text) = self.pending_clipboard.take() {
            ctx.copy_text(text);
        }

        // Apply any theme / density / UI-scale change requested since last frame.
        if self.design_dirty {
            self.design.apply(&ctx);
            self.design_dirty = false;
        }

        // Autosave tick (P1-2): journal the dirty scene, debounced.
        // Skipped while a startup recovery decision is pending so the
        // previous session's journal is never overwritten undecided.
        if self.autosave_recovery.is_none() {
            let dirty = self.edit_history.is_dirty(&self.demo_scene);
            // Building the project clones the scene; only pay it when
            // dirty (the journal itself dedupes/debounces writes).
            if dirty {
                let project = self.current_project();
                match self.autosave.tick(&project, true, Instant::now()) {
                    Ok(AutosaveOutcome::Written) => {
                        self.logs.push(format!(
                            "Autosaved unsaved scene to {}",
                            self.autosave.path().display()
                        ));
                        ctx.request_repaint_after(
                            blackbird_ui::autosave::AUTOSAVE_INTERVAL,
                        );
                    }
                    Ok(_) => {}
                    Err(e) => self.logs.push(e),
                }
            } else if self.autosave.wrote_this_session() {
                // Reverted to clean: drop our stale journal.
                if let Err(e) = self.autosave.clear() {
                    self.logs.push(e);
                }
            }
        }

        // Unsaved-changes close prompt: intercept the OS close request
        // while the scene or CAD document is dirty.
        if ctx.input(|i| i.viewport().close_requested())
            && !self.allow_close
            && (self.edit_history.is_dirty(&self.demo_scene) || self.cad_panel.is_dirty)
        {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.close_prompt = true;
        }
        if self.close_prompt {
            let scene_dirty = self.edit_history.is_dirty(&self.demo_scene);
            let cad_dirty = self.cad_panel.is_dirty;
            let mut choice: Option<&str> = None;
            egui::Window::new("Unsaved changes")
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
                .show(&ctx, |ui| {
                    if scene_dirty {
                        ui.label("The scene has unsaved changes (autosave journal kept).");
                    }
                    if cad_dirty {
                        ui.label(
                            "The CAD document has unsaved changes. CAD is not                              covered by autosave yet — save it in the CAD                              Workbench or discard it.",
                        );
                    }
                    ui.horizontal(|ui| {
                        if scene_dirty && ui.button("Save project & close").clicked() {
                            choice = Some("save");
                        }
                        if ui.button("Discard & close").clicked() {
                            choice = Some("discard");
                        }
                        if ui.button("Cancel").clicked() {
                            choice = Some("cancel");
                        }
                    });
                });
            match choice {
                Some("save") => {
                    let path = PathBuf::from(self.project_path_text.trim());
                    self.save_project_file(&path);
                    self.close_prompt = false;
                    if !self.edit_history.is_dirty(&self.demo_scene) && !self.cad_panel.is_dirty {
                        self.allow_close = true;
                        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                    }
                }
                Some("discard") => {
                    if let Err(e) = self.autosave.clear() {
                        self.logs.push(e);
                    }
                    self.close_prompt = false;
                    self.allow_close = true;
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
                Some(_) => self.close_prompt = false,
                None => {}
            }
        }

        // Startup autosave recovery offer.
        if let Some(recovery) = self.autosave_recovery.clone() {
            let mut choice: Option<&str> = None;
            egui::Window::new("Recover unsaved work?")
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
                .show(&ctx, |ui| {
                    match &recovery {
                        Ok(path) => {
                            ui.label(format!(
                                "An autosave journal from a previous session exists:\n{}",
                                path.display()
                            ));
                            ui.horizontal(|ui| {
                                if ui.button("Recover").clicked() {
                                    choice = Some("recover");
                                }
                                if ui.button("Discard").clicked() {
                                    choice = Some("discard");
                                }
                            });
                        }
                        Err(message) => {
                            ui.label(message);
                            if ui.button("Discard journal").clicked() {
                                choice = Some("discard");
                            }
                        }
                    }
                });
            match choice {
                Some("recover") => {
                    if let Ok(path) = recovery {
                        let pre_recovery_scene = self.demo_scene.clone();
                        let saved_path_text = self.project_path_text.clone();
                        self.open_project_file(&path);
                        // Recovered work is still unsaved: keep it dirty
                        // against the pre-recovery baseline and keep the
                        // journal until a manual save clears it.
                        self.edit_history.mark_saved(&pre_recovery_scene);
                        self.project_path_text = saved_path_text;
                    }
                    self.autosave_recovery = None;
                }
                Some(_) => {
                    if let Err(e) = self.autosave.clear() {
                        self.logs.push(e);
                    }
                    self.autosave_recovery = None;
                }
                None => {}
            }
        }

        // Global shortcuts (keyboard-safe: suppressed when typing in a text field,
        // except palette toggle/escape which work from anywhere).
        {
            let wants_kb = ui.ctx().egui_wants_keyboard_input();
            let mut shortcut_action: Option<ActionId> = None;
            ui.input(|i| {
                if (i.modifiers.command && i.key_pressed(egui::Key::K))
                    || i.key_pressed(egui::Key::F3)
                {
                    shortcut_action = Some(ActionId::CommandPalette);
                } else if i.key_pressed(egui::Key::Escape) && self.palette.open {
                    self.palette.close();
                } else if i.modifiers.command && !wants_kb && i.key_pressed(egui::Key::N) {
                    shortcut_action = Some(ActionId::NewAirfoilScene);
                } else if i.modifiers.command && !wants_kb && i.key_pressed(egui::Key::O) {
                    shortcut_action = Some(ActionId::OpenProject);
                } else if i.modifiers.command && !wants_kb && i.key_pressed(egui::Key::S) {
                    shortcut_action = Some(ActionId::SaveProject);
                } else if i.modifiers.command && !wants_kb && i.key_pressed(egui::Key::Enter) {
                    shortcut_action = Some(ActionId::SolveCurrentScene);
                } else if i.modifiers.command
                    && i.modifiers.shift
                    && i.key_pressed(egui::Key::T)
                {
                    shortcut_action = Some(ActionId::ToggleTheme);
                } else if i.modifiers.command
                    && (i.key_pressed(egui::Key::Equals) || i.key_pressed(egui::Key::Plus))
                {
                    shortcut_action = Some(ActionId::ZoomIn);
                } else if i.modifiers.command && i.key_pressed(egui::Key::Minus) {
                    shortcut_action = Some(ActionId::ZoomOut);
                } else if i.modifiers.command && i.key_pressed(egui::Key::Num0) {
                    shortcut_action = Some(ActionId::ZoomReset);
                } else if i.modifiers.command && i.key_pressed(egui::Key::B) {
                    shortcut_action = Some(ActionId::ToggleOutliner);
                } else if i.modifiers.command && i.key_pressed(egui::Key::I) {
                    shortcut_action = Some(ActionId::ToggleInspector);
                } else if i.modifiers.command && i.key_pressed(egui::Key::J) {
                    shortcut_action = Some(ActionId::ToggleConsole);
                } else if !self.palette.open && !wants_kb {
                    if i.key_pressed(egui::Key::G) {
                        shortcut_action = Some(ActionId::ToggleGrid);
                    } else if i.key_pressed(egui::Key::W) {
                        shortcut_action = Some(ActionId::ToggleWireframe);
                    }
                }
            });
            if let Some(a) = shortcut_action {
                self.dispatch_action(a);
                if self.design_dirty {
                    self.design.apply(&ctx);
                    self.design_dirty = false;
                }
                ctx.request_repaint();
            }
            // Undo / redo: Ctrl+Z, Ctrl+Shift+Z, Ctrl+Y (not while typing).
            let edit_shortcut = if wants_kb {
                None
            } else {
                ui.input(|i| {
                    if i.modifiers.command && i.key_pressed(egui::Key::Z) {
                        Some(if i.modifiers.shift { "redo" } else { "undo" })
                    } else if i.modifiers.command && i.key_pressed(egui::Key::Y) {
                        Some("redo")
                    } else {
                        None
                    }
                })
            };
            if let Some(kind) = edit_shortcut {
                if kind == "undo" {
                    self.undo_edit();
                } else {
                    self.redo_edit();
                }
                ctx.request_repaint();
            }
        }
        let t = self.design.tokens();
        let density = self.design.density;

        // Top cascading menu bar (File, Edit, View, Model, Mesh, Solve, Results, Tools, Help).
        let mut menu_action: Option<ActionId> = None;
        let mut open_bracket_results = false;
        egui::Panel::top("menu_bar")
            .frame(
                egui::Frame::new()
                    .fill(t.bg_chrome)
                    .inner_margin(egui::Margin::symmetric(8, 3)),
            )
            .show_separator_line(false)
            .show(ui, |ui| {
                ui.painter().hline(
                    ui.max_rect().x_range(),
                    ui.max_rect().bottom(),
                    egui::Stroke::new(1.0, t.border),
                );
                egui::MenuBar::new().ui(ui, |ui| {
                    ui.label(
                        egui::RichText::new("BLACKBIRD")
                            .strong()
                            .size(11.0)
                            .color(t.accent),
                    );
                    ui.add_space(6.0);
                    let mut item = |ui: &mut egui::Ui, label: &str, shortcut: &str, checked: Option<bool>, id: ActionId| {
                        if ui_kit::menu_item_row(ui, label, shortcut, checked, false, &t).clicked() {
                            menu_action = Some(id);
                            ui.close();
                        }
                    };
                    for cat in ActionCategory::ALL {
                        ui.menu_button(cat.label(), |ui| {
                            ui.set_min_width(235.0);
                            match cat {
                                ActionCategory::File => {
                                    item(ui, "Start Here…", "", None, ActionId::StartHere);
                                    item(ui, "New Model — Airfoil Scene", "Ctrl+N", None, ActionId::NewAirfoilScene);
                                    item(ui, "Open Project…", "Ctrl+O", None, ActionId::OpenProject);
                                    item(ui, "Save Project…", "Ctrl+S", None, ActionId::SaveProject);
                                    ui.separator();
                                    item(ui, "Versioning…", "", None, ActionId::Versioning);
                                    ui.small(if self.versioning.initialized {
                                        format!("{} branch(es), {} commit(s)", self.versioning.branches.len(), self.versioning.commits.len())
                                    } else {
                                        "No versioning store at repo root".to_string()
                                    });
                                }
                                ActionCategory::Edit => {
                                    item(ui, "Preferences…", "", None, ActionId::Preferences);
                                    ui.separator();
                                    item(ui, "Copy Diagnostics", "", None, ActionId::CopyDiagnostics);
                                }
                                ActionCategory::View => {
                                    item(ui, "Command Palette", "Ctrl+K", None, ActionId::CommandPalette);
                                    item(ui, "Frame Model", "F", None, ActionId::FrameModel);
                                    ui.separator();
                                    item(ui, "Dark (Obsidian Pro)", "", Some(self.design.kind == ThemeKind::Dark), ActionId::SetTheme(ThemeKind::Dark));
                                    item(ui, "Light (Daylight Studio)", "", Some(self.design.kind == ThemeKind::Light), ActionId::SetTheme(ThemeKind::Light));
                                    item(ui, "Toggle Theme", "Ctrl+Shift+T", None, ActionId::ToggleTheme);
                                    ui.separator();
                                    ui.menu_button("UI Scale", |ui| {
                                        ui.set_min_width(150.0);
                                        for p in UI_SCALE_PRESETS {
                                            let pct = (p * 100.0).round() as u16;
                                            let is_cur = (self.design.scale - p).abs() < 0.01;
                                            item(ui, &format!("{pct}%"), if pct == 100 { "Ctrl+0" } else { "" }, Some(is_cur), ActionId::SetScale(pct));
                                        }
                                    });
                                    item(ui, "Compact Density", "", Some(self.design.density == Density::Compact), ActionId::ToggleDensity);
                                    ui.separator();
                                    ui.menu_button("Viewport Backdrop", |ui| {
                                        ui.set_min_width(180.0);
                                        for b in BackdropKind::ALL {
                                            item(ui, b.label(), "", Some(self.backdrop == b), ActionId::SetBackdrop(b));
                                        }
                                    });
                                    item(ui, "Grid & Axes", "G", Some(self.show_grid), ActionId::ToggleGrid);
                                    item(ui, "Wireframe", "W", Some(self.show_wireframe), ActionId::ToggleWireframe);
                                    item(ui, "Flat Shading", "", Some(self.flat_shading), ActionId::ToggleFlatShading);
                                    item(ui, "Contour / Cp Shading", "", Some(self.show_contour), ActionId::ToggleContour);
                                    item(ui, "Section Clip", "", Some(self.clip_enabled), ActionId::ToggleClip);
                                    ui.separator();
                                    item(ui, "Outliner Panel", "Ctrl+B", Some(self.show_left_panel), ActionId::ToggleOutliner);
                                    item(ui, "Inspector Panel", "Ctrl+I", Some(self.show_right_panel), ActionId::ToggleInspector);
                                    item(ui, "Bottom Dock", "Ctrl+J", Some(self.show_bottom_panel), ActionId::ToggleConsole);
                                    ui.separator();
                                    item(ui, "Reset Layout", "", None, ActionId::ResetLayout);
                                }
                                ActionCategory::Model => {
                                    item(ui, "Materials Library…", "", None, ActionId::MaterialsLibrary);
                                    item(ui, "CAD/CAE Bracket Workbench…", "", None, ActionId::CadBracketWorkbench);
                                    item(ui, "Workbench Studio…", "", None, ActionId::WorkbenchStudio);
                                }
                                ActionCategory::Mesh => {
                                    item(ui, "Named Selections…", "", None, ActionId::NamedSelections);
                                    item(ui, "Test Selection…", "", None, ActionId::TestSelection);
                                }
                                ActionCategory::Solve => {
                                    item(ui, "Solve Current Scene", "Ctrl+Enter", None, ActionId::SolveCurrentScene);
                                    item(ui, "Run Demo Suite", "", None, ActionId::RunDemoSuite);
                                    item(ui, "Rigid Bodies (Live)…", "", None, ActionId::RigidBodies);
                                    ui.separator();
                                    item(ui, "Remote Jobs…", "", None, ActionId::RemoteJobs);
                                }
                                ActionCategory::Results => {
                                    item(ui, "Residuals Tab", "", Some(self.show_bottom_panel && self.bottom_tab == BottomTab::Residuals), ActionId::SelectBottomTab(BottomTab::Residuals));
                                    item(ui, "Cp Plot Tab", "", Some(self.show_bottom_panel && self.bottom_tab == BottomTab::CpPlot), ActionId::SelectBottomTab(BottomTab::CpPlot));
                                    item(ui, "Console Tab", "", Some(self.show_bottom_panel && self.bottom_tab == BottomTab::Console), ActionId::SelectBottomTab(BottomTab::Console));
                                    item(ui, "Agent Tab", "", Some(self.show_bottom_panel && self.bottom_tab == BottomTab::Agent), ActionId::SelectBottomTab(BottomTab::Agent));
                                    ui.separator();
                                    if ui_kit::menu_item_row(ui, "Structural Results - Bracket...", "", None, false, &t).clicked() {
                                        open_bracket_results = true;
                                        ui.close();
                                    }
                                }
                                ActionCategory::Tools => {
                                    item(ui, "Launcher — Choose Modules…", "", None, ActionId::Launcher);
                                    item(ui, "Extensions Manager…", "", None, ActionId::ExtensionsManager);
                                    ui.separator();
                                    ui.small(if self.extensions.modded() {
                                        "MODDED: override or wrap active"
                                    } else {
                                        "Core capabilities unmodified"
                                    });
                                    ui.small(format!("{} extension(s) loaded", self.extensions.loaded_count()));
                                }
                                ActionCategory::Help => {
                                    item(ui, "Start Here / First Model…", "", None, ActionId::StartHere);
                                    item(ui, "About Project Blackbird", "", None, ActionId::OpenAbout);
                                    item(ui, "Copy Diagnostics", "", None, ActionId::CopyDiagnostics);
                                }
                            }
                        });
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if self.extensions.modded() {
                            ui_kit::status_badge(ui, blackbird_ext_abi::MODDED_MARKER, BadgeTone::Modded, &t);
                        }
                        if ui_kit::ghost_icon_button(ui, icons::PALETTE, self.palette.open, "Command Palette (Ctrl+K)", &t, Density::Compact).clicked() {
                            menu_action = Some(ActionId::CommandPalette);
                        }
                    });
                });
            });
        if let Some(a) = menu_action {
            self.dispatch_action(a);
        }
        if open_bracket_results {
            self.bracket_results.open = true;
        }

        // Workspace tab bar + quick viewport/appearance controls.
        let mut bar_action: Option<ActionId> = None;
        egui::Panel::top("workspace_bar")
            .frame(
                egui::Frame::new()
                    .fill(t.bg_panel)
                    .inner_margin(egui::Margin::symmetric(8, 4)),
            )
            .show_separator_line(false)
            .show(ui, |ui| {
                ui.painter().hline(
                    ui.max_rect().x_range(),
                    ui.max_rect().bottom(),
                    egui::Stroke::new(1.0, t.border),
                );
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 3.0;
                    for w in Workspace::ALL {
                        let active = self.workspace == w;
                        if ui_kit::segmented_tab(ui, w.label(), active, w.hint(), &t, density).clicked() {
                            bar_action = Some(ActionId::SwitchWorkspace(w));
                        }
                    }
                    ui.add_space(6.0);
                    ui.separator();
                    ui.add_space(4.0);
                    if ui_kit::ghost_icon_button(ui, icons::FRAME, false, "Frame Model (F)", &t, density).clicked() {
                        bar_action = Some(ActionId::FrameModel);
                    }
                    if ui_kit::ghost_icon_button(ui, icons::WIREFRAME, self.show_wireframe, "Toggle Wireframe (W)", &t, density).clicked() {
                        bar_action = Some(ActionId::ToggleWireframe);
                    }
                    if ui_kit::ghost_icon_button(ui, icons::CONTOUR, self.show_contour, "Toggle Contour / Cp", &t, density).clicked() {
                        bar_action = Some(ActionId::ToggleContour);
                    }
                    if ui_kit::ghost_icon_button(ui, icons::SECTION, self.clip_enabled, "Toggle Section Clip", &t, density).clicked() {
                        bar_action = Some(ActionId::ToggleClip);
                    }

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        // Search / Command Palette CTA
                        let search_btn = egui::Button::new(
                            egui::RichText::new(format!("{}  Search  Ctrl+K", icons::PALETTE))
                                .size(11.0)
                                .color(t.text_secondary),
                        )
                        .fill(t.bg_raised)
                        .stroke(egui::Stroke::new(1.0, t.border))
                        .corner_radius(egui::CornerRadius::same(blackbird_ui::design::Tokens::RADIUS_CONTROL))
                        .min_size(egui::vec2(0.0, density.button_height()));
                        if ui.add(search_btn).on_hover_text("Open Command Palette (Ctrl+K / F3)").clicked() {
                            bar_action = Some(ActionId::CommandPalette);
                        }
                        ui.separator();
                        // Panel toggles
                        if ui_kit::ghost_icon_button(ui, icons::PANEL_RIGHT, self.show_right_panel, "Toggle Inspector (Ctrl+I)", &t, density).clicked() {
                            bar_action = Some(ActionId::ToggleInspector);
                        }
                        if ui_kit::ghost_icon_button(ui, icons::PANEL_BOTTOM, self.show_bottom_panel, "Toggle Bottom Dock (Ctrl+J)", &t, density).clicked() {
                            bar_action = Some(ActionId::ToggleConsole);
                        }
                        if ui_kit::ghost_icon_button(ui, icons::PANEL_LEFT, self.show_left_panel, "Toggle Outliner (Ctrl+B)", &t, density).clicked() {
                            bar_action = Some(ActionId::ToggleOutliner);
                        }
                        ui.separator();
                        // Density toggle
                        if ui_kit::ghost_icon_button(
                            ui,
                            icons::DENSITY,
                            self.design.density == Density::Comfortable,
                            &format!("Density: {} (click to toggle)", self.design.density.label()),
                            &t,
                            density,
                        )
                        .clicked()
                        {
                            bar_action = Some(ActionId::ToggleDensity);
                        }
                        // Dark/Light toggle
                        let theme_glyph = if self.design.kind == ThemeKind::Dark {
                            icons::SUN
                        } else {
                            icons::MOON
                        };
                        if ui_kit::ghost_icon_button(
                            ui,
                            theme_glyph,
                            false,
                            "Toggle Dark / Light Theme (Ctrl+Shift+T)",
                            &t,
                            density,
                        )
                        .clicked()
                        {
                            bar_action = Some(ActionId::ToggleTheme);
                        }
                        // UI Scale stepper + dropdown
                        if ui_kit::ghost_icon_button(ui, icons::PLUS, false, "Zoom UI In (Ctrl+=)", &t, density).clicked() {
                            bar_action = Some(ActionId::ZoomIn);
                        }
                        let cur_scale_label = format_ui_scale(self.design.scale);
                        egui::ComboBox::from_id_salt("toolbar_ui_scale")
                            .width(56.0)
                            .selected_text(egui::RichText::new(cur_scale_label).monospace().size(11.0))
                            .show_ui(ui, |ui| {
                                for p in UI_SCALE_PRESETS {
                                    let pct = (p * 100.0).round() as u16;
                                    let is_cur = (self.design.scale - p).abs() < 0.01;
                                    if ui.selectable_label(is_cur, format!("{pct}%")).clicked() {
                                        bar_action = Some(ActionId::SetScale(pct));
                                    }
                                }
                            });
                        if ui_kit::ghost_icon_button(ui, icons::MINUS, false, "Zoom UI Out (Ctrl+-)", &t, density).clicked() {
                            bar_action = Some(ActionId::ZoomOut);
                        }
                    });
                });
            });
        if let Some(a) = bar_action {
            self.dispatch_action(a);
            if self.design_dirty {
                self.design.apply(&ctx);
                self.design_dirty = false;
            }
        }
        // Modal Command Palette (`Ctrl+K` / `F3`).
        if self.palette.open {
            self.show_command_palette(ui);
        }
        if self.about_dialog {
            self.show_about_window(ui);
        }
        if self.start_dialog {
            self.show_start_window(ui);
        }

        // The toolbar (`workspace_bar`) click is dispatched just above,
        // through the same `dispatch_action` path as menu and palette.

        // Project path dialog: a small window with a text field.
        let mut project_action: Option<(ProjectDialogMode, PathBuf)> = None;
        if let Some(mode) = self.project_dialog {
            let (title, button) = match mode {
                ProjectDialogMode::Open => ("Open Project", "Open"),
                ProjectDialogMode::Save => ("Save Project", "Save"),
            };
            egui::Window::new(title)
                .frame(
                    egui::Frame::window(ui.style())
                        .fill(t.bg_elevated)
                        .stroke(egui::Stroke::new(1.0, t.border_strong))
                        .shadow(t.window_shadow()),
                )
                .show(ui, |ui| {
                ui.label("Project file (.blackbird.json):");
                ui.text_edit_singleline(&mut self.project_path_text);
                ui.horizontal(|ui| {
                    if ui.button(button).clicked() {
                        match path_from_text(&self.project_path_text, "project") {
                            Ok(p) => project_action = Some((mode, p)),
                            Err(e) => {
                                // Keep the dialog open; say why.
                                self.logs.push(e.clone());
                                self.set_status_notice(e);
                            }
                        }
                    }
                    if ui.button("Cancel").clicked() {
                        self.project_dialog = None;
                    }
                });
            });
        }
        if let Some((mode, path)) = project_action {
            self.project_dialog = None;
            match mode {
                ProjectDialogMode::Open => self.open_project_file(&path),
                ProjectDialogMode::Save => self.save_project_file(&path),
            }
        }

        // Settings window: Appearance (theme, scale, density, backdrop) + solver defaults.
        if self.settings_dialog {
            egui::Window::new("Preferences")
                .collapsible(false)
                .resizable(false)
                .frame(
                    egui::Frame::window(ui.style())
                        .fill(t.bg_elevated)
                        .stroke(egui::Stroke::new(1.0, t.border_strong))
                        .shadow(t.window_shadow()),
                )
                .show(ui, |ui| {
                    ui.set_min_width(340.0);
                    ui_kit::card(ui, &t, density, |ui| {
                        ui.label(egui::RichText::new("APPEARANCE").small().color(t.text_muted));
                        egui::ComboBox::from_label("Theme")
                            .selected_text(ThemeKind::from_pref(&self.settings_draft.theme).label())
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut self.settings_draft.theme, "dark".to_string(), "Dark (Obsidian Pro)");
                                ui.selectable_value(&mut self.settings_draft.theme, "light".to_string(), "Light (Daylight Studio)");
                            });
                        egui::ComboBox::from_label("UI Scale")
                            .selected_text(format_ui_scale(self.settings_draft.ui_scale))
                            .show_ui(ui, |ui| {
                                for p in UI_SCALE_PRESETS {
                                    ui.selectable_value(
                                        &mut self.settings_draft.ui_scale,
                                        p,
                                        format_ui_scale(p),
                                    );
                                }
                            });
                        egui::ComboBox::from_label("Density")
                            .selected_text(Density::from_pref(&self.settings_draft.density).label())
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut self.settings_draft.density, "compact".to_string(), "Compact");
                                ui.selectable_value(&mut self.settings_draft.density, "comfortable".to_string(), "Comfortable");
                            });
                        egui::ComboBox::from_label("Viewport Backdrop")
                            .selected_text(BackdropKind::from_pref(&self.settings_draft.viewport_backdrop).label())
                            .show_ui(ui, |ui| {
                                for b in BackdropKind::ALL {
                                    ui.selectable_value(
                                        &mut self.settings_draft.viewport_backdrop,
                                        b.as_pref().to_string(),
                                        b.label(),
                                    );
                                }
                            });
                    });
                    ui.add_space(6.0);
                    ui_kit::card(ui, &t, density, |ui| {
                        ui.label(egui::RichText::new("DEFAULTS").small().color(t.text_muted));
                        egui::ComboBox::from_label("Units")
                            .selected_text(match self.settings_draft.units {
                                Units::Si => "si",
                                Units::Imperial => "imperial",
                            })
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut self.settings_draft.units, Units::Si, "si");
                                ui.selectable_value(&mut self.settings_draft.units, Units::Imperial, "imperial");
                            });
                        egui::ComboBox::from_label("Default colormap")
                            .selected_text(self.settings_draft.default_colormap.clone())
                            .show_ui(ui, |ui| {
                                for name in ["viridis", "turbo", "blue_white_red"] {
                                    ui.selectable_value(
                                        &mut self.settings_draft.default_colormap,
                                        name.to_string(),
                                        name,
                                    );
                                }
                            });
                        egui::ComboBox::from_label("Default live mode")
                            .selected_text(self.settings_draft.default_live_mode.clone())
                            .show_ui(ui, |ui| {
                                for name in ["poiseuille", "cylinder", "uvlm", "newmark", "none"] {
                                    ui.selectable_value(
                                        &mut self.settings_draft.default_live_mode,
                                        name.to_string(),
                                        name,
                                    );
                                }
                            });
                        ui.label("Default project directory (empty = current directory):");
                        let mut project_dir = self
                            .settings_draft
                            .default_project_dir
                            .clone()
                            .unwrap_or_default();
                        if ui.text_edit_singleline(&mut project_dir).changed() {
                            self.settings_draft.default_project_dir = if project_dir.trim().is_empty() {
                                None
                            } else {
                                Some(project_dir.trim().to_string())
                            };
                        }
                        egui::ComboBox::from_label("Log verbosity")
                            .selected_text(self.settings_draft.log_verbosity.clone())
                            .show_ui(ui, |ui| {
                                for name in ["error", "warn", "info", "debug", "trace"] {
                                    ui.selectable_value(
                                        &mut self.settings_draft.log_verbosity,
                                        name.to_string(),
                                        name,
                                    );
                                }
                            });
                    });
                    ui.add_space(8.0);
                    ui.horizontal(|ui| {
                        if ui_kit::primary_button(ui, "Save", &t, density).clicked() {
                            self.preferences = self.settings_draft.clone();
                            self.design = DesignTheme::from_prefs(
                                &self.preferences.theme,
                                &self.preferences.density,
                                self.preferences.ui_scale,
                            );
                            self.design.apply(&ctx);
                            self.backdrop = BackdropKind::from_pref(&self.preferences.viewport_backdrop);
                            let saved = match self.preferences.save_to(&self.preferences_path) {
                                Ok(()) => {
                                    self.logs.push("Saved preferences.".to_string());
                                    self.set_status_notice("Preferences saved".to_string());
                                    true
                                }
                                Err(e) => {
                                    self.logs.push(format!(
                                        "Could not save preferences: {e}; changes apply to this session only."
                                    ));
                                    self.set_status_notice(
                                        "Preferences not saved — this session only".to_string(),
                                    );
                                    false
                                }
                            };
                            if let Some(cm) = colormap_from_project_str(&self.preferences.default_colormap) {
                                self.colormap = cm;
                            }
                            if let Some(mode) = live_mode_from_project_str(&self.preferences.default_live_mode) {
                                self.live_mode = mode;
                            }
                            // Keep the dialog open on a failed save so the
                            // failure is seen, not closed over.
                            if saved {
                                self.settings_dialog = false;
                            }
                        }
                        if ui_kit::secondary_button(ui, "Reset to Defaults", &t, density).clicked() {
                            self.settings_draft = Preferences::default();
                        }
                        if ui_kit::secondary_button(ui, "Cancel", &t, density).clicked() {
                            self.settings_dialog = false;
                        }
                    });
                });
        }

        // Materials library window (F4): built-in materials with
        // strength, weakness, and appearance. Display only.
        if self.materials_dialog {
            self.show_materials_window(ui);
        }

        // Named Selections window (F12): read-only list of the loaded
        // scene's selections. Display only.
        if self.selections_dialog {
            self.show_named_selections_window(ui);
        }

        // Tests window (F3): test-selection tabs + worker-thread runner.
        if self.tests_dialog {
            self.show_tests_window(ui);
        }

        // Phase P8 Workbench Studio window.
        if self.workbench_dialog {
            blackbird_ui::workbench::show_workbench_window(
                &ctx,
                &mut self.workbench_dialog,
                &mut self.workbench_state,
            );
        }
        if self.cad_panel_dialog {
            self.cad_panel.show(&ctx, &mut self.cad_panel_dialog, &t, density);
        }
        self.bracket_results.show_window(&ctx);
        if let Some((pos, tris, scalars, label)) = self.workbench_state.pending_snapshot.take() {
            self.snapshot_version += 1;
            let (snap, range) = build_triangle_mesh_snapshot(
                self.snapshot_version,
                &pos,
                &tris,
                scalars.as_deref(),
                &label,
                self.colormap.clone(),
            );
            {
            let (lo, hi) = snap.framing_bounds();
            self.camera.frame_bounds(lo, hi);
        }
            self.adopt_snapshot(Arc::new(snap));
            self.scalar_range = range;
            self.geometry_is_demo = false;
            ctx.request_repaint();
        }

        // Rigid live tier (R9): advance on frame time while
        // running; the stepper owns all simulation logic.
        if self.rigid_dialog && self.rigid_running {
            if let Some(live) = &mut self.rigid_live {
                let frame_dt = (self.last_frame_ms as f64 / 1000.0).clamp(0.0, 0.1);
                match live.advance(frame_dt) {
                    Ok(_) => self.refresh_rigid_snapshot(false),
                    Err(e) => {
                        self.rigid_running = false;
                        self.logs.push(format!("Rigid live advance failed: {e}"));
                    }
                }
            }
            ctx.request_repaint();
        }
        if self.rigid_dialog {
            self.show_rigid_window(ui);
        }

        // Extensions Manager (Mods.md §3.5): lifecycle, override stacks,
        // declarative `UiSpec` panels and the 3D overlay host. The window holds
        // no simulation logic; it drives `blackbird-ext-host`'s public API.
        if self.extensions_dialog {
            self.extensions.show(&ctx, &mut self.extensions_dialog);
        }
        if self.launcher_dialog {
            if let Some(notice) = self.launcher_panel.show(&ctx, &mut self.launcher_dialog, &t) {
                self.set_status_notice(notice);
            }
        }
        // Recompose the viewport when the overlay set changed. A manager with
        // no overlays restores the base snapshot exactly, so unloading a mod
        // that drew something leaves the scene as it was.
        if self.sync_overlay_snapshot() {
            ctx.request_repaint();
        }

        // Versioning panel (backed by `blackbird-vcs`): branches, commit log
        // with branch labels and MODDED flags, field diff, merge conflicts.
        if self.versioning_dialog {
            self.versioning.show(&ctx, &mut self.versioning_dialog);
        }
        // Remote jobs panel (backed by `blackbird-remote`): worker health,
        // submit, progress, cancel, verified result, Colab notebook.
        if self.remote_dialog {
            self.remote.show(&ctx, &mut self.remote_dialog);
        }

        // Drain live monitor & frame channels (non-blocking, at most latest frame per repaint)
        if let Some(h) = &self.live_handle {
            let worker_error = h.last_error();
            let new_mons = h.poll_monitors();
            if !new_mons.is_empty() {
                self.live_monitors.extend(new_mons);
                if self.live_monitors.len() > 600 {
                    let drop_n = self.live_monitors.len() - 600;
                    self.live_monitors.drain(0..drop_n);
                }
            }
            if let Some(f) = h.poll_latest_frame() {
                // No saved run can be open here: `spawn_live_mode`
                // refuses to start while one is open, and opening a
                // run stops the live solver. So a live frame always
                // owns the 3D view while it runs.
                self.snapshot_version += 1;
                let (snap, range) = build_live_snapshot(
                    self.snapshot_version,
                    &f,
                    self.colormap.clone(),
                    self.displacement_exaggeration,
                );
                if self.live_frame_needs_camera {
                    {
            let (lo, hi) = snap.framing_bounds();
            self.camera.frame_bounds(lo, hi);
        }
                    self.live_frame_needs_camera = false;
                }
                self.adopt_snapshot(Arc::new(snap));
                self.scalar_range = range;
                self.live_latest_frame = Some(f);
            }
            if let Some(err) = worker_error {
                if self.live_error_shown.as_deref() != Some(err.as_str()) {
                    self.logs.push(format!("Live mode: {err}"));
                    self.live_error_shown = Some(err);
                }
            }
            if self.live_running {
                ctx.request_repaint();
            }
        }

        // Poll every heavy owner every frame, dialog open or closed
        // (PR-36b poll-while-closed): slots free and queued jobs
        // promote without reopening a window.
        self.cad_panel.poll_active_job();
        self.workbench_state.poll_job();
        self.extensions.poll_build();
        self.poll_solve();
        self.poll_demo();
        self.poll_tests();
        if self.job_registry.running_count() > 0 || self.job_registry.queued_count() > 0 {
            ctx.request_repaint();
        }

        // 1. Fixed bottom status bar (24px) — always visible so chrome stays grounded.
        egui::Panel::bottom("status_bar")
            .exact_size(24.0)
            .show_separator_line(false)
            .frame(
                egui::Frame::new()
                    .fill(t.bg_chrome)
                    .inner_margin(egui::Margin::symmetric(8, 2)),
            )
            .show(ui, |ui| {
                ui.painter().hline(
                    ui.max_rect().x_range(),
                    ui.max_rect().top(),
                    egui::Stroke::new(1.0, t.border),
                );
                let mut status_action: Option<ActionId> = None;
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 8.0;
                    let units_txt = match self.preferences.units {
                        Units::Si => "SI",
                        Units::Imperial => "IMP",
                    };
                    ui_kit::status_badge(ui, units_txt, BadgeTone::Neutral, &t);
                    if self.extensions.modded() {
                        ui_kit::status_badge(
                            ui,
                            blackbird_ext_abi::MODDED_MARKER,
                            BadgeTone::Modded,
                            &t,
                        );
                    }
                    let solver_txt = if self.live_running {
                        "LIVE"
                    } else if self.solve_state.is_active() {
                        self.solve_state.label()
                    } else if self.demo_running || self.tests_running {
                        "SOLVING"
                    } else if self.job_registry.running_count() > 0 {
                        "RUNNING"
                    } else if self.job_registry.queued_count() > 0 {
                        "QUEUED"
                    } else {
                        "IDLE"
                    };
                    let solver_tone = if self.live_running
                        || self.demo_running
                        || self.tests_running
                        || self.solve_state.is_active()
                        || self.job_registry.running_count() > 0
                        || self.job_registry.queued_count() > 0
                    {
                        BadgeTone::Accent
                    } else {
                        BadgeTone::Neutral
                    };
                    ui_kit::status_badge(ui, solver_txt, solver_tone, &t);
                    let body_txt = if let Some(sel) = &self.selected_body {
                        format!("Sel: {sel}")
                    } else {
                        format!("Bodies: {}", self.snapshot.bodies.len().max(1))
                    };
                    ui.label(
                        egui::RichText::new(body_txt)
                            .small()
                            .color(t.text_secondary),
                    );
                    if let Some((msg, exp)) = &self.status_notice {
                        if Instant::now() < *exp {
                            ui.separator();
                            ui.label(
                                egui::RichText::new(msg)
                                    .small()
                                    .color(t.accent),
                            );
                        } else {
                            self.status_notice = None;
                        }
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 6.0;
                        if ui
                            .add(
                                egui::Button::new(
                                    egui::RichText::new("Copy Diag")
                                        .small()
                                        .color(t.text_secondary),
                                )
                                .frame(false),
                            )
                            .on_hover_text("Log & copy session diagnostics summary")
                            .clicked()
                        {
                            status_action = Some(ActionId::CopyDiagnostics);
                        }
                        ui.separator();
                        if ui
                            .add(
                                egui::Button::new(
                                    egui::RichText::new(self.design.kind.label())
                                        .small()
                                        .color(t.text_secondary),
                                )
                                .frame(false),
                            )
                            .on_hover_text("Click to toggle Dark / Light theme (Ctrl+Shift+T)")
                            .clicked()
                        {
                            status_action = Some(ActionId::ToggleTheme);
                        }
                        ui.label(
                            egui::RichText::new(format_ui_scale(self.design.scale))
                                .monospace()
                                .size(10.5)
                                .color(t.text_secondary),
                        );
                        ui.separator();
                        let fps = if self.last_frame_ms > 0.01 {
                            (1000.0 / self.last_frame_ms).min(999.0)
                        } else {
                            0.0
                        };
                        ui.label(
                            egui::RichText::new(format!(
                                "{:.1} ms ({:.0} fps) · {:.2}x",
                                self.last_frame_ms, fps, self.render_scale
                            ))
                            .monospace()
                            .size(10.5)
                            .color(t.text_muted),
                        );
                    });
                });
                if let Some(a) = status_action {
                    self.dispatch_action(a);
                }
            });

        // 2. Resizable Left Outliner Panel (Ctrl+B): model tree, live controls, case/run.
        if self.show_left_panel {
            egui::Panel::left("outliner_panel")
                .resizable(true)
                .min_size(180.0)
                .max_size(460.0)
                .default_size(self.preferences.left_panel_width.clamp(180.0, 460.0))
                .show_separator_line(false)
                .frame(
                    egui::Frame::new()
                        .fill(t.bg_panel)
                        .inner_margin(egui::Margin::symmetric(8, 8)),
                )
                .show(ui, |ui| {
                    ui.painter().vline(
                        ui.max_rect().right(),
                        ui.max_rect().y_range(),
                        egui::Stroke::new(1.0, t.border),
                    );
                    ui.horizontal(|ui| {
                        ui.label(
                            egui::RichText::new("OUTLINER")
                                .strong()
                                .size(10.5)
                                .color(t.text_muted),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui_kit::ghost_icon_button(
                                ui,
                                icons::CLOSE,
                                false,
                                "Hide Outliner (Ctrl+B)",
                                &t,
                                Density::Compact,
                            )
                            .clicked()
                            {
                                self.show_left_panel = false;
                                self.preferences.show_left_panel = false;
                                self.persist_preferences("Panel layout");
                            }
                        });
                    });
                    ui.add_space(4.0);
                    egui::ScrollArea::vertical()
                        .id_salt("outliner_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            // Model Tree Card (real DisplaySnapshot::bodies)
                            ui_kit::collapsible_card(ui, "card_model_tree", "Model Tree", true, &t, density, |ui| {
                                if self.snapshot.bodies.is_empty() {
                                    // Honest empty state: no fake body row.
                                    ui.label(
                                        egui::RichText::new("No bodies in scene")
                                            .size(12.0)
                                            .color(t.text_muted),
                                    );
                                } else {
                                    for body in &self.snapshot.bodies {
                                        let is_sel = self.selected_body.as_deref() == Some(body.name.as_str());
                                        let row_resp = ui.horizontal(|ui| {
                                            // Body glyph, not an eye: this row
                                            // selects, it does not toggle
                                            // visibility.
                                            ui.label(
                                                egui::RichText::new(icons::BODY)
                                                    .color(if is_sel { t.accent } else { t.text_muted })
                                                    .size(11.0),
                                            );
                                            let btn = egui::Button::new(
                                                egui::RichText::new(&body.name)
                                                    .color(if is_sel { t.text_primary } else { t.text_secondary })
                                                    .size(12.0),
                                            )
                                            .fill(if is_sel { t.accent_soft } else { egui::Color32::TRANSPARENT })
                                            .stroke(if is_sel {
                                                egui::Stroke::new(1.0, t.accent)
                                            } else {
                                                egui::Stroke::NONE
                                            })
                                            .corner_radius(egui::CornerRadius::same(blackbird_ui::design::Tokens::RADIUS_CONTROL));
                                            ui.add(btn)
                                        }).inner;
                                        if row_resp.clicked() {
                                            self.selected_body = Some(body.name.clone());
                                        }
                                    }
                                }
                                ui.add_space(2.0);
                                ui.add(
                                    egui::Label::new(
                                        egui::RichText::new(&self.tier_banner_text)
                                            .small()
                                            .color(t.text_secondary),
                                    )
                                    .wrap(),
                                );
                                if self.extensions.modded() {
                                    ui.add_space(2.0);
                                    ui_kit::status_badge(
                                        ui,
                                        blackbird_ext_abi::MODDED_MARKER,
                                        BadgeTone::Modded,
                                        &t,
                                    );
                                    ui.small(format!(
                                        "{} extension(s) active",
                                        self.extensions.loaded_count()
                                    ));
                                }
                            });
                            ui.add_space(6.0);

                            // Live Simulation Card
                            ui_kit::collapsible_card(ui, "card_live_sim", "Live Simulation", true, &t, density, |ui| {
                                let selected_label = match &self.live_mod {
                                    Some(m) => m.label.clone(),
                                    None => self.live_mode.label().to_string(),
                                };
                                egui::ComboBox::from_id_salt("live_mode_combo")
                                    .width((ui.available_width() - 4.0).max(120.0))
                                    .selected_text(selected_label)
                                    .show_ui(ui, |ui| {
                                        if self.extensions_probe.is_none() {
                                            self.extensions.ensure_booted();
                                        }
                                        let mod_choices = self.extensions.live_steppers().to_vec();
                                        for mode in [
                                            LiveSimMode::UvlmWing,
                                            LiveSimMode::CylinderLbm,
                                            LiveSimMode::NewmarkCantilever,
                                            LiveSimMode::Poiseuille,
                                        ] {
                                            let selected = self.live_mod.is_none() && self.live_mode == mode;
                                            if ui.selectable_label(selected, mode.label()).clicked() {
                                                self.live_mode = mode;
                                                self.live_mod = None;
                                            }
                                        }
                                        for choice in mod_choices {
                                            let selected = self
                                                .live_mod
                                                .as_ref()
                                                .map(|m| m.address == choice.address)
                                                .unwrap_or(false);
                                            let label = format!(
                                                "Mod: {} ({})",
                                                choice.ext_id,
                                                choice.address.rsplit(':').next().unwrap_or(&choice.address)
                                            );
                                            if ui.selectable_label(selected, &label).clicked() {
                                                self.live_mod = Some(LiveModMode {
                                                    address: choice.address.clone(),
                                                    label,
                                                });
                                            }
                                        }
                                    });
                                if let Some(start_running) = self.reconcile_live_selection(self.live_handle.is_some()) {
                                    self.spawn_live_selection(start_running);
                                    ctx.request_repaint();
                                }
                                ui.add_space(4.0);
                                ui.horizontal_wrapped(|ui| {
                                    if self.live_handle.is_none() {
                                        let resp = ui_kit::primary_button(ui, "Start Live", &t, density);
                                        if self.mode_probe.is_some() {
                                            self.probe_rects.start_live = Some(resp.rect);
                                        }
                                        if resp.clicked() {
                                            self.spawn_live_selection(true);
                                            ctx.request_repaint();
                                        }
                                    }
                                    if let Some(h) = &self.live_handle {
                                        let toggle_lbl = if self.live_running { "Pause" } else { "Run" };
                                        let clicked = if self.live_running {
                                            ui_kit::danger_button(ui, toggle_lbl, &t, density).clicked()
                                        } else {
                                            ui_kit::primary_button(ui, toggle_lbl, &t, density).clicked()
                                        };
                                        if clicked {
                                            self.live_running = !self.live_running;
                                            let _ = h.send(if self.live_running { LiveCommand::Run } else { LiveCommand::Pause });
                                            ctx.request_repaint();
                                        }
                                        if ui_kit::secondary_button(ui, "Step", &t, density).clicked() {
                                            self.live_running = false;
                                            let _ = h.send(LiveCommand::StepOnce);
                                            ctx.request_repaint();
                                        }
                                        if ui_kit::secondary_button(ui, "Reset", &t, density).clicked() {
                                            self.spawn_live_selection(self.live_running);
                                            ctx.request_repaint();
                                        }
                                    }
                                });
                                if let Some(h) = &self.live_handle {
                                    ui.add_space(4.0);
                                    let mut spd = self.live_speed;
                                    if ui_kit::property_slider(ui, "Speed", &mut spd, 0.1..=4.0, "x", &t).changed() {
                                        self.live_speed = spd;
                                        let _ = h.send(LiveCommand::SetSpeed(spd));
                                    }
                                    if self.live_mod.is_some() {
                                        let mut aoa = self.live_aoa_deg;
                                        if ui_kit::property_slider(ui, "Mod AoA", &mut aoa, -6.0..=14.0, "°", &t).changed() {
                                            self.live_aoa_deg = aoa;
                                            let _ = h.send(LiveCommand::UpdateParam(ParameterUpdate::AoA(aoa)));
                                        }
                                    } else {
                                        match self.live_mode {
                                            LiveSimMode::Poiseuille => {
                                                let mut fx = self.live_body_fx;
                                                if ui.add(egui::Slider::new(&mut fx, 1e-6..=5e-5).logarithmic(true).text("body_fx")).changed() {
                                                    self.live_body_fx = fx;
                                                    let _ = h.send(LiveCommand::UpdateParam(ParameterUpdate::BodyForceX(fx)));
                                                }
                                            }
                                            LiveSimMode::CylinderLbm => {
                                                let mut u = self.live_inlet_u;
                                                if ui_kit::property_slider(ui, "Inlet U (lbm)", &mut u, 0.02..=0.09, "", &t).changed() {
                                                    self.live_inlet_u = u;
                                                    let _ = h.send(LiveCommand::UpdateParam(ParameterUpdate::InletSpeed(u)));
                                                }
                                            }
                                            LiveSimMode::UvlmWing => {
                                                let mut aoa = self.live_aoa_deg;
                                                if ui_kit::property_slider(ui, "AoA", &mut aoa, -6.0..=14.0, "°", &t).changed() {
                                                    self.live_aoa_deg = aoa;
                                                    let _ = h.send(LiveCommand::UpdateParam(ParameterUpdate::AoA(aoa)));
                                                }
                                                let mut gust = self.live_gust_amp;
                                                if ui_kit::property_slider(ui, "Gust", &mut gust, 0.0..=3.0, " m/s", &t).changed() {
                                                    self.live_gust_amp = gust;
                                                    let _ = h.send(LiveCommand::UpdateParam(ParameterUpdate::GustAmplitude(gust)));
                                                }
                                            }
                                            LiveSimMode::NewmarkCantilever => {
                                                let mut p = self.live_tip_load_n;
                                                if ui_kit::property_slider(ui, "Tip Load", &mut p, -3000.0..=3000.0, " N", &t).changed() {
                                                    self.live_tip_load_n = p;
                                                    let _ = h.send(LiveCommand::UpdateParam(ParameterUpdate::TipLoad(p)));
                                                }
                                            }
                                        }
                                    }
                                    if let Some(f) = &self.live_latest_frame {
                                        let dt_ms = self.live_dt_s * 1000.0;
                                        // A zero/negative wall time means the frame
                                        // timer never measured a step; say so
                                        // instead of flooring the divisor.
                                        let rt_label = live_frame_rate_label(dt_ms, f.wall_time_ms);
                                        ui.add_space(3.0);
                                        ui.label(egui::RichText::new(&f.fidelity_label).small().color(t.success));
                                        ui.monospace(format!(
                                            "step {} | t={:.3}s | {:.1}ms ({rt_label})",
                                            f.step_index, f.sim_time_s, f.wall_time_ms
                                        ));
                                    }
                                }
                            });
                            ui.add_space(6.0);

                            // Case & Run Card
                            ui_kit::collapsible_card(ui, "card_case_run", "Case & Saved Run", true, &t, density, |ui| {
                                match &self.run {
                                    Some(run) => {
                                        for line in scene_lines(run, self.matched_scene.as_ref().map(|m| &m.scene)) {
                                            ui.label(egui::RichText::new(line).small().color(t.text_secondary));
                                        }
                                        if self.geometry_is_demo {
                                            ui.label(egui::RichText::new("3D geometry is not part of this run.").small().color(t.warning));
                                        }
                                        ui.monospace(format!("Run: {}", run.source));
                                    }
                                    None => {
                                        let op = &self.demo_scene.operating_point;
                                        ui.label(
                                            egui::RichText::new(format!(
                                                "{} ({})",
                                                self.demo_scene.case_name,
                                                self.demo_scene.solver.name()
                                            ))
                                            .strong()
                                            .color(t.text_primary)
                                            .size(12.0),
                                        );
                                        ui.monospace(format!(
                                            "AoA {:.2} deg | Re {:.2e} | M {:.2}",
                                            op.angle_of_attack_deg, op.reynolds_number, op.mach
                                        ));
                                        ui.small("No saved run open");
                                    }
                                }
                                ui.add_space(4.0);
                                ui.horizontal(|ui| {
                                    let field_w = (ui.available_width() - 78.0).max(80.0);
                                    let resp = ui.add(
                                        egui::TextEdit::singleline(&mut self.run_path_text)
                                            .hint_text("path/to/run.json")
                                            .desired_width(field_w),
                                    );
                                    if self.mode_probe.is_some() {
                                        self.probe_rects.path_field = Some(resp.rect);
                                    }
                                    let open_resp = ui_kit::secondary_button(ui, "Open Run", &t, density);
                                    if self.mode_probe.is_some() {
                                        self.probe_rects.open_run = Some(open_resp.rect);
                                    }
                                    if open_resp.clicked() {
                                        match path_from_text(&self.run_path_text, "run") {
                                            Ok(p) => self.open_run_file(&p),
                                            Err(e) => {
                                                self.logs.push(e.clone());
                                                self.set_status_notice(e);
                                            }
                                        }
                                    }
                                });
                                ui.add_space(4.0);
                                ui.horizontal_wrapped(|ui| {
                                    if ui.add_enabled(!self.solve_state.is_active(), egui::Button::new(if self.solve_running { "Solving…" } else if self.solve_state == blackbird_ui::solve_panel::ShellSolveState::Queued { "Solve Queued" } else { "Solve Current Scene" }).fill(t.bg_raised)).clicked() {
                                        self.dispatch_action(ActionId::SolveCurrentScene);
                                        ctx.request_repaint();
                                    }
                                    if ui.add_enabled(self.solve_state.is_active() && self.solve_state != blackbird_ui::solve_panel::ShellSolveState::Cancelling, egui::Button::new("Cancel Solve").fill(t.bg_raised)).clicked() {
                                        self.dispatch_action(ActionId::CancelSolve);
                                    }
                                    if ui.add_enabled(!self.demo_running && self.shell_job_queued(JobKind::DemoSuite).is_none(), egui::Button::new("Run Demo Suite").fill(t.bg_raised)).clicked() {
                                        self.start_demo_suite();
                                        ctx.request_repaint();
                                    }
                                    if ui.add_enabled(self.demo_running || self.shell_job_queued(JobKind::DemoSuite).is_some(), egui::Button::new("Cancel Demo").fill(t.bg_raised)).clicked() {
                                        self.cancel_demo_suite();
                                    }
                                });
                                if self.solve_state.is_active() {
                                    ui.add(
                                        egui::ProgressBar::new(0.0)
                                            .animate(true)
                                            .text(&self.solve_status),
                                    );
                                } else if self.solve_state == blackbird_ui::solve_panel::ShellSolveState::Stale {
                                    ui.colored_label(
                                        t.warning,
                                        "STALE: scene changed during solve; numbers describe the spawn snapshot.",
                                    );
                                } else if self.solve_state == blackbird_ui::solve_panel::ShellSolveState::Failed
                                    && !self.solve_status.is_empty()
                                {
                                    ui.colored_label(t.error, &self.solve_status);
                                } else if !self.solve_status.is_empty() {
                                    ui.label(egui::RichText::new(&self.solve_status).small().color(t.text_secondary));
                                }
                                if self.demo_running || self.demo_result.is_some() {
                                    let frac = (self.demo_completed_solvers as f32 / 6.0).clamp(0.0, 1.0);
                                    ui.add(egui::ProgressBar::new(frac).text(&self.demo_status));
                                }
                            });
                        });
                });
        }

        // 3. Resizable Right Inspector Panel (Ctrl+I): Selection, Results, Display, Color Map, Color Grading.
        if self.show_right_panel {
            egui::Panel::right("inspector_panel")
                .resizable(true)
                .min_size(220.0)
                .max_size(480.0)
                .default_size(self.preferences.right_panel_width.clamp(220.0, 480.0))
                .show_separator_line(false)
                .frame(
                    egui::Frame::new()
                        .fill(t.bg_panel)
                        .inner_margin(egui::Margin::symmetric(8, 8)),
                )
                .show(ui, |ui| {
                    ui.painter().vline(
                        ui.max_rect().left(),
                        ui.max_rect().y_range(),
                        egui::Stroke::new(1.0, t.border),
                    );
                    ui.horizontal(|ui| {
                        ui.label(
                            egui::RichText::new("INSPECTOR")
                                .strong()
                                .size(10.5)
                                .color(t.text_muted),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui_kit::ghost_icon_button(
                                ui,
                                icons::CLOSE,
                                false,
                                "Hide Inspector (Ctrl+I)",
                                &t,
                                Density::Compact,
                            )
                            .clicked()
                            {
                                self.show_right_panel = false;
                                self.preferences.show_right_panel = false;
                                self.persist_preferences("Panel layout");
                            }
                        });
                    });
                    ui.add_space(4.0);
                    egui::ScrollArea::vertical()
                        .id_salt("inspector_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            // Workspace focus card: Model/Mesh/Setup share
                            // panel visibility, so each workspace leads
                            // with its own real content/actions here —
                            // switching tabs visibly changes the shell.
                            ui_kit::collapsible_card(ui, "card_workspace_focus", self.workspace.focus_card_title(), true, &t, density, |ui| {
                                match self.workspace {
                                    Workspace::Model => {
                                        ui.monospace(format!("Case: {}", self.demo_scene.case_name));
                                        if self.snapshot.bodies.is_empty() {
                                            ui.small("Section display only — no assembly bodies in this scene.");
                                        } else {
                                            ui.monospace(format!("Bodies: {}", self.snapshot.bodies.len()));
                                        }
                                        let sz = self.snapshot.bbox_max - self.snapshot.bbox_min;
                                        ui.monospace(format!("Bounds: {:.2} × {:.2} × {:.2} m", sz.x, sz.y, sz.z));
                                        ui.small("Select a body in the outliner/viewport to edit it below.");
                                        if ui_kit::secondary_button(ui, "CAD/CAE Bracket Workbench…", &t, density).clicked() {
                                            self.dispatch_action(ActionId::CadBracketWorkbench);
                                        }
                                        if ui_kit::secondary_button(ui, "Materials Library…", &t, density).clicked() {
                                            self.dispatch_action(ActionId::MaterialsLibrary);
                                        }
                                    }
                                    Workspace::Mesh => {
                                        ui.monospace(format!(
                                            "Display mesh: {} vertices, {} triangles",
                                            self.snapshot.mesh_vertices.len(),
                                            self.snapshot.mesh_indices.len() / 3
                                        ));
                                        ui.checkbox(&mut self.show_wireframe, "Wireframe (W)");
                                        match &self.demo_scene.mesh {
                                            Some(spec) => {
                                                let blackbird_core::MeshSizeField::Uniform { h_max, h_min } = spec.size_field;
                                                ui.monospace(format!("Scene Gmsh size: h_max {h_max} m, h_min {}", h_min.map(|v| format!("{v} m")).unwrap_or_else(|| "—".to_string())));
                                                ui.monospace(format!("Physical groups: {}", spec.physical_groups.len()));
                                            }
                                            None => {
                                                ui.small("This scene carries no Gmsh mesh spec. Bracket sizing/quality lives in the CAD/CAE Bracket Workbench.");
                                            }
                                        }
                                        if ui_kit::secondary_button(ui, "Named Selections…", &t, density).clicked() {
                                            self.dispatch_action(ActionId::NamedSelections);
                                        }
                                        if ui_kit::secondary_button(ui, "Test Selection…", &t, density).clicked() {
                                            self.dispatch_action(ActionId::TestSelection);
                                        }
                                        if ui_kit::secondary_button(ui, "CAD/CAE Bracket Workbench…", &t, density).clicked() {
                                            self.dispatch_action(ActionId::CadBracketWorkbench);
                                        }
                                    }
                                    Workspace::Setup => {
                                        let op = &self.demo_scene.operating_point;
                                        ui.monospace(format!("Case: {}", self.demo_scene.case_name));
                                        ui.monospace(format!("Solver: {}", self.demo_scene.solver.name()));
                                        ui.monospace(format!("alpha {:.2} deg · Re {:.3e} · Mach {:.3} · Ncrit {:.1}", op.angle_of_attack_deg, op.reynolds_number, op.mach, op.n_crit));
                                        ui.small("Operating point comes from the scene file; geometry edits are in Model → Selection.");
                                        if ui.add_enabled(!self.solve_state.is_active(), egui::Button::new("Solve Current Scene")).clicked() {
                                            self.dispatch_action(ActionId::SolveCurrentScene);
                                        }
                                        if ui_kit::secondary_button(ui, "Preferences…", &t, density).clicked() {
                                            self.dispatch_action(ActionId::Preferences);
                                        }
                                    }
                                    Workspace::Solve => {
                                        ui.small("Run control and residuals are in the bottom dock.");
                                        if ui_kit::secondary_button(ui, "Show Residuals Tab", &t, density).clicked() {
                                            self.dispatch_action(ActionId::SelectBottomTab(BottomTab::Residuals));
                                        }
                                    }
                                    Workspace::Results => {
                                        if self.shown_receipt().is_some() {
                                            ui.small("Receipt headline and gates are in Results & Gates below; Cp is in the bottom dock.");
                                        } else {
                                            ui.small("No run open yet — solve the current scene or open a saved run.");
                                        }
                                        if ui_kit::secondary_button(ui, "Show Cp Plot Tab", &t, density).clicked() {
                                            self.dispatch_action(ActionId::SelectBottomTab(BottomTab::CpPlot));
                                        }
                                    }
                                    Workspace::Agent => {
                                        ui.small("Agent session and script console are in the bottom dock.");
                                        if ui_kit::secondary_button(ui, "Show Agent Tab", &t, density).clicked() {
                                            self.dispatch_action(ActionId::SelectBottomTab(BottomTab::Agent));
                                        }
                                    }
                                }
                            });
                            ui.add_space(6.0);

                            // Results & Gates Card
                            ui_kit::collapsible_card(ui, "card_results_gates", "Results & Gates", true, &t, density, |ui| {
                                if let Some(r) = self.shown_receipt() {
                                    let h = &r.headline_coefficients;
                                    let (ref_cl, ref_cd, source) = match self.run_xfoil_ref {
                                        Some((cl, cd, s)) => (Some(cl), Some(cd), Some(s)),
                                        None => (None, None, None),
                                    };
                                    let mut cl_value = MeasuredValue::new("Cl", h.cl);
                                    if let Some(ref_cl) = ref_cl {
                                        cl_value.reference = Some(ref_cl);
                                        cl_value.reference_source = source;
                                        if ref_cl.abs() > 0.15 {
                                            cl_value.gate = Some("Cl within 3%");
                                            cl_value.passed = rel_err(h.cl, ref_cl).map(|e| e <= 0.03);
                                        } else {
                                            cl_value.gate = Some("Cl abs err <= 0.03");
                                            cl_value.passed = Some((h.cl - ref_cl).abs() <= 0.03);
                                        }
                                    }
                                    let mut cd_value = MeasuredValue::new("Cd", h.cd);
                                    cd_value.decimals = 5;
                                    if let Some(ref_cd) = ref_cd {
                                        cd_value.reference = Some(ref_cd);
                                        cd_value.reference_source = source;
                                        cd_value.gate = Some("Cd within 10%");
                                        cd_value.passed = rel_err(h.cd, ref_cd).map(|e| e <= 0.10);
                                    }
                                    let cm_value = MeasuredValue::new("Cm", h.cm);
                                    ui.monospace(cl_value.line());
                                    ui.monospace(cd_value.line());
                                    ui.monospace(cm_value.line());
                                    ui.horizontal(|ui| {
                                        let tone = match (cl_value.passed, cd_value.passed) {
                                            (Some(true), Some(true)) => BadgeTone::Success,
                                            (Some(false), _) | (_, Some(false)) => BadgeTone::Error,
                                            _ => BadgeTone::Neutral,
                                        };
                                        let lbl = match tone {
                                            BadgeTone::Success => "GATE PASS",
                                            BadgeTone::Error => "GATE FAIL",
                                            _ => "NO REF",
                                        };
                                        ui_kit::status_badge(ui, lbl, tone, &t);
                                        ui.small(format!("Attached: {}", h.attached_flow));
                                    });
                                } else {
                                    ui.small("No run open. Solve the current scene, or open a saved run to inspect its receipt.");
                                    if ui.add_enabled(!self.solve_state.is_active(), egui::Button::new(if self.solve_running { "Solving…" } else if self.solve_state == blackbird_ui::solve_panel::ShellSolveState::Queued { "Solve Queued" } else { "Solve Current Scene" })).clicked() {
                                        self.dispatch_action(ActionId::SolveCurrentScene);
                                    }
                                    if !self.solve_status.is_empty() {
                                        ui.label(egui::RichText::new(&self.solve_status).small().color(t.text_secondary));
                                    }
                                }
                            });
                            ui.add_space(6.0);

                            // Selection / Probe Card
                            if let Some(hit) = &self.hover_hit {
                                ui_kit::collapsible_card(ui, "card_probe", "Hover Probe", true, &t, density, |ui| {
                                    ui.monospace(pick_readout(hit));
                                });
                                ui.add_space(6.0);
                            } else if let Some(sel) = self.selected_body.clone() {
                                if let Some(body) = self.snapshot.bodies.iter().find(|b| b.name == sel).cloned() {
                                    let fields = blackbird_ui::inspector_panel::inspector_fields(&self.demo_scene, &sel);
                                    let read_only = blackbird_ui::inspector_panel::read_only_reason(&self.demo_scene, &sel);
                                    let mut pending_edit: Option<(&'static str, f64)> = None;
                                    ui_kit::collapsible_card(ui, "card_selection", "Selection", true, &t, density, |ui| {
                                        ui.label(egui::RichText::new(&body.name).strong().size(12.0));
                                        if let Some(mat) = &body.material {
                                            ui.small(format!("Material: {mat}"));
                                        }
                                        let sz = body.bbox_max - body.bbox_min;
                                        ui.monospace(format!("Span: {:.2} × {:.2} × {:.2} m", sz.x, sz.y, sz.z));
                                        if !fields.is_empty() {
                                            ui.add_space(4.0);
                                            ui.small("Parametric edit (applies on release / Enter):");
                                            for f in &fields {
                                                let mut v = f.value;
                                                let resp = ui.horizontal(|ui| {
                                                    ui.label(format!("{} ({})", f.label, f.unit));
                                                    ui.add(egui::DragValue::new(&mut v).range(f.min..=f.max).speed(0.01))
                                                }).inner;
                                                if (resp.drag_stopped() || resp.lost_focus()) && (v - f.value).abs() > 1e-12 {
                                                    pending_edit = Some((f.key, v));
                                                }
                                            }
                                        } else if let Some(reason) = &read_only {
                                            ui.small(reason);
                                        }
                                    });
                                    ui.add_space(6.0);
                                    if let Some((key, value)) = pending_edit {
                                        let before_edit = self.demo_scene.clone();
                                        match blackbird_ui::inspector_panel::apply_edit(&mut self.demo_scene, &sel, key, value) {
                                            Ok(()) => {
                                                self.edit_history.record_before(before_edit);
                                                self.logs.push(format!("Inspector: {sel}.{key} = {value} (unsaved changes)"));
                                                self.rebuild_snapshot_after_edit();
                                            }
                                            Err(e) => {
                                                self.logs.push(e.clone());
                                                self.set_status_notice(e);
                                            }
                                        }
                                    }
                                }
                            }

                            // Display & Rendering Card
                            ui_kit::collapsible_card(ui, "card_display", "Display & Rendering", true, &t, density, |ui| {
                                egui::ComboBox::from_label("Backdrop")
                                    .selected_text(self.backdrop.label())
                                    .show_ui(ui, |ui| {
                                        for b in BackdropKind::ALL {
                                            if ui.selectable_value(&mut self.backdrop, b, b.label()).clicked() {
                                                self.preferences.viewport_backdrop = b.as_pref().to_string();
                                                self.persist_preferences("Backdrop");
                                            }
                                        }
                                    });
                                ui.checkbox(&mut self.show_grid, "Ground grid & axes (G)");
                                let has_flow = self.snapshot.flow_note().is_none();
                                ui.add_enabled_ui(has_flow, |ui| {
                                    ui.checkbox(&mut self.show_streamlines, "Streamlines / Wake");
                                    ui.checkbox(&mut self.show_slice, "Mid-span slice");
                                });
                                if let Some(note) = self.snapshot.flow_note() {
                                    ui.label(egui::RichText::new(note).small().color(t.warning));
                                }
                                ui.checkbox(&mut self.show_wireframe, "Wireframe (W)");
                                ui.checkbox(&mut self.flat_shading, "Flat shading");
                                ui.checkbox(&mut self.clip_enabled, "Section clip (z > z_clip)");
                                if self.clip_enabled {
                                    let z_range = self.snapshot.bbox_min.z..=self.snapshot.bbox_max.z.max(0.1);
                                    ui_kit::property_slider(ui, "Clip Z", &mut self.clip_z, z_range, " m", &t);
                                }
                                ui.add_space(2.0);
                                let mut exag = self.displacement_exaggeration;
                                if ui_kit::property_slider(ui, "Deflection Exaggeration", &mut exag, 1.0..=500.0, "×", &t).changed() {
                                    self.displacement_exaggeration = exag;
                                }
                                if let Some(note) = self.snapshot.surface_note() {
                                    ui.label(egui::RichText::new(note).small().color(t.warning));
                                }
                                if self.show_wireframe {
                                    if let Some(note) = self.snapshot.wireframe_note() {
                                        ui.label(egui::RichText::new(note).small().color(t.warning));
                                    }
                                }
                                ui.add_space(4.0);
                                if ui_kit::secondary_button(ui, "Frame Model (F)", &t, density).clicked() {
                                    self.frame_model();
                                }
                            });
                            ui.add_space(6.0);

                            // Color Map & Legend Card
                            ui_kit::collapsible_card(ui, "card_colormap", "Color Map & Legend", true, &t, density, |ui| {
                                let mod_maps = self.extensions.color_maps().to_vec();
                                egui::ComboBox::from_id_salt("colormap_combo")
                                    .width((ui.available_width() - 4.0).max(120.0))
                                    .selected_text(self.colormap.name())
                                    .show_ui(ui, |ui| {
                                        for cm in [ColorMap::Viridis, ColorMap::Turbo, ColorMap::BlueWhiteRed] {
                                            let cm_name = cm.name();
                                            ui.selectable_value(&mut self.colormap, cm, cm_name);
                                        }
                                        for m in &mod_maps {
                                            let selected = self.colormap.mod_source()
                                                == Some((m.ext_id.as_str(), m.name.as_str()));
                                            let label = format!("{} (mod {})", m.name, m.ext_id);
                                            if ui.selectable_label(selected, label).clicked() {
                                                match ColorMap::from_mod_lut(&m.ext_id, &m.name, &m.rows) {
                                                    Ok(cm) => {
                                                        self.logs.push(format!("colormap `{}` from mod `{}` selected", m.name, m.ext_id));
                                                        self.colormap = cm;
                                                    }
                                                    Err(e) => self.logs.push(format!("colormap refused: {e}")),
                                                }
                                            }
                                        }
                                    });
                                ui.add_space(4.0);
                                colour_bar(ui, &self.colormap, &self.scalar_range);
                                ui.checkbox(&mut self.show_contour, "Pressure contour (saved Cp)");
                            });
                            ui.add_space(6.0);

                            // Lighting & Color Grading Card
                            ui_kit::collapsible_card(ui, "card_grading", "Lighting & Color Grading", false, &t, density, |ui| {
                                egui::ComboBox::from_label("Tone Map")
                                    .selected_text(self.color_grade.tonemap.label())
                                    .show_ui(ui, |ui| {
                                        for m in TonemapMode::ALL {
                                            ui.selectable_value(&mut self.color_grade.tonemap, m, m.label());
                                        }
                                    });
                                ui_kit::property_slider(ui, "Exposure", &mut self.color_grade.exposure_ev, -2.5..=2.5, " EV", &t);
                                ui_kit::property_slider(ui, "Contrast", &mut self.color_grade.contrast, 0.7..=1.4, "", &t);
                                ui_kit::property_slider(ui, "Saturation", &mut self.color_grade.saturation, 0.0..=1.6, "", &t);
                                ui.separator();
                                ui_kit::property_slider(ui, "Sun Azimuth", &mut self.lighting.sun_azimuth_deg, 0.0..=360.0, "°", &t);
                                ui_kit::property_slider(ui, "Sun Elevation", &mut self.lighting.sun_elevation_deg, -10.0..=90.0, "°", &t);
                                ui_kit::property_slider(ui, "Sun Intensity", &mut self.lighting.sun_intensity, 0.0..=12.0, "", &t);
                                ui_kit::property_slider(ui, "Sky Ambient", &mut self.lighting.env_intensity, 0.0..=3.0, "", &t);
                                ui_kit::property_slider(ui, "Shadow Strength", &mut self.lighting.shadow_strength, 0.0..=1.0, "", &t);
                                ui.checkbox(&mut self.lighting.pbr_enabled, "Material shading (PBR)");
                                if ui_kit::secondary_button(ui, "Reset Color Grade", &t, density).clicked() {
                                    self.color_grade = ColorGrade::default();
                                }
                            });
                        });
                });
        }

        // 4. Resizable Bottom Dock (Ctrl+J): tabbed Residuals / Cp Plot / Console / Agent.
        if self.show_bottom_panel {
            egui::Panel::bottom("bottom_dock")
                .resizable(true)
                .min_size(120.0)
                .max_size(480.0)
                .default_size(self.preferences.bottom_panel_height.clamp(120.0, 480.0))
                .show_separator_line(false)
                .frame(
                    egui::Frame::new()
                        .fill(t.bg_panel)
                        .inner_margin(egui::Margin::symmetric(8, 6)),
                )
                .show(ui, |ui| {
                    ui.painter().hline(
                        ui.max_rect().x_range(),
                        ui.max_rect().top(),
                        egui::Stroke::new(1.0, t.border),
                    );
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        for tab in BottomTab::ALL {
                            if ui_kit::segmented_tab(
                                ui,
                                tab.label(),
                                self.bottom_tab == tab,
                                tab.label(),
                                &t,
                                Density::Compact,
                            )
                            .clicked()
                            {
                                self.bottom_tab = tab;
                            }
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui_kit::ghost_icon_button(
                                ui,
                                icons::CLOSE,
                                false,
                                "Hide Bottom Dock (Ctrl+J)",
                                &t,
                                Density::Compact,
                            )
                            .clicked()
                            {
                                self.show_bottom_panel = false;
                                self.preferences.show_bottom_panel = false;
                                self.persist_preferences("Panel layout");
                            }
                        });
                    });
                    ui.add_space(4.0);
                    let dock_h = (ui.available_height() - 6.0).max(90.0);
                    match self.bottom_tab {
                        BottomTab::Residuals => {
                            ui.horizontal(|ui| {
                                if ui.add_enabled(!self.solve_state.is_active(), egui::Button::new(if self.solve_running { "Solving…" } else if self.solve_state == blackbird_ui::solve_panel::ShellSolveState::Queued { "Solve Queued" } else { "Solve Current Scene" })).clicked() {
                                    self.dispatch_action(ActionId::SolveCurrentScene);
                                }
                                if ui.add_enabled(self.solve_state.is_active() && self.solve_state != blackbird_ui::solve_panel::ShellSolveState::Cancelling, egui::Button::new("Cancel Solve")).clicked() {
                                    self.dispatch_action(ActionId::CancelSolve);
                                }
                                ui.label(egui::RichText::new(format!(
                                    "{} ({})",
                                    self.demo_scene.case_name,
                                    self.demo_scene.solver.name()
                                )).small().color(t.text_secondary));
                            });
                            if self.solve_state.is_active() {
                                ui.add(
                                    egui::ProgressBar::new(0.0)
                                        .animate(true)
                                        .text(&self.solve_status),
                                );
                            }
                            if self.solve_state == blackbird_ui::solve_panel::ShellSolveState::Stale {
                                ui.colored_label(
                                    t.warning,
                                    "STALE: scene changed during solve; numbers below describe the spawn snapshot.",
                                );
                            }
                            if let Some(outcome) = &self.last_solve {
                                for line in outcome.headline_lines() {
                                    ui.monospace(egui::RichText::new(line).color(t.text_primary));
                                }
                            } else if self.solve_state == blackbird_ui::solve_panel::ShellSolveState::Failed
                                && !self.solve_status.is_empty()
                            {
                                ui.colored_label(t.error, &self.solve_status);
                            } else if !self.solve_status.is_empty() && !self.solve_state.is_active() {
                                ui.label(egui::RichText::new(&self.solve_status).color(t.text_secondary));
                            }
                            ui.add_space(4.0);
                            if !self.live_monitors.is_empty() {
                                let pts: Vec<(f64, f64)> = self
                                    .live_monitors
                                    .iter()
                                    .map(|m| (m.sim_time_s, m.primary_metric))
                                    .collect();
                                blackbird_ui::styled_plot::styled_line_plot(
                                    ui,
                                    "dock_live_residuals",
                                    "primary metric",
                                    &pts,
                                    "sim time (s)",
                                    "metric",
                                    &blackbird_ui::styled_plot::StyledPlotConfig {
                                        height: (dock_h - 24.0).max(80.0),
                                        ..Default::default()
                                    },
                                );
                            } else if let Some(suite) = &self.demo_result {
                                egui::ScrollArea::vertical().max_height(dock_h).show(ui, |ui| {
                                    for s in &suite.solvers {
                                        ui.monospace(format!(
                                            "{:<14} | Cl={:.4}  Cd={:.5} | {:<18} | {:>6.1} ms [{}]",
                                            s.solver,
                                            s.headline.cl,
                                            s.headline.cd,
                                            s.gate,
                                            s.wall_ms,
                                            if s.passed { "PASS" } else { "FAIL" }
                                        ));
                                    }
                                });
                            } else {
                                ui.label(
                                    egui::RichText::new("No active residual stream. Solve the current scene, start Live Simulation, or run the Demo Suite.")
                                        .color(t.text_muted),
                                );
                            }
                        }
                        BottomTab::CpPlot => {
                            if self.show_contour {
                                match &self.run {
                                    Some(run) if !run.cp_surface.is_empty() => {
                                        let palette = blackbird_ui::styled_plot::PlotPalette::from_tokens(&t);
                                        let (upper, lower, split) =
                                            blackbird_ui::run_file::split_cp_surfaces(&run.cp_surface);
                                        let mut series = Vec::new();
                                        if split {
                                            series.push(blackbird_ui::styled_plot::StyledSeries::solid(
                                                "upper surface",
                                                upper,
                                                palette.primary,
                                            ));
                                            series.push(blackbird_ui::styled_plot::StyledSeries::solid(
                                                "lower surface",
                                                lower,
                                                palette.secondary,
                                            ));
                                        } else {
                                            series.push(blackbird_ui::styled_plot::StyledSeries::solid(
                                                "Cp",
                                                upper,
                                                palette.primary,
                                            ));
                                        }
                                        let cfg = blackbird_ui::styled_plot::StyledPlotConfig {
                                            height: (dock_h - 32.0).max(80.0),
                                            show_peak: false,
                                            include_zero_y: false,
                                            ..Default::default()
                                        };
                                        blackbird_ui::styled_plot::styled_multi_line_plot(
                                            ui,
                                            "cp_plot",
                                            &series,
                                            "x/c from the leading edge (m)",
                                            "Cp (-)",
                                            &cfg,
                                        );
                                    }
                                    Some(_) => {
                                        ui.label(egui::RichText::new("No saved surface Cp data in this run (panel runs only).").color(t.text_muted));
                                    }
                                    None => {
                                        ui.label(egui::RichText::new("No run open. Open a saved run to plot its Cp curve.").color(t.text_muted));
                                    }
                                }
                            } else {
                                ui.label(egui::RichText::new("Contour view is off.").color(t.text_muted));
                            }
                        }
                        BottomTab::Console => {
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.console_filter)
                                        .hint_text("Filter log lines…")
                                        .desired_width(220.0),
                                );
                                if ui_kit::secondary_button(ui, "Clear Filter", &t, Density::Compact).clicked() {
                                    self.console_filter.clear();
                                }
                            });
                            let filt = self.console_filter.trim().to_ascii_lowercase();
                            egui::ScrollArea::vertical().max_height((dock_h - 28.0).max(60.0)).show(ui, |ui| {
                                if let Some(run) = &self.run {
                                    for line in case_tree_lines(run) {
                                        if filt.is_empty() || line.to_ascii_lowercase().contains(&filt) {
                                            ui.monospace(egui::RichText::new(line).color(t.text_secondary));
                                        }
                                    }
                                    ui.separator();
                                }
                                for line in self.logs.iter().rev() {
                                    if filt.is_empty() || line.to_ascii_lowercase().contains(&filt) {
                                        ui.monospace(egui::RichText::new(line).color(t.text_primary));
                                    }
                                }
                            });
                        }
                        BottomTab::Agent => {
                            // Real agent state, not a session placeholder:
                            // the launcher selection in force, any pending
                            // agent proposal (human decides), the last
                            // solve, and the log of actions dispatched
                            // this session. Every button dispatches a
                            // registry action or decides/clears for real.
                            ui.horizontal(|ui| {
                                ui.label(
                                    egui::RichText::new("Agent Session & Tool Bus")
                                        .strong()
                                        .color(t.text_primary),
                                );
                                ui.label(
                                    egui::RichText::new(
                                        "MCP (`blackbird-mcp`), Rune scripts and this UI share \
                                         the scene, launcher.json and receipt contract.",
                                    )
                                    .small()
                                    .color(t.text_secondary),
                                );
                            });
                            let summary = blackbird_ui::solve_panel::agent_summary_lines(
                                &self.launcher_panel.selection,
                                self.launcher_panel.proposal.as_ref(),
                                self.last_solve.as_ref(),
                                &self.solve_status,
                            );
                            egui::ScrollArea::vertical()
                                .id_salt("agent_summary")
                                .max_height((dock_h * 0.45).max(48.0))
                                .show(ui, |ui| {
                                    for line in &summary {
                                        ui.monospace(
                                            egui::RichText::new(line).color(t.text_secondary),
                                        );
                                    }
                                });
                            ui.horizontal_wrapped(|ui| {
                                if ui
                                    .add_enabled(
                                        !self.solve_running,
                                        egui::Button::new(if self.solve_running {
                                            "Solving…"
                                        } else {
                                            "Solve Current Scene"
                                        }),
                                    )
                                    .clicked()
                                {
                                    self.dispatch_action(ActionId::SolveCurrentScene);
                                }
                                if ui.button("Open Launcher").clicked() {
                                    self.dispatch_action(ActionId::Launcher);
                                }
                                if ui
                                    .add_enabled(!self.demo_running, egui::Button::new("Run Demo Suite"))
                                    .clicked()
                                {
                                    self.dispatch_action(ActionId::RunDemoSuite);
                                }
                                if ui.button("Copy Diagnostics").clicked() {
                                    self.dispatch_action(ActionId::CopyDiagnostics);
                                }
                                if self.launcher_panel.proposal.is_some() {
                                    if ui.button("Approve Proposal").clicked() {
                                        if let Some(notice) =
                                            self.launcher_panel.approve_proposal()
                                        {
                                            self.logs.push(notice.clone());
                                            self.action_log
                                                .record("Approve agent proposal", notice.clone());
                                            self.set_status_notice(notice);
                                        }
                                    }
                                    if ui.button("Reject Proposal").clicked() {
                                        if let Some(notice) =
                                            self.launcher_panel.reject_proposal()
                                        {
                                            self.logs.push(notice.clone());
                                            self.action_log
                                                .record("Reject agent proposal", notice.clone());
                                            self.set_status_notice(notice);
                                        }
                                    }
                                }
                                if ui
                                    .add_enabled(
                                        !self.action_log.is_empty(),
                                        egui::Button::new("Clear Action Log"),
                                    )
                                    .clicked()
                                {
                                    self.action_log.clear();
                                    self.set_status_notice("Action log cleared".to_string());
                                }
                            });
                            ui.add_space(4.0);
                            ui.label(
                                egui::RichText::new(format!(
                                    "Action log ({} dispatched this session, newest first)",
                                    self.action_log.len()
                                ))
                                .small()
                                .color(t.text_muted),
                            );
                            if self.action_log.is_empty() {
                                ui.label(
                                    egui::RichText::new(
                                        "Nothing dispatched yet — menu, toolbar, palette and \
                                         panel actions are recorded here as they run.",
                                    )
                                    .small()
                                    .color(t.text_muted),
                                );
                            } else {
                                let lines: Vec<String> = self
                                    .action_log
                                    .newest_first()
                                    .map(|e| e.line())
                                    .collect();
                                egui::ScrollArea::vertical()
                                    .id_salt("agent_action_log")
                                    .max_height((dock_h * 0.4).max(40.0))
                                    .show(ui, |ui| {
                                        for line in &lines {
                                            ui.monospace(
                                                egui::RichText::new(line).color(t.text_primary),
                                            );
                                        }
                                    });
                            }
                        }
                    }
                });
        }

        egui::CentralPanel::default().show(ui, |ui| {
            let avail = ui.available_size();
            let (rect, response) = ui.allocate_exact_size(avail, egui::Sense::click_and_drag());

            // Orientation gizmo rect (top-right corner of the viewport). A
            // press starting inside it must not orbit/pan the camera; the
            // gizmo Area below handles the click (this guard is belt-and-braces).
            let gizmo_rect = egui::Rect::from_min_size(
                egui::pos2(rect.max.x - GIZMO_SIZE - 8.0, rect.min.y + 8.0),
                egui::vec2(GIZMO_SIZE, GIZMO_SIZE),
            );
            let press_in_gizmo = ui.input(|i| {
                i.pointer
                    .press_origin()
                    .is_some_and(|p| gizmo_rect.contains(p))
            });

            if !press_in_gizmo && response.dragged_by(egui::PointerButton::Primary) {
                let d = response.drag_delta();
                if ui.input(|i| i.modifiers.shift) {
                    self.camera.pan(d.x, d.y);
                } else {
                    self.camera.orbit(d.x, d.y);
                }
                ctx.request_repaint();
            }
            if !press_in_gizmo && response.dragged_by(egui::PointerButton::Secondary) {
                let d = response.drag_delta();
                self.camera.pan(d.x, d.y);
                ctx.request_repaint();
            }
            if response.hovered() {
                let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                if scroll.abs() > 0.01 {
                    self.camera.dolly(scroll);
                    ctx.request_repaint();
                }
                if let Some(pos) = response.hover_pos() {
                    let u = ((pos.x - rect.min.x) / rect.width().max(1.0)).clamp(0.0, 1.0);
                    let v = ((pos.y - rect.min.y) / rect.height().max(1.0)).clamp(0.0, 1.0);
                    let aspect = rect.width() / rect.height().max(1.0);
                    let (ro, rd) = self.camera.ray_from_uv(u, v, aspect);
                    self.hover_hit = pick_mesh(&self.snapshot, ro, rd);
                }
            }
            // `F` frames the model (Slice 2 registry shortcut). Inert while
            // the palette owns the keyboard or a text field has focus.
            if !self.palette.open
                && !ui.ctx().egui_wants_keyboard_input()
                && ui.input(|i| i.key_pressed(egui::Key::F))
            {
                let (lo, hi) = self.snapshot.framing_bounds();
                self.camera.frame_bounds(lo, hi);
                ctx.request_repaint();
            }

            let aspect = (rect.width() / rect.height().max(1.0)).max(0.1);
            let ppp = ctx.pixels_per_point();
            let vp_px = [
                (rect.width() * ppp * self.render_scale).max(1.0) as u32,
                (rect.height() * ppp * self.render_scale).max(1.0) as u32,
            ];
            let cb = egui_wgpu::Callback::new_paint_callback(
                rect,
                ViewportCallback {
                    camera: self.camera,
                    aspect,
                    snapshot: self.snapshot.clone(),
                    lighting: self.lighting,
                    show_streamlines: self.show_streamlines,
                    show_slice: self.show_slice,
                    show_wireframe: self.show_wireframe,
                    show_grid: self.show_grid,
                    flat_shading: self.flat_shading,
                    clip_z: self.clip_enabled.then_some(self.clip_z),
                    viewport_px: vp_px,
                    color_grade: self.color_grade,
                    backdrop: self.backdrop,
                    theme_is_light: self.design.kind == ThemeKind::Light,
                },
            );
            ui.painter().add(cb);

            // Interactive XYZ orientation gizmo (view cube) in the
            // top-right corner of the viewport. Stateless given the
            // camera; hidden whenever a modal/dialog is open so it never
            // paints over window chrome.
            if !self.any_modal_open() {
                egui::Area::new(egui::Id::unique("orientation_gizmo"))
                    .fade_in(false)
                    .fixed_pos(gizmo_rect.min)
                    .show(&ctx, |ui| {
                        let (grect, gresp) = ui.allocate_exact_size(
                            egui::vec2(GIZMO_SIZE, GIZMO_SIZE),
                            egui::Sense::click(),
                        );
                        let painter = ui.painter();
                        let centre = grect.center();
                        painter.rect(
                            grect,
                            egui::CornerRadius::same(blackbird_ui::design::Tokens::RADIUS_CARD),
                            t.bg_elevated.gamma_multiply(0.92),
                            egui::Stroke::new(1.0, t.border_strong),
                            egui::StrokeKind::Inside,
                        );

                        // Cube: project the 8 corners through the camera basis.
                        let eye_dir =
                            (self.camera.eye() - self.camera.target).normalize_or_zero();
                        let corners: [glam::Vec3; 8] = [
                            glam::Vec3::new(-1.0, -1.0, -1.0),
                            glam::Vec3::new(1.0, -1.0, -1.0),
                            glam::Vec3::new(-1.0, 1.0, -1.0),
                            glam::Vec3::new(1.0, 1.0, -1.0),
                            glam::Vec3::new(-1.0, -1.0, 1.0),
                            glam::Vec3::new(1.0, -1.0, 1.0),
                            glam::Vec3::new(-1.0, 1.0, 1.0),
                            glam::Vec3::new(1.0, 1.0, 1.0),
                        ];
                        let projected: [egui::Pos2; 8] = corners.map(|c| {
                            let (x, y) = project_to_gizmo(&self.camera, c.normalize());
                            egui::pos2(centre.x + x * 0.55, centre.y + y * 0.55)
                        });
                        const EDGES: [(usize, usize); 12] = [
                            (0, 1),
                            (2, 3),
                            (4, 5),
                            (6, 7),
                            (0, 2),
                            (1, 3),
                            (4, 6),
                            (5, 7),
                            (0, 4),
                            (1, 5),
                            (2, 6),
                            (3, 7),
                        ];
                        for (a, b) in EDGES {
                            // Dim edges on the far side of the cube.
                            let mid = 0.5 * (corners[a] + corners[b]);
                            let far_side = mid.dot(eye_dir) < 0.0;
                            let color = if far_side {
                                t.border
                            } else {
                                t.text_muted
                            };
                            painter.line_segment(
                                [projected[a], projected[b]],
                                egui::Stroke::new(1.0, color),
                            );
                        }

                        // Axis lines and labels at the projected ends.
                        let ends = projected_axis_ends(&self.camera);
                        for (point, view) in &ends {
                            let color = match view {
                                StandardView::Front | StandardView::Back => {
                                    egui::Color32::from_rgb(220, 80, 80)
                                }
                                StandardView::Top | StandardView::Bottom => {
                                    egui::Color32::from_rgb(80, 200, 90)
                                }
                                StandardView::Left | StandardView::Right => {
                                    egui::Color32::from_rgb(90, 140, 230)
                                }
                            };
                            let end_pos = egui::pos2(centre.x + point.x, centre.y + point.y);
                            painter.line_segment(
                                [centre, end_pos],
                                egui::Stroke::new(1.0, color),
                            );
                            painter.text(
                                end_pos,
                                egui::Align2::CENTER_CENTER,
                                view.label(),
                                egui::FontId::proportional(12.0),
                                color,
                            );
                        }

                        if gresp.clicked() {
                            if let Some(pos) = gresp.interact_pointer_pos() {
                                let click = (pos.x - centre.x, pos.y - centre.y);
                                if let Some(view) = pick_view(click, &ends, GIZMO_PICK_RADIUS) {
                                    apply_snap(&mut self.camera, view);
                                    ctx.request_repaint();
                                }
                            }
                        }
                    });
            }

            if let Some(hit) = &self.hover_hit {
                egui::Tooltip::always_open(
                    ctx.clone(),
                    ui.layer_id(),
                    egui::Id::unique("pick_tooltip"),
                    egui::PopupAnchor::Pointer,
                )
                .show(|ui| {
                    ui.label(pick_readout(hit));
                });
            }
        });

        self.last_frame_ms = t0.elapsed().as_secs_f32() * 1000.0;
        self.render_scale = if self.last_frame_ms > 33.0 { 0.75 } else { 1.0 };
        self.frames_rendered += 1;

        self.probe_ui(ctx.clone());
        self.extensions_probe_ui(ctx.clone());
        self.phase3_probe_ui(ctx.clone());

        if let Some(out_path) = self.screenshot_out.clone() {
            if !self.screenshot_requested && self.frames_rendered >= 4 {
                self.screenshot_requested = true;
                // Item 20: honour the stated capture size. The window was
                // already sized at startup from `--screenshot-size`; this
                // resize is the belt to that brace, because a window
                // manager that ignored the initial size would otherwise
                // hand back a picture at a size nobody asked for.
                if let Some((w, h)) = self.screenshot_size {
                    ctx.send_viewport_cmd(egui::ViewportCommand::InnerSize(egui::vec2(
                        w as f32, h as f32,
                    )));
                }
                let ctx_c = ctx.clone();
                let cb = egui::ScreenshotCallback::new(move |image: Arc<egui::ColorImage>| {
                    // Screenshot evidence must fail loudly: a blank frame
                    // or a failed write exits non-zero (3) instead of the
                    // old swallowed `let _ =` + exit 0, which let a
                    // harness pass on a missing/stale/blank PNG.
                    let (w, h) = (image.resolution()[0], image.resolution()[1]);
                    match write_verified_screenshot_png(
                        &out_path,
                        w,
                        h,
                        bytemuck::cast_slice(image.pixels()),
                    ) {
                        Ok(bytes) => {
                            println!(
                                "blackbird-ui: screenshot {} ({w}x{h}, {bytes} bytes)",
                                out_path.display()
                            );
                            ctx_c.send_viewport_cmd(egui::ViewportCommand::Close);
                        }
                        Err(e) => {
                            eprintln!("blackbird-ui: screenshot failed: {e}");
                            std::process::exit(3);
                        }
                    }
                });
                ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(cb));
            }
        }
    }
}

/// What a positional JSON file is, by its top-level keys.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PositionalKind {
    Run,
    Project,
    Scene,
}

fn classify_positional_json(value: &serde_json::Value) -> PositionalKind {
    if value.get("receipt").is_some() {
        PositionalKind::Run
    } else if value.get("schema_version").is_some() && value.get("scene").is_some() {
        PositionalKind::Project
    } else {
        PositionalKind::Scene
    }
}

/// Parse a `--screenshot-size` value of the form `WxH` (item 20).
///
/// Both dimensions must be positive integers; anything else is refused
/// by name with an exit code 2, because a capture at a guessed size is
/// not the capture the caller asked for. A square size is allowed — the
/// non-uniformity of a gate's size is the gate's choice, not this
/// parser's to police.
fn parse_screenshot_size(text: &str) -> (u32, u32) {
    let refuse = |why: &str| -> ! {
        eprintln!(
            "blackbird-ui: --screenshot-size {text:?} is not usable: {why}; \
             expected a positive size like 320x200"
        );
        std::process::exit(2);
    };
    let mut parts = text.splitn(2, 'x');
    let (Some(w_raw), Some(h_raw)) = (parts.next(), parts.next()) else {
        refuse("wanted WxH");
    };
    if w_raw.trim().is_empty() || h_raw.trim().is_empty() || h_raw.contains('x') {
        refuse("wanted exactly one '<width>x<height>' pair");
    }
    let parse_dim = |raw: &str, name: &str| -> u32 {
        let raw = raw.trim();
        match raw.parse::<u32>() {
            Ok(0) => refuse(&format!("{name} must be positive, not 0")),
            Ok(v) => v,
            Err(_) => refuse(&format!("{name} {raw:?} is not a positive integer")),
        }
    };
    (parse_dim(w_raw, "width"), parse_dim(h_raw, "height"))
}

fn main() -> eframe::Result<()> {
    // Headless informational flags: a packaged GUI binary must be able to
    // report its version and usage without opening a window, so package
    // scripts and CI smoke checks can verify the staged binary.
    let argv: Vec<String> = std::env::args().collect();
    if argv.iter().any(|a| a == "--version" || a == "-V") {
        println!("blackbird-ui {}", env!("CARGO_PKG_VERSION"));
        return Ok(());
    }
    if argv.iter().any(|a| a == "--help" || a == "-h") {
        println!(
            "blackbird-ui {} - Blackbird desktop GUI\n\
             \n\
             Usage: blackbird-ui [file.json] [--scene <scene.json>] [--run <run.json>] [--bracket-doc <document.json>] [flags]\n\
             \n\
             The GUI is optional; the `blackbird` CLI runs headless.\n\
             See docs/UI_DESIGN.md for the full flag list.",
            env!("CARGO_PKG_VERSION")
        );
        return Ok(());
    }
    // Strict argument check, before any window opens: an unknown flag
    // (a typo'd --screenshot-out), a value flag with no value, or a
    // second positional file used to be silently ignored, so a harness
    // opened the GUI (or the demo scene) and hung or captured the wrong
    // picture instead of failing. Refuse by name with exit 2, like the
    // camera/workspace/screenshot-size parsers below. A single
    // positional file is the desktop-entry %F path, routed by content.
    const BOOL_FLAGS: &[&str] = &[
        "--open-materials",
        "--open-palette",
        "--open-launcher",
        "--rigid-live",
    ];
    const VALUE_FLAGS: &[&str] = &[
        "--screenshot-out",
        "--screenshot-size",
        "--run",
        "--scene",
        "--mode-probe",
        "--extensions-probe",
        "--phase3-probe",
        "--bracket-doc",
        "--select-material",
        "--camera-azimuth",
        "--camera-elevation",
        "--workspace",
        "--probe-state",
        "--theme",
        "--density",
        "--ui-scale",
        "--backdrop",
    ];
    let mut positional_path: Option<PathBuf> = None;
    {
        let mut i = 1;
        while i < argv.len() {
            let a = &argv[i];
            if BOOL_FLAGS.contains(&a.as_str()) {
                i += 1;
            } else if VALUE_FLAGS.contains(&a.as_str()) {
                match argv.get(i + 1) {
                    Some(v) if !v.starts_with("--") => i += 2,
                    _ => {
                        eprintln!("blackbird-ui: {a} needs a value");
                        std::process::exit(2);
                    }
                }
            } else if a.starts_with('-') && a.len() > 1 {
                eprintln!(
                    "blackbird-ui: unknown argument {a:?}; see --help / docs/UI_DESIGN.md"
                );
                std::process::exit(2);
            } else if positional_path.is_none() {
                positional_path = Some(PathBuf::from(a));
                i += 1;
            } else {
                eprintln!(
                    "blackbird-ui: only one positional file is accepted, got {a:?} as well; \
                     use --scene/--run for the others"
                );
                std::process::exit(2);
            }
        }
    }
    let mut screenshot_out = None;
    let mut run_path = None;
    let mut scene_path = None;
    let mut mode_probe: Option<PathBuf> = None;
    let mut extensions_probe: Option<PathBuf> = None;
    let mut phase3_probe: Option<PathBuf> = None;
    let mut bracket_document: Option<PathBuf> = None;
    let mut open_materials = false;
    let mut select_material: Option<String> = None;
    let mut camera_deg: Option<(f32, f32)> = None;
    let args: Vec<String> = std::env::args().collect();
    if let Some(pos) = args.iter().position(|a| a == "--screenshot-out") {
        if let Some(p) = args.get(pos + 1) {
            screenshot_out = Some(PathBuf::from(p));
        }
    }
    // A camera angle that cannot be a number cannot be a view, and silently
    // starting at the default is how a screenshot ends up showing a picture
    // nobody asked for. Refuse by name, like the probe/screenshot pair below.
    for (flag, slot) in [
        ("--camera-elevation", 1usize),
        ("--camera-azimuth", 0usize),
    ] {
        if let Some(pos) = args.iter().position(|a| a == flag) {
            let Some(text) = args.get(pos + 1) else {
                eprintln!("blackbird-ui: {flag} needs an angle in degrees");
                std::process::exit(2);
            };
            let Ok(deg) = text.parse::<f32>() else {
                eprintln!(
                    "blackbird-ui: {flag} takes an angle in degrees, not {text:?}"
                );
                std::process::exit(2);
            };
            if !deg.is_finite() {
                eprintln!("blackbird-ui: {flag} takes a finite angle, not {text:?}");
                std::process::exit(2);
            }
            let mut pair = camera_deg.unwrap_or((0.65_f32.to_degrees(), 0.42_f32.to_degrees()));
            if slot == 0 {
                pair.0 = deg;
            } else {
                pair.1 = deg;
            }
            camera_deg = Some(pair);
        }
    }
    if let Some(pos) = args.iter().position(|a| a == "--run") {
        if let Some(p) = args.get(pos + 1) {
            run_path = Some(PathBuf::from(p));
        }
    }
    if let Some(pos) = args.iter().position(|a| a == "--scene") {
        if let Some(p) = args.get(pos + 1) {
            scene_path = Some(PathBuf::from(p));
        }
    }
    if let Some(pos) = args.iter().position(|a| a == "--mode-probe") {
        if let Some(p) = args.get(pos + 1) {
            mode_probe = Some(PathBuf::from(p));
        }
    }
    if let Some(pos) = args.iter().position(|a| a == "--extensions-probe") {
        let Some(p) = args.get(pos + 1) else {
            eprintln!("blackbird-ui: --extensions-probe needs a log file path");
            std::process::exit(2);
        };
        extensions_probe = Some(PathBuf::from(p));
    }
    if let Some(pos) = args.iter().position(|a| a == "--phase3-probe") {
        let Some(p) = args.get(pos + 1) else {
            eprintln!("blackbird-ui: --phase3-probe needs a log file path");
            std::process::exit(2);
        };
        phase3_probe = Some(PathBuf::from(p));
    }
    if let Some(pos) = args.iter().position(|a| a == "--bracket-doc") {
        let Some(p) = args.get(pos + 1) else {
            eprintln!("blackbird-ui: --bracket-doc needs a saved bracket document path");
            std::process::exit(2);
        };
        bracket_document = Some(PathBuf::from(p));
    }
    let rigid_live_flag = args.iter().any(|a| a == "--rigid-live");

    // Item 20: an explicit capture size, so a screenshot gate can state
    // `320x200` and get a 320x200 picture. A size that cannot be read as
    // two positive integers cannot be a capture size, and silently
    // starting at the default window would produce a picture nobody
    // asked for — refuse by name, like the camera angles above.
    let mut screenshot_size: Option<(u32, u32)> = None;
    if let Some(pos) = args.iter().position(|a| a == "--screenshot-size") {
        let Some(text) = args.get(pos + 1) else {
            eprintln!("blackbird-ui: --screenshot-size needs a size like 320x200");
            std::process::exit(2);
        };
        screenshot_size = Some(parse_screenshot_size(text));
    }

    // The two verification paths cannot both run. `--screenshot-out` closes the
    // app at frame 4; the probe does not start until frame 20, so it never
    // wrote a line and the run still exited 0 — a harness that silently does
    // nothing is worse than one that is missing. It writes its own pictures
    // (`ui_live.png`, `ui_after-live.png`) and a `probe.done` marker.
    if mode_probe.is_some() && screenshot_out.is_some() {
        eprintln!(
            "blackbird-ui: --screenshot-out closes the window at frame 4, and --mode-probe \
             does not start until frame 20, so the probe would never run. Give one or the \
             other; the probe writes its own pictures beside the probe file."
        );
        std::process::exit(2);
    }
    if extensions_probe.is_some() && screenshot_out.is_some() {
        eprintln!(
            "blackbird-ui: --screenshot-out closes the window at frame 4, and \
             --extensions-probe does not start until frame 20, so the probe would never run. \
             Give one or the other; the probe writes ui_ext_base/loaded/unloaded/reloaded.png \
             beside its log."
        );
        std::process::exit(2);
    }
    if extensions_probe.is_some() && mode_probe.is_some() {
        eprintln!(
            "blackbird-ui: --mode-probe and --extensions-probe both drive the frame loop and \
             close the window, so they cannot run together. Run them as two separate launches."
        );
        std::process::exit(2);
    }
    if phase3_probe.is_some()
        && (screenshot_out.is_some() || mode_probe.is_some() || extensions_probe.is_some())
    {
        eprintln!(
            "blackbird-ui: --phase3-probe drives the frame loop and closes the window, so it \
             cannot run with --screenshot-out, --mode-probe or --extensions-probe. Run it as a \
             separate launch."
        );
        std::process::exit(2);
    }

    // Verification path: open a window so `--screenshot-out` can capture it.
    if args.iter().any(|a| a == "--open-materials") {
        open_materials = true;
    }
    if let Some(pos) = args.iter().position(|a| a == "--select-material") {
        select_material = args.get(pos + 1).cloned();
    }
    // Slice 2 evidence flags. A workspace that cannot be read as a number
    // cannot be a tab either; refuse by name like the camera angles.
    let mut start_workspace: Option<blackbird_ui::workspace::Workspace> = None;
    if let Some(pos) = args.iter().position(|a| a == "--workspace") {
        let Some(text) = args.get(pos + 1) else {
            eprintln!("blackbird-ui: --workspace needs a name (Model|Mesh|Setup|Solve|Results|Agent)");
            std::process::exit(2);
        };
        match blackbird_ui::workspace::Workspace::from_name(text) {
            Some(w) => start_workspace = Some(w),
            None => {
                eprintln!("blackbird-ui: --workspace takes Model|Mesh|Setup|Solve|Results|Agent, not {text:?}");
                std::process::exit(2);
            }
        }
    }
    let open_palette = args.iter().any(|a| a == "--open-palette");
    let open_launcher = args.iter().any(|a| a == "--open-launcher");
    let probe_state = if let Some(pos) = args.iter().position(|a| a == "--probe-state") {
        let Some(text) = args.get(pos + 1) else {
            eprintln!("blackbird-ui: --probe-state needs solve-running|invalid-input|stale-results|save-reopen");
            std::process::exit(2);
        };
        match text.as_str() {
            "solve-running" | "invalid-input" | "stale-results" | "save-reopen" => {
                Some(text.clone())
            }
            other => {
                eprintln!(
                    "blackbird-ui: --probe-state takes solve-running|invalid-input|stale-results|save-reopen, not {other:?}"
                );
                std::process::exit(2);
            }
        }
    } else {
        None
    };
    // Enum/scale overrides are evidence inputs: a bogus value silently
    // falling back to dark/compact/100% would screenshot a picture
    // nobody asked for. The prefs-file parsers keep their lenient
    // defaults; the CLI refuses by name.
    let cli_value = |flag: &str| -> Option<String> {
        args.iter()
            .position(|a| a == flag)
            .and_then(|pos| args.get(pos + 1).cloned())
    };
    let refuse_value = |flag: &str, v: &str, expected: &str| -> ! {
        eprintln!("blackbird-ui: {flag} takes {expected}, not {v:?}");
        std::process::exit(2);
    };
    let cli_theme = cli_value("--theme").map(|v| match v.to_ascii_lowercase().as_str() {
        "dark" | "light" => ThemeKind::from_pref(&v),
        _ => refuse_value("--theme", &v, "dark|light"),
    });
    let cli_density = cli_value("--density").map(|v| match v.to_ascii_lowercase().as_str() {
        "compact" | "comfortable" => Density::from_pref(&v),
        _ => refuse_value("--density", &v, "compact|comfortable"),
    });
    let cli_scale = cli_value("--ui-scale").map(|v| match v.parse::<f32>() {
        Ok(s) if s.is_finite() && s > 0.0 => s,
        _ => refuse_value("--ui-scale", &v, "a positive number like 1.25"),
    });
    let cli_backdrop = cli_value("--backdrop").map(|v| {
        match v.to_ascii_lowercase().as_str() {
            "match_theme" | "studio_dark" | "studio_light" | "outdoor_sky" => {
                BackdropKind::from_pref(&v)
            }
            _ => refuse_value(
                "--backdrop",
                &v,
                "match_theme|studio_dark|studio_light|outdoor_sky",
            ),
        }
    });

    let inner = screenshot_size
        .map(|(w, h)| [w as f32, h as f32])
        .unwrap_or([1280.0, 760.0]);
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size(inner),
        ..Default::default()
    };
    let result = eframe::run_native(
        "Project Blackbird — 3D Aerodynamics Viewport",
        options,
        Box::new(move |cc| {
            Ok(Box::new(BlackbirdApp::new(
                cc,
                StartArgs {
                    screenshot_out: screenshot_out.clone(),
                    run_path: run_path.clone(),
                    scene_path: scene_path.clone(),
                    mode_probe: mode_probe.clone(),
                    extensions_probe: extensions_probe.clone(),
                    phase3_probe: phase3_probe.clone(),
                    bracket_document: bracket_document.clone(),
                    open_materials,
                    select_material: select_material.clone(),
                    camera_deg,
                    rigid_live_flag,
                    screenshot_size,
                    start_workspace,
                    open_palette,
                    open_launcher,
                    probe_state: probe_state.clone(),
                    theme: cli_theme,
                    ui_scale: cli_scale,
                    density: cli_density,
                    backdrop: cli_backdrop,
                    positional_path: positional_path.clone(),
                },
            )))
        }),
    );
    match result {
        Ok(()) => Ok(()),
        Err(e) => {
            // First-run on a machine without a usable GPU adapter used
            // to print only `Error: Wgpu(CreateSurfaceError(...))`.
            eprintln!(
                "blackbird-ui: could not start the GUI: {e}\n\
                 The GUI needs a display and a GPU adapter (Vulkan/DX12/Metal, \
                 or Mesa lavapipe/llvmpipe for software rendering). \
                 On a headless machine use the `blackbird` CLI instead; \
                 see docs/ALPHA_QUICKSTART.md."
            );
            std::process::exit(1);
        }
    }
}

/// Minimum interval between redraws while the scene has cloud cover.
///
/// A drifting cloud field is the only thing in a static view that changes on
/// its own, and egui only redraws on input. 60 ms (about 16 fps) is enough for
/// a pattern that takes 40 s to advance one wavelength, and it keeps a GPU that
/// is otherwise idle from being asked for a frame every 4 ms.
const WEATHER_FRAME_MS: u64 = 60;

/// Where the extensions probe writes its fixture project, beside its log.
///
/// Keyed by the log file's stem so two probe files in one directory do not
/// share (and overwrite) each other's fixture.
fn extensions_probe_project(log: &Path) -> PathBuf {
    let stem: String = log
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("probe")
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    log.parent()
        .map(Path::to_path_buf)
        .unwrap_or_else(|| PathBuf::from("."))
        .join(format!("extensions_probe_project_{stem}"))
}

/// Where the phase-3 probe writes its fixture projects, beside its log.
fn phase3_probe_project(log: &Path) -> PathBuf {
    let stem: String = log
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("probe")
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    log.parent()
        .map(Path::to_path_buf)
        .unwrap_or_else(|| PathBuf::from("."))
        .join(format!("phase3_probe_project_{stem}"))
}

/// Screenshot path for one phase-3 probe view, beside the probe log.
fn phase3_probe_shot(log: &Path, view: &str) -> PathBuf {
    log.parent()
        .map(Path::to_path_buf)
        .unwrap_or_default()
        .join(format!("ui_phase3_{view}.png"))
}

/// Screenshot path for one extensions-probe step, beside the probe log.
fn extensions_probe_shot(log: &Path, step: &str) -> PathBuf {
    log.parent()
        .map(Path::to_path_buf)
        .unwrap_or_default()
        .join(format!("ui_ext_{step}.png"))
}

/// Writes the probe's declarative mod into `root/extensions/user.ui_probe/`.
///
/// The overlay triangle is sized from the scene's own bounding box so the
/// screenshot shows it on the model whatever the first-flight geometry is,
/// and the pack also carries one `override` on `solver:builtin.vlm` so the
/// `MODDED` badge has the same kind of active edit a real mod would.
fn write_extensions_probe_mod(
    root: &Path,
    bbox_min: glam::Vec3,
    bbox_max: glam::Vec3,
    shift: f32,
) -> Result<(), String> {
    let dir = root.join("extensions").join(PROBE_EXT_ID);
    // Recreate the directory: a stale `extension.disabled` marker from an
    // earlier run would make discovery refuse to load it.
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let manifest = serde_json::json!({
        "schema_version": "0.1.0",
        "abi_version": 1,
        "id": PROBE_EXT_ID,
        "name": "UI probe (declarative)",
        "version": "0.1.0",
        "description": "Mods.md P0-2 UI probe fixture",
        "backend": "declarative",
        "entry": "pack.json",
        "capabilities": [
            {"kind": "viewport_overlay", "id": "user.ui_probe.overlay", "mode": "add",
             "description": "probe triangle drawn over the model"},
            {"kind": "ui_panel", "id": "user.ui_probe.panel", "mode": "add",
             "description": "probe panel"},
            {"kind": "solver", "id": "user.ui_probe.solver", "mode": "override",
             "target": "solver:builtin.vlm", "priority": 100,
             "description": "recorded answer, not a solve: gives the MODDED badge an edit"}
        ],
        "license": "MIT OR Apache-2.0"
    });
    let center = (bbox_min + bbox_max) * 0.5;
    let size = (bbox_max - bbox_min).max_element().max(0.5);
    let lift = shift * size;
    let positions = [
        [
            center.x + 0.45 * size,
            center.y + 0.15 * size + lift,
            center.z - 0.20 * size,
        ],
        [
            center.x - 0.45 * size,
            center.y + 0.15 * size + lift,
            center.z + 0.35 * size,
        ],
        [
            center.x,
            center.y + 0.60 * size + lift,
            center.z - 0.35 * size,
        ],
    ];
    let pack = serde_json::json!({
        "description": "P0-2 UI probe: a declarative overlay, a panel and a recorded override",
        "ui": {
            "user.ui_probe.panel": {
                "title": "UI probe (declarative)",
                "widgets": [{"kind": "label", "text": "overlay + MODDED badge, from a declarative pack"}]
            }
        },
        "overlays": {
            "user.ui_probe.overlay": {
                "positions": positions,
                "triangles": [[0, 1, 2]],
                "tint": [240, 90, 50, 255],
                "report": "P0-2 probe overlay (declarative pack)"
            }
        },
        "capabilities": {
            "user.ui_probe.solver": {"note": "recorded answer from the UI probe: not a solved case"}
        }
    });
    for (name, body) in [
        (
            "extension.json",
            serde_json::to_string_pretty(&manifest).map_err(|e| e.to_string())?,
        ),
        (
            "pack.json",
            serde_json::to_string_pretty(&pack).map_err(|e| e.to_string())?,
        ),
    ] {
        let path = dir.join(name);
        std::fs::write(&path, body).map_err(|e| format!("{}: {e}", path.display()))?;
    }
    Ok(())
}

/// A stable fingerprint over the geometry an overlay composite can change.
///
/// FNV-1a over the raw `MeshVertex` bytes (`MeshVertex` is `#[repr(C)]` and
/// `Pod`), the mesh and slice indices, the buffer lengths and the bounding
/// box. Combined with `Arc::ptr_eq`, an equal fingerprint proves unload
/// handed back the base snapshot itself and not a copy that happens to match.
///
/// Deliberately **not** over `version`: every recomposition bumps the version
/// on purpose, so including it would make "the same composite returned after
/// load again" fail, and would make the reload check pass on a version bump
/// alone. Callers compare `version` explicitly where it matters.
fn snapshot_fingerprint(snap: &DisplaySnapshot) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    let mut mix = |bytes: &[u8]| {
        for byte in bytes {
            hash ^= *byte as u64;
            hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    for vertex in &snap.mesh_vertices {
        mix(bytemuck::bytes_of(vertex));
    }
    mix(bytemuck::cast_slice::<u32, u8>(&snap.mesh_indices));
    mix(bytemuck::cast_slice::<u32, u8>(&snap.slice_indices));
    for len in [
        snap.wire_vertices.len(),
        snap.grid_vertices.len(),
        snap.stream_vertices.len(),
        snap.slice_vertices.len(),
        snap.pick_positions.len(),
    ] {
        mix(&(len as u64).to_le_bytes());
    }
    for x in [
        snap.bbox_min.x,
        snap.bbox_min.y,
        snap.bbox_min.z,
        snap.bbox_max.x,
        snap.bbox_max.y,
        snap.bbox_max.z,
    ] {
        mix(&x.to_bits().to_le_bytes());
    }
    hash
}

/// Marker for tests that draw the window: the first frame has no
/// GPU surface yet, so the app runs in a later frame. See the
/// mode-exclusivity test.
#[cfg(test)]
fn test_app(screenshot_out: Option<PathBuf>, run_path: Option<PathBuf>) -> BlackbirdApp {
    let (snap, demo_scene, demo_range) = first_flight_snapshot(ColorMap::Viridis);
    let snap_base = Arc::clone(&snap);
    let mut app = BlackbirdApp {
        run: None,
        matched_scene: None,
        run_xfoil_ref: None,
        geometry_is_demo: true,
        snapshot_version: 1,
        scene_path: None,
        edit_history: EditHistory::new(demo_scene.clone()),
        demo_scene,
        camera: OrbitCamera::default(),
        show_streamlines: true,
        show_slice: true,
        show_wireframe: false,
        show_grid: true,
        flat_shading: false,
        clip_enabled: false,
        clip_z: 0.0,
        displacement_exaggeration: DEFAULT_DISPLACEMENT_EXAGGERATION,
        lighting: Lighting::default(),
        colormap: ColorMap::Viridis,
        scalar_range: demo_range,
        show_contour: true,
        snapshot: snap,
        logs: Vec::new(),
        hover_hit: None,
        last_frame_ms: 16.0,
        render_scale: 1.0,
        screenshot_out,
        screenshot_size: None,
        frames_rendered: 0,
        screenshot_requested: false,
        run_path_text: String::new(),
        project_path_text: String::new(),
        project_dialog: None,
        autosave: AutosaveJournal::new(AutosaveJournal::default_path()),
        autosave_recovery: None,
        close_prompt: false,
        allow_close: false,
        preferences: Preferences::default(),
        preferences_path: std::env::temp_dir().join(format!(
            "blackbird-ui-test-prefs-{}.json",
            std::process::id()
        )),
        settings_dialog: false,
        settings_draft: Preferences::default(),
        materials_dialog: false,
        materials_dir_text: "materials".to_string(),
        materials: Vec::new(),
        materials_error: None,
        materials_selected: None,
        selections_dialog: false,
        live_mode: LiveSimMode::UvlmWing,
        live_active_mode: None,
        live_mod: None,
        live_active_mod: None,
        live_dt_s: 0.001,
        live_error_shown: None,
        live_handle: None,
        live_running: false,
        live_speed: 1.0,
        live_body_fx: 1e-5,
        live_inlet_u: 0.05,
        live_aoa_deg: 4.0,
        live_gust_amp: 0.0,
        live_tip_load_n: -1000.0,
        live_frame_needs_camera: false,
        live_latest_frame: None,
        live_monitors: Vec::new(),
        mode_probe: None,
        probe_rects: ProbeRects::default(),
        mode_probe_step: 0,
        tier_banner_text: probe_gpu()
            .map(|r| tier_banner(&r))
            .unwrap_or_else(|e| format!("Tier: cpu_fallback - probe failed ({e})")),
        demo_rx: None,
        demo_running: false,
        demo_completed_solvers: 0,
        demo_status: String::new(),
        demo_result: None,
        tests_dialog: false,
        workbench_dialog: false,
        workbench_state: blackbird_ui::workbench::WorkbenchState::default(),
        cad_panel_dialog: false,
        cad_panel: blackbird_ui::cad_panel::CadPanelState::default(),
        bracket_results: blackbird_ui::bracket_results::BracketResultsState::new(),
        tests_tab: TestsTab::What,
        // All groups selected except Live (slow — minutes in release).
        test_selected: [true, true, true, true, false, true, true, true, true, true],
        stop_on_first_failure: false,
        tests_running: false,
        tests_rx: None,
        tests_results: Vec::new(),
        tests_status: String::new(),
        rigid_live: None,
        rigid_dialog: false,
        rigid_running: false,
        rigid_source: String::new(),
        extensions_dialog: false,
            launcher_dialog: false,
            launcher_panel: blackbird_ui::launcher_panel::LauncherPanel::new(),
        extensions: blackbird_ui::extensions_manager::ExtensionsManager::new("."),
        base_snapshot: Arc::clone(&snap_base),
        overlay_drawn: None,
        extensions_probe: None,
        versioning_dialog: false,
        versioning: blackbird_ui::versioning_panel::VersioningPanel::new("."),
        remote_dialog: false,
        remote: blackbird_ui::remote_panel::RemotePanel::new(),
        phase3_probe: None,
        workspace: blackbird_ui::workspace::Workspace::Model,
        palette: blackbird_ui::workspace::PaletteState::default(),
        actions: blackbird_ui::workspace::default_actions(),
        design: DesignTheme::default(),
        backdrop: BackdropKind::MatchTheme,
        color_grade: ColorGrade::default(),
        design_dirty: false,
        show_left_panel: true,
        show_right_panel: true,
        show_bottom_panel: false,
        bottom_tab: BottomTab::Residuals,
        selected_body: None,
        console_filter: String::new(),
        about_dialog: false,
        start_dialog: false,
        status_notice: None,
            pending_clipboard: None,
        solve_rx: None,
        solve_running: false,
        solve_state: blackbird_ui::solve_panel::ShellSolveState::Idle,
        solve_snapshot: None,
        solve_cancel: blackbird_core::CancelToken::new(),
        solve_status: String::new(),
        last_solve: None,
        action_log: blackbird_ui::solve_panel::ActionLog::new(),
        job_registry: SharedJobRegistry::default(),
        pending_shell_jobs: VecDeque::new(),
        solve_job_id: None,
        demo_job_id: None,
        demo_cancel: blackbird_core::CancelToken::new(),
        tests_job_id: None,
        tests_cancel: blackbird_core::CancelToken::new(),
    };
    // One registry for every heavy owner (PR-36b).
    app.cad_panel.set_job_registry(app.job_registry.clone());
    app.workbench_state
        .set_job_registry(app.job_registry.clone());
    app.extensions.set_job_registry(app.job_registry.clone());
    if let Some(path) = &run_path {
        app.open_run_file(path);
    }
    app
}

/// Slice 2 shell state, proved without a window: dispatching
/// SwitchWorkspace through the one registry path changes the active
/// workspace, CommandPalette opens the palette, and ResetLayout returns
/// to Model with the palette closed and the reset logged.
#[test]
fn dispatch_switches_workspace_opens_palette_and_resets_layout() {
    use blackbird_ui::workspace::{ActionId, Workspace};
    let mut app = test_app(None, None);
    assert_eq!(app.workspace, Workspace::Model);
    app.dispatch_action(ActionId::SwitchWorkspace(Workspace::Solve));
    assert_eq!(app.workspace, Workspace::Solve);
    assert!(app.workspace.show_console());
    app.dispatch_action(ActionId::CommandPalette);
    assert!(app.palette.open);
    app.dispatch_action(ActionId::SwitchWorkspace(Workspace::Agent));
    assert_eq!(app.workspace, Workspace::Agent);
    app.dispatch_action(ActionId::ResetLayout);
    assert_eq!(app.workspace, Workspace::Model);
    assert!(!app.palette.open);
    assert!(app.logs.iter().any(|l| l.contains("Layout reset")));
    // FrameModel runs through the same path without panicking headlessly.
    app.dispatch_action(ActionId::FrameModel);
}

/// Preference changes outside the dialog persist immediately, and a
/// failed save is labelled session-only instead of silently reverting.
#[test]
fn preference_changes_persist_and_failed_save_is_honest() {
    use blackbird_ui::workspace::ActionId;
    let dir = std::env::temp_dir().join(format!(
        "blackbird-ui-prefs-persist-{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("preferences.json");
    let mut app = test_app(None, None);
    app.preferences_path = path.clone();
    app.dispatch_action(ActionId::ToggleTheme);
    app.dispatch_action(ActionId::ZoomIn);
    app.dispatch_action(ActionId::ToggleOutliner);
    let (loaded, warn) = Preferences::load_from(&path);
    assert!(warn.is_none());
    assert_eq!(loaded.theme, app.preferences.theme);
    assert_ne!(loaded.theme, Preferences::default().theme);
    assert_eq!(loaded.ui_scale, app.preferences.ui_scale);
    assert!(loaded.ui_scale > 1.0);
    assert!(!loaded.show_left_panel);

    // Save onto a directory fails: notice must say session-only.
    app.preferences_path = dir.clone();
    assert!(!app.persist_preferences("Theme"));
    let (notice, _) = app.status_notice.clone().expect("failure notice");
    assert!(notice.contains("not saved"), "{notice}");
    assert!(app.logs.iter().any(|l| l.contains("session only")));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn start_here_and_new_model_dispatch_and_dirty_refusal() {
    use blackbird_ui::workspace::ActionId;
    let mut app = test_app(None, None);
    assert!(!app.start_dialog);
    app.dispatch_action(ActionId::StartHere);
    assert!(app.start_dialog);
    assert!(app.any_modal_open());
    // Dirty scene: New must refuse, not discard edits.
    app.demo_scene.case_name = "edited".to_string();
    app.dispatch_action(ActionId::NewAirfoilScene);
    assert_eq!(app.demo_scene.case_name, "edited");
    assert!(app.logs.iter().any(|l| l.contains("New model refused")));
    // Clean scene: New resets to the built-in scene and closes guide.
    app.edit_history.mark_saved(&app.demo_scene.clone());
    app.dispatch_action(ActionId::NewAirfoilScene);
    assert_ne!(app.demo_scene.case_name, "edited");
    assert!(!app.start_dialog);
    assert!(!app.edit_history.is_dirty(&app.demo_scene));
    assert!(app.logs.iter().any(|l| l.contains("New model: built-in NACA 0012")));
}

#[test]
fn any_modal_open_gates_launcher_palette_and_settings() {
    let mut app = test_app(None, None);
    assert!(!app.any_modal_open(), "default app has no modal open");
    app.launcher_dialog = true;
    assert!(app.any_modal_open(), "launcher dialog must gate the gizmo");
    app.launcher_dialog = false;
    app.palette.open();
    assert!(app.any_modal_open(), "command palette must gate the gizmo");
    app.palette.open = false;
    app.settings_dialog = true;
    assert!(app.any_modal_open(), "settings dialog must gate the gizmo");
}

#[test]
fn positional_json_routes_by_content() {
    let run = serde_json::json!({"receipt": {}, "results": {}});
    assert_eq!(classify_positional_json(&run), PositionalKind::Run);
    let project = serde_json::json!({"schema_version": "1", "scene": {}});
    assert_eq!(classify_positional_json(&project), PositionalKind::Project);
    let scene = serde_json::json!({"case_name": "wing", "solver": "vlm"});
    assert_eq!(classify_positional_json(&scene), PositionalKind::Scene);
}

#[test]
fn probe_states_drive_real_ui_state_machine() {
    use blackbird_ui::solve_panel::ShellSolveState;
    let mut app = test_app(None, None);
    app.apply_probe_state("solve-running");
    assert_eq!(app.solve_state, ShellSolveState::Running);
    assert!(app.solve_running);
    assert!(app.solve_status.contains("Solving"));

    app.apply_probe_state("invalid-input");
    assert_eq!(app.solve_state, ShellSolveState::Failed);
    assert!(!app.solve_running);
    assert!(app.solve_status.contains("invalid input"));

    app.apply_probe_state("stale-results");
    assert_eq!(app.solve_state, ShellSolveState::Stale);
    assert!(app.solve_status.contains("STALE"));

    app.apply_probe_state("save-reopen");
    assert!(app.logs.iter().any(|l| l.contains("Saved") || l.contains("Opened") || l.contains("project")));
}

/// Slice F: Solve Current Scene through the registry runs the current
/// scene's real solver (first-flight panel scene here), lands its
/// receipt as the open run for the results panels, and every dispatch
/// is recorded in the agent action log. A second solve while one runs
/// refuses by name instead of queueing silently.
#[test]
fn dispatch_solve_current_scene_runs_the_real_solver_and_logs_actions() {
    use blackbird_ui::workspace::ActionId;
    let mut app = test_app(None, None);
    app.dispatch_action(ActionId::SolveCurrentScene);
    assert!(app.solve_running, "solve worker started");
    assert!(app.solve_status.contains("Solving"), "{}", app.solve_status);
    app.dispatch_action(ActionId::SolveCurrentScene);
    assert!(
        app.solve_status.contains("solve_already_running"),
        "{}",
        app.solve_status
    );
    // Finish the worker headlessly (poll_solve is the frame drain).
    for _ in 0..2000 {
        app.poll_solve();
        if !app.solve_running {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    assert!(!app.solve_running, "solve finished");
    let outcome = app.last_solve.as_ref().expect("solve outcome recorded");
    let h = &outcome.run.receipt.headline_coefficients;
    assert_eq!(outcome.run.receipt.solver, "panel_2d");
    assert!((0.3..0.6).contains(&h.cl), "Cl {} implausible", h.cl);
    assert!(app.run.is_some(), "receipt is the open run");
    assert!(app.matched_scene.is_some(), "solved scene is current");
    assert!(!app.geometry_is_demo, "viewport shows the solved scene");
    let labels: Vec<String> = app
        .action_log
        .newest_first()
        .map(|e| e.line())
        .collect();
    assert!(
        labels.iter().any(|l| l.contains("Solve Current Scene")),
        "{labels:?}"
    );
    assert!(
        labels.iter().any(|l| l.contains("Solve finished")),
        "{labels:?}"
    );
}


#[test]
fn shell_solve_edit_during_solve_ingests_stale_not_current() {
    use blackbird_ui::solve_panel::ShellSolveState;
    use blackbird_ui::workspace::ActionId;
    let mut app = test_app(None, None);
    app.dispatch_action(ActionId::SolveCurrentScene);
    assert_eq!(app.solve_state, ShellSolveState::Running);
    app.demo_scene.operating_point.angle_of_attack_deg += 1.0;
    for _ in 0..2000 { app.poll_solve(); if !app.solve_running { break; }
        std::thread::sleep(std::time::Duration::from_millis(5)); }
    assert_eq!(app.solve_state, ShellSolveState::Stale);
    assert!(app.solve_status.contains("STALE"), "{}", app.solve_status);
    assert!(app.run.is_none(), "stale outcome must not become open run");
    assert!(app.last_solve.is_some(), "outcome retained labelled stale");
}
#[test]
fn shell_solve_cancel_discards_outcome() {
    use blackbird_ui::solve_panel::ShellSolveState;
    use blackbird_ui::workspace::ActionId;
    let mut app = test_app(None, None);
    app.dispatch_action(ActionId::SolveCurrentScene);
    app.dispatch_action(ActionId::CancelSolve);
    assert_eq!(app.solve_state, ShellSolveState::Cancelling);
    for _ in 0..2000 { app.poll_solve(); if !app.solve_running { break; }
        std::thread::sleep(std::time::Duration::from_millis(5)); }
    assert_eq!(app.solve_state, ShellSolveState::Cancelled);
    assert!(app.last_solve.is_none() && app.run.is_none());
}

/// Slice F refusal path: a saved run whose case was never found has no
/// current scene; solving refuses by name and starts no worker, rather
/// than solving the unrelated built-in scene under the run's name.
#[test]
fn solve_with_unmatched_run_refuses_by_name() {
    use blackbird_ui::workspace::ActionId;
    let mut app = test_app(None, None);
    let value = serde_json::json!({
        "receipt": {
            "run_id": "test-run",
            "scene_hash": "0".repeat(64),
            "solver": "panel_2d",
            "solver_version": "0.1.0",
            "seed": 0,
            "host_gpu": "cpu",
            "status": "completed",
            "results_hash": "0".repeat(64),
            "headline_coefficients": {"cl": 0.4, "cd": 0.01, "cm": -0.02, "attached_flow": true}
        },
        "results": {}
    });
    app.run = Some(
        blackbird_ui::run_file::saved_run_from_value("test".to_string(), &value)
            .expect("receipt parses"),
    );
    app.matched_scene = None;
    app.dispatch_action(ActionId::SolveCurrentScene);
    assert!(!app.solve_running, "no worker for a refused solve");
    assert!(
        app.solve_status.contains("run_open_scene_not_found"),
        "{}",
        app.solve_status
    );
    assert!(app.last_solve.is_none(), "no invented outcome");
}

/// PR-36b: one shell registry admits every heavy owner. With the
/// HeavyCpu slot occupied, scene solve / demo / verify / workbench
/// queue FIFO with labelled positions, queued jobs cancel without
/// spawning, and outcomes land in bounded registry history.
#[test]
fn shell_registry_queues_across_owners_and_cancels_queued() {
    use blackbird_ui::solve_panel::ShellSolveState;
    use blackbird_ui::workspace::ActionId;
    let mut app = test_app(None, None);
    assert!(app.cad_panel.job_registry.same_instance(&app.job_registry));
    assert!(app
        .workbench_state
        .job_registry()
        .same_instance(&app.job_registry));
    assert!(app
        .extensions
        .job_registry()
        .same_instance(&app.job_registry));

    // Occupy the single HeavyCpu slot as another owner would.
    let blocker = JobId::next();
    assert_eq!(
        app.job_registry.admit(blocker, JobKind::WorkbenchRun.class()),
        Admission::Running
    );

    app.dispatch_action(ActionId::SolveCurrentScene);
    assert_eq!(app.solve_state, ShellSolveState::Queued);
    assert!(!app.solve_running, "queued solve must not spawn");
    assert_eq!(app.shell_job_queued(JobKind::SceneSolve), Some(1));
    app.cancel_solve();
    assert_eq!(app.solve_state, ShellSolveState::Cancelled);
    assert!(app.shell_job_queued(JobKind::SceneSolve).is_none());
    assert!(app
        .job_registry
        .history()
        .iter()
        .any(|r| r.kind == JobKind::SceneSolve && r.outcome == "cancelled"));

    app.start_demo_suite();
    assert!(!app.demo_running);
    assert_eq!(app.shell_job_queued(JobKind::DemoSuite), Some(1));
    app.start_test_run();
    assert!(!app.tests_running);
    assert_eq!(app.shell_job_queued(JobKind::VerifyGroups), Some(2));
    app.cancel_demo_suite();
    app.cancel_test_run();
    assert_eq!(app.job_registry.queued_count(), 0);

    // Workbench queues behind the same slot through its own owner path.
    app.workbench_state
        .start_job(blackbird_ui::workbench::WorkbenchJobKind::Cad)
        .expect("workbench submit queues");
    assert!(app.workbench_state.job_running().is_none());
    assert!(app.workbench_state.job_queued().is_some());
    assert!(app.workbench_state.cancel_queued_job());

    app.job_registry.finish(blocker);
    assert_eq!(app.job_registry.running_count(), 0);
}

/// The exclusivity of saved-run mode and live mode, proved without
/// a window. The live UVLM stepper runs a fast step and clean stop
/// on CPU, so the test can start it, open a matched saved run, and
/// prove the live solver stops. It then tries to start live mode
/// with the run open and proves the refusal and the untouched view.
/// The no-run case proves a mode change respawns the live solver.
///
/// The app builder needs an egui context. We build the app value
/// only (no window, no GPU surface) so the test proves the state
/// logic. The window wiring is checked with the screenshots.
#[test]
fn mode_exclusivity_and_first_frame_wiring() {
    // Test-only build: the app is only value-built, never in a
    // window. `BlackbirdApp::new` needs an `eframe` context, so
    // this test compiles the app value directly.
    let mut app = test_app(None, None);
    // Live mode runs.
    app.spawn_live_mode(LiveSimMode::UvlmWing, true);
    assert!(app.live_handle.is_some(), "live solver must start");
    assert!(app.live_running, "live flags must read running");
    assert_eq!(app.live_active_mode, Some(LiveSimMode::UvlmWing));
    // The mode change path in `ui` respawns; here it is proved by
    // spawn + stop symmetry. See the note on `test_app`.
    app.stop_live_mode();
    assert!(app.live_handle.is_none(), "stop must drop the handle");
    assert!(!app.live_running, "stop must clear running");
    assert_eq!(app.live_active_mode, None);
    // Opening a saved run stops live mode.
    app.spawn_live_mode(LiveSimMode::UvlmWing, true);
    let run_path = std::path::PathBuf::from(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../target-test-runs/match.json"
    ));
    // Fallback: the repo workspace root run file if present.
    let run_path = if run_path.exists() {
        run_path
    } else {
        std::path::PathBuf::from("C:/bb-target/run_match.json")
    };
    if run_path.exists() {
        app.open_run_file(&run_path);
        assert!(app.run.is_some(), "the matched run must load");
        assert!(app.live_handle.is_none(), "open must stop live mode");
        assert!(!app.geometry_is_demo, "matched geometry must be run geometry");
    } else {
        // No kept run file on this host: prove the stop on a
        // value-built run instead.
        let conn = run_file_from_template();
        app.apply_run(conn);
        assert!(app.run.is_some());
        assert!(app.live_handle.is_none());
    }
    // Starting live mode with a run open is refused.
    let (snap_v, snap_min) = (app.snapshot.version, app.scalar_range.min_val);
    app.spawn_live_mode(LiveSimMode::Poiseuille, true);
    assert!(app.live_handle.is_none(), "refusal must start no solver");
    assert!(
        app.logs.iter().any(|l| l.contains("Live mode not started")),
        "refusal must log the plain line: {:?}",
        app.logs
    );
    assert_eq!(app.snapshot.version, snap_v, "refusal must not touch the view");
    assert_eq!(app.scalar_range.min_val, snap_min);
}

#[test]
fn ui_tier_banner_and_demo_headlines_match_cli() {
    let app = test_app(None, None);
    assert!(app.tier_banner_text.starts_with("Tier: "));
    assert!(!app.tier_banner_text.contains('\n'));
    let suite = run_demo_suite(std::path::Path::new("."), |_| {}).unwrap();
    assert!(suite.all_passed);
    assert_eq!(suite.solvers.len(), 6);
}

/// The stored XFoil point for the first-flight run: NACA 0012 @ 4 deg,
/// Re=1e6. Tests run with the crate dir as cwd, so the `<cwd>/cases`
/// path misses and the lookup must succeed via the matched scene's
/// `base_dir` (the repo root here).
#[test]
fn xfoil_reference_lookup_finds_first_flight_point() {
    let run = run_file_from_template();
    let scene = CaseScene::first_flight_naca0012_scene().unwrap();
    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let matched = MatchedScene {
        scene,
        base_dir: repo_root,
    };
    let (ref_cl, ref_cd, source) =
        xfoil_reference_for_run(&run, Some(&matched)).expect("first-flight point must resolve");
    assert!((ref_cl - 0.44).abs() < 1e-12);
    assert!((ref_cd - 0.0066).abs() < 1e-12);
    assert_eq!(source, "XFoil NACA 0012 @ 4 deg");
    // The template run's measured values pass the verify airfoil gates.
    assert!(rel_err(0.4379, ref_cl).unwrap() <= 0.03);
    assert!(rel_err(0.00667, ref_cd).unwrap() <= 0.10);
}

#[test]
fn xfoil_reference_lookup_returns_none_without_match() {
    let run = run_file_from_template();
    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let scene = CaseScene::first_flight_naca0012_scene().unwrap();
    let matched = MatchedScene {
        scene,
        base_dir: repo_root,
    };
    // Non-panel solver: no reference, even with a matched scene.
    let mut vlm_run = run.clone();
    vlm_run.receipt.solver = "vlm".to_string();
    assert!(xfoil_reference_for_run(&vlm_run, Some(&matched)).is_none());
    // No matched scene at all.
    assert!(xfoil_reference_for_run(&run, None).is_none());
    // Alpha with no stored point (table has 0, 2, 4, 6, 8 deg only).
    let mut other_alpha = run.clone();
    other_alpha.alpha_deg = Some(3.0);
    assert!(xfoil_reference_for_run(&other_alpha, Some(&matched)).is_none());
}

/// F3 nit (b): a project load with an empty stored `test_groups` list
/// applies exactly the fresh-app default — all groups except Live
/// (index 4, slow in release) — so loading a project can never
/// silently re-enable Live. Both paths share `DEFAULT_TEST_SELECTED`.
#[test]
fn empty_test_groups_apply_fresh_app_default_live_off() {
    let live_idx = VerifyGroup::all()
        .iter()
        .position(|g| *g == VerifyGroup::Live)
        .expect("Live must be one of the verify groups");
    assert_eq!(live_idx, 4);
    assert!(
        !DEFAULT_TEST_SELECTED[live_idx],
        "default must leave Live off"
    );
    let mut app = test_app(None, None);
    assert_eq!(app.test_selected, DEFAULT_TEST_SELECTED);
    // Deliberately select everything, then apply an empty list: the
    // result must be the fresh-app default again, Live off.
    app.test_selected = [true; 10];
    app.apply_test_groups(&[]);
    assert_eq!(app.test_selected, DEFAULT_TEST_SELECTED);
    assert!(!app.test_selected[live_idx]);
    // A non-empty list still selects exactly the named groups.
    app.apply_test_groups(&["canonical".to_string(), "live".to_string()]);
    assert!(app.test_selected[live_idx]);
    assert!(app.test_selected[0]);
    assert!(!app.test_selected[1]);
}

/// F3 nit (b) save side: only a selection equal to the fresh-app
/// default is stored as an empty `test_groups`; any other selection
/// — in particular all ten groups with Live on — is stored
/// explicitly, so a save/load round-trip preserves it.
#[test]
fn test_groups_save_load_round_trip_preserves_selection() {
    // Unique per-run directory: a shared one left a stale .bak behind and
    // made the second save fail under Windows file-replacement rules.
    let stamp = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let dir = std::env::temp_dir().join(format!(
        "blackbird_test_groups_roundtrip_{}_{}",
        std::process::id(),
        stamp
    ));
    let _ = std::fs::create_dir_all(&dir);
    let path = dir.join("project.blackbird.json");
    // All ten selected (Live on) must survive save -> load, and the
    // stored list must name all ten groups explicitly.
    let mut app = test_app(None, None);
    app.test_selected = [true; 10];
    app.save_project_file(&path);
    assert!(
        path.is_file(),
        "save_project_file did not write '{}'",
        path.display()
    );
    let stored = Project::load(&path)
        .expect("saved project must load")
        .project
        .settings
        .test_groups;
    assert_eq!(stored.len(), 10);
    assert!(stored.contains(&"live".to_string()));
    let mut loaded = test_app(None, None);
    loaded.open_project_file(&path);
    assert_eq!(loaded.test_selected, [true; 10]);
    // The fresh-app default round-trips as the empty stored list.
    let mut app2 = test_app(None, None);
    assert_eq!(app2.test_selected, DEFAULT_TEST_SELECTED);
    app2.save_project_file(&path);
    let stored_default = Project::load(&path)
        .expect("saved project must load")
        .project
        .settings
        .test_groups;
    assert!(stored_default.is_empty());
    let mut loaded2 = test_app(None, None);
    loaded2.open_project_file(&path);
    assert_eq!(loaded2.test_selected, DEFAULT_TEST_SELECTED);
    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_file(Project::backup_path(&path));
    let _ = std::fs::remove_dir(&dir);
}

/// F3 nit (c): the verify-run root resolves to the open project's
/// directory, not the process CWD. The chain is: parent of the loaded
/// project file, then the default project directory, then `"."`.
#[test]
fn test_run_root_resolution_chain() {
    // Project file in a subdir -> its parent.
    let dir = std::env::temp_dir().join("blackbird_test_run_root");
    let _ = std::fs::create_dir_all(&dir);
    let project_file = dir.join("project.blackbird.json");
    std::fs::write(&project_file, "{}").unwrap();
    assert_eq!(
        BlackbirdApp::resolve_test_run_root(
            project_file.to_str().unwrap(),
            Some("/somewhere/else")
        ),
        dir
    );
    // Missing project file -> default project directory wins.
    assert_eq!(
        BlackbirdApp::resolve_test_run_root(
            dir.join("no-such-project.blackbird.json").to_str().unwrap(),
            Some("/somewhere/else")
        ),
        PathBuf::from("/somewhere/else")
    );
    // Empty project path + default dir set -> default dir.
    assert_eq!(
        BlackbirdApp::resolve_test_run_root("", Some("/somewhere/else")),
        PathBuf::from("/somewhere/else")
    );
    // Both empty -> "." (the old behaviour, kept as last resort).
    assert_eq!(
        BlackbirdApp::resolve_test_run_root("", None),
        PathBuf::from(".")
    );
    assert_eq!(
        BlackbirdApp::resolve_test_run_root("   ", Some("  ")),
        PathBuf::from(".")
    );
    let _ = std::fs::remove_file(&project_file);
    let _ = std::fs::remove_dir(&dir);
}

/// The Named Selections panel (F12) rows come from the scene through
/// `named_selection_rows`: two selections with the right names,
/// targets, and resolved flags, plus the assigned material. An empty
/// scene yields no rows, and the panel shows the plain "no
/// selections" text instead of a table.
#[test]
fn named_selections_panel_rows_from_test_scene() {
    let raw = r#"{"schema_version":"0.1.0","case_name":"f12_fixture","operating_point":{"angle_of_attack_deg":5.0,"reynolds_number":1000000.0},"solver":{"kind":"vlm"},"aircraft":{"name":"trainer","components":[{"name":"main_wing","kind":"wing","params":{"kind":"wing","span_m":10.0,"root_chord_m":1.5,"tip_chord_m":1.0,"thickness_ratio":0.12,"span_stations":9,"chord_points":24}}]},"mesh":{"size_field":{"kind":"uniform","h_max":0.5},"physical_groups":[{"name":"solid","dimension":3}]},"named_selections":[{"name":"solid_sel","target":{"kind":"physical_group","group":"solid"}},{"name":"wing_sel","target":{"kind":"aircraft_component","component":"main_wing"}}],"material_assignments":[{"selection":"solid_sel","material":"Ti-6Al-4V"}]}"#;
    let scene = CaseScene::from_json_str(raw).unwrap();
    let rows = named_selection_rows(&scene);
    assert_eq!(rows.len(), 2);
    assert_eq!(rows[0].name, "solid_sel");
    assert_eq!(rows[0].target_kind, "physical_group");
    assert_eq!(rows[0].target_name, "solid");
    assert!(rows[0].resolved, "row: {:?}", rows[0]);
    assert!(rows[0].reason.is_none());
    assert_eq!(rows[0].material.as_deref(), Some("Ti-6Al-4V"));
    assert_eq!(rows[1].name, "wing_sel");
    assert_eq!(rows[1].target_kind, "aircraft_component");
    assert_eq!(rows[1].target_name, "main_wing");
    assert!(rows[1].resolved, "row: {:?}", rows[1]);
    assert!(rows[1].reason.is_none());
    assert!(rows[1].material.is_none());

    // The empty scene shows the plain "no selections" text.
    let empty = CaseScene::first_flight_naca0012_scene().unwrap();
    assert!(named_selection_rows(&empty).is_empty());
    assert_eq!(SELECTIONS_EMPTY_TEXT, "No named selections in this scene.");
    // The test app opens with the panel closed.
    let app = test_app(None, None);
    assert!(!app.selections_dialog);
}

/// Builds a saved run from the template case directly (test-only).
#[cfg(test)]
fn run_file_from_template() -> SavedRun {
    let scene = CaseScene::first_flight_naca0012_scene().unwrap();
    let hash = scene.canonical_hash().unwrap();
    let foil = Airfoil::naca4("0012", 65).unwrap();
    let cp: Vec<_> = foil
        .points
        .iter()
        .map(|p| blackbird_ui::run_file::CpPoint { x: p[0], cp: -1.2 })
        .collect();
    let value = serde_json::json!({
        "receipt": {
            "run_id": "test-run",
            "scene_hash": hash,
            "solver": "panel_2d",
            "solver_version": "0.1.0",
            "seed": 0,
            "host_gpu": "test",
            "status": "completed",
            "results_hash": "abc",
            "headline_coefficients": {"cl": 0.4379, "cd": 0.00667, "cm": -0.0059, "attached_flow": true}
        },
        "results": {"panel_2d": {"alpha_deg": 4.0, "cp_surface": cp.iter().map(|c| [c.x, c.cp]).collect::<Vec<_>>()}}
    });
    let mut run = blackbird_ui::run_file::saved_run_from_value("test".to_string(), &value).unwrap();
    run.cp_surface = cp;
    run
}

/// Writes one probe log line and names the picture for the step.
fn probe_log(
    probe: &std::path::Path,
    step: &str,
    frame: u32,
    has_run: bool,
    handle: &str,
    ver: u64,
    app: &BlackbirdApp,
) -> PathBuf {
    let state = format!(
        "{step} frame={frame} run={has_run} handle={handle} ver={ver} len={} scale=cp:{:.1}..{:.1} \n",
        app.run_path_text.len(),
        app.scalar_range.min_val, app.scalar_range.max_val
    );
    let _ = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(probe)
        .map(|mut f| {
            use std::io::Write;
            let _ = f.write_all(state.as_bytes());
        });
    let parent = probe.parent().map(|p| p.to_path_buf()).unwrap_or_default();
    parent.join(format!("ui_{step}.png"))
}

#[cfg(test)]
mod aircraft_geometry_tests {
    use super::*;

    fn scene_with(json: &str) -> CaseScene {
        serde_json::from_str(json).expect("scene parses")
    }

    /// The viewport must take a scene's stated cloud speed at face value.
    ///
    /// It used to map `0` to the built-in 10 m/s, because a plain `f64` could not
    /// say "not set". A scene with calm air therefore animated a shadow moving at
    /// 10 m/s - the view contradicting its own weather block, with no note.
    #[test]
    fn a_scene_that_states_still_air_gets_still_air() {
        let calm = scene_with(
            r#"{"schema_version":"0.1.0","case_name":"calm","operating_point":{"angle_of_attack_deg":2.0,"reynolds_number":1000000.0},
               "lighting":{"cloud_cover":0.6,"cloud_advection_m_s":0.0,"cloud_wavelength_m":250.0}}"#,
        );
        let (light, _note) = lighting_from_scene(&calm);
        assert_eq!(light.cloud_advection_m_s, 0.0, "stated 0 must stay 0");
        assert_eq!(light.cloud_wavelength_m, 250.0);
        assert_eq!(light.cloud_cover, 0.6);
        // With no advection the pattern must not move at all: the phase term is
        // the only clock, so a frozen pattern is the correct answer here.
        let a = light.cloud_shadow(120.0, 0.0);
        let mut later = light;
        later.time_s = 600.0;
        assert_eq!(a, later.cloud_shadow(120.0, 0.0), "still air must not drift");

        // A scene that says nothing keeps the built-in light, unchanged.
        let silent = scene_with(
            r#"{"schema_version":"0.1.0","case_name":"silent","operating_point":{"angle_of_attack_deg":2.0,"reynolds_number":1000000.0},
               "lighting":{"cloud_cover":0.6}}"#,
        );
        let (light, _note) = lighting_from_scene(&silent);
        assert_eq!(
            light.cloud_advection_m_s,
            blackbird_ui::viewport::Lighting::default().cloud_advection_m_s
        );
        assert_eq!(light.cloud_cover, 0.6);
    }

    /// The clouds must drift at the wind the solve used.
    ///
    /// These were unrelated: `scene_run` solved the turbulence a scene declared
    /// while the shadow overhead moved at `lighting.cloud_advection_m_s` or the
    /// built-in 10 m/s, so the view showed weather the solve was not using. A
    /// scene that states `wind` now drifts its clouds at that wind's mean speed
    /// at the flight height, an explicit `lighting.cloud_advection_m_s` still
    /// overrides it, and the wind's `length_scale_m` is never read as a cloud
    /// wavelength.
    #[test]
    fn the_clouds_drift_at_the_wind_the_solve_used() {
        // 10 m/s at 10 m, power law alpha 0.14, no lighting block at all. The
        // scene states 30 m, so (30/10)^0.14 = 1.1607 puts the wind at 11.607.
        let windy = scene_with(
            r#"{"schema_version":"0.1.0","case_name":"windy",
"operating_point":{"angle_of_attack_deg":3.0,"reynolds_number":1000000.0},
"flight_height_m":30.0,
"wind":{"mean_speed_m_s":10.0,"direction_deg":200.0,"flight_height_m":30.0}}"#,
        );
        let (light, note) = lighting_from_scene(&windy);
        let expect = 10.0 * (30.0_f64 / 10.0).powf(0.14);
        assert!(
            (light.cloud_advection_m_s as f64 - expect).abs() < 1e-3,
            "cloud drift {} m/s, the wind at 30 m is {expect:.3} m/s",
            light.cloud_advection_m_s
        );
        let note = note.expect("the drift source is stated");
        assert!(note.contains("scene's wind"), "{note}");
        assert!(note.contains("heading"), "the heading source must be stated: {note}");
        // Direction 200 deg blows *from* 200, so the pattern travels toward 20.
        let expect_bearing = blackbird_ui::viewport::Lighting::bearing_from_wind(200.0);
        assert!(
            (light.cloud_bearing_deg - expect_bearing).abs() < 1e-4,
            "cloud heading {} deg, wind from 200 deg travels toward {expect_bearing} deg",
            light.cloud_bearing_deg
        );
        assert!(note.contains("20.0 deg"), "{note}");
        // The pattern really is rotated: the shadow at a point far off the
        // default diagonal's crest must differ from the same point under the
        // default heading. A cloud cover is stated because a clear sky is 1.0
        // everywhere whatever the bearing.
        let mut covered = light;
        covered.cloud_cover = 0.8;
        let mut default_heading = covered;
        default_heading.cloud_bearing_deg = blackbird_ui::viewport::Lighting::default().cloud_bearing_deg;
        // (2000, 0) is ~91 m further along the 20 deg bearing than along the
        // 26.565 deg diagonal: ~0.23 of the 400 m wavelength, so the two phases
        // cannot coincide.
        let (along_wind, along_default) = (covered.pattern_coordinates(2000.0, 0.0).0, default_heading.pattern_coordinates(2000.0, 0.0).0);
        assert!(
            (along_wind - along_default).abs() > 80.0,
            "the two bearings must project (2000, 0) at a different along-distance: {along_wind} vs {along_default}"
        );
        assert!(
            (covered.cloud_shadow(2000.0, 0.0) - default_heading.cloud_shadow(2000.0, 0.0)).abs() > 1e-3,
            "the wind bearing must rotate the pattern, not only be recorded: {} vs {}",
            covered.cloud_shadow(2000.0, 0.0),
            default_heading.cloud_shadow(2000.0, 0.0)
        );

        // The Dryden length scale is a gust statistic, not a cloud size.
        assert_ne!(
            light.cloud_wavelength_m,
            windy.wind.as_ref().unwrap().length_scale_m as f32,
            "the turbulence length scale must not become the cloud wavelength"
        );

        // A stated lighting advection wins over the wind: a render override is a
        // decision the case made on purpose.
        let both = scene_with(
            r#"{"schema_version":"0.1.0","case_name":"both",
"operating_point":{"angle_of_attack_deg":3.0,"reynolds_number":1000000.0},
"flight_height_m":30.0,
"wind":{"mean_speed_m_s":10.0,"direction_deg":200.0,"flight_height_m":30.0},
"lighting":{"cloud_cover":0.5,"cloud_advection_m_s":2.5}}"#,
        );
        let (light, note) = lighting_from_scene(&both);
        assert_eq!(light.cloud_advection_m_s, 2.5, "the override must win");
        assert!(
            note.expect("the override is reported").contains("overrides"),
            "the log must say which number was used"
        );

        // A scene with no wind keeps the built-in drift and heading, and says
        // nothing.
        let still = scene_with(
            r#"{"schema_version":"0.1.0","case_name":"still",
"operating_point":{"angle_of_attack_deg":3.0,"reynolds_number":1000000.0},
"lighting":{"cloud_cover":0.5}}"#,
        );
        let (light, note) = lighting_from_scene(&still);
        assert_eq!(
            light.cloud_advection_m_s,
            blackbird_ui::viewport::Lighting::default().cloud_advection_m_s
        );
        assert_eq!(
            light.cloud_bearing_deg,
            blackbird_ui::viewport::Lighting::default().cloud_bearing_deg
        );
        assert!(note.is_none(), "no wind, no claim: {note:?}");
    }

    #[test]
    fn the_display_wing_span_comes_from_the_scene_assembly() {
        // No assembly: the documented 2 m display aid, tessellated by span.
        let bare = scene_with(
            r#"{"schema_version":"0.1.0","case_name":"bare",
                "operating_point":{"angle_of_attack_deg":4.0,"reynolds_number":1e6}}"#,
        );
        let (wing, note) = display_wing(&bare, ColorMap::Viridis);
        let (span, panels) = (wing.span_m, wing.span_panels);
        assert!((span - 2.0).abs() < 1.0e-6, "span {span}");
        assert!(note.is_none(), "a bare scene is the documented display aid");
        assert_eq!(
            panels,
            (2.0_f32 / blackbird_ui::mesh_field::DISPLAY_SPAN_SEGMENT_M).round() as usize
        );

        // With an assembly the wing's own span is used, so the 3D view is the
        // model rather than a fixed sheet.
        let with_wing = scene_with(
            r#"{"schema_version":"0.1.0","case_name":"wing",
                "operating_point":{"angle_of_attack_deg":4.0,"reynolds_number":1e6},
                "aircraft":{"name":"trainer","components":[
                  {"name":"main_wing","kind":"wing","params":{
                     "kind":"wing","span_m":16.0,"root_chord_m":1.5,"tip_chord_m":1.0,
                     "thickness_ratio":0.12,"span_stations":18,"chord_points":24}}]}}"#,
        );
        let (wing, note) = display_wing(&with_wing, ColorMap::Viridis);
        let (span, panels) = (wing.span_m, wing.span_panels);
        assert!((span - 16.0).abs() < 1.0e-6, "span {span}");
        assert!(note.is_none(), "the assembly's own planform is usable");
        // The chords come from the assembly, so the drawn sheet is the model.
        assert!((wing.root_chord_m - 1.5).abs() < 1.0e-6, "root {}", wing.root_chord_m);
        assert!((wing.tip_chord_m - 1.0).abs() < 1.0e-6, "tip {}", wing.tip_chord_m);
        assert_eq!(
            panels,
            (16.0_f32 / blackbird_ui::mesh_field::DISPLAY_SPAN_SEGMENT_M).round() as usize
        );
    }

    #[test]
    fn the_display_resolution_follows_the_span_not_the_solver_panel_count() {
        // The trainer solves nine VLM panels across 10 m. Those panels are a
        // solver count, and drawing them as the display's span segments gave
        // nine 1.11 m strips — the faceted wing. The display now targets a
        // segment length instead, so two wings with very different panel
        // counts come out equally smooth and the same size comes out the same.
        let make = |stations: usize, span_m: f64| {
            let json = format!(
                r#"{{"schema_version":"0.1.0","case_name":"w",
                    "operating_point":{{"angle_of_attack_deg":4.0,"reynolds_number":1e6}},
                    "aircraft":{{"name":"n","components":[
                      {{"name":"main_wing","kind":"wing","params":{{
                         "kind":"wing","span_m":{span_m},"root_chord_m":1.5,"tip_chord_m":1.0,
                         "thickness_ratio":0.12,"span_stations":{stations},"chord_points":24}}}}]}}}}"#
            );
            display_wing(&scene_with(&json), ColorMap::Viridis).0.span_panels
        };
        let coarse_panels = make(9, 10.0);
        let fine_panels = make(80, 10.0);
        assert_eq!(
            coarse_panels, fine_panels,
            "the display resolution must not follow the solver's panel count"
        );
        let segment = 10.0 / coarse_panels as f32;
        assert!(
            (segment - blackbird_ui::mesh_field::DISPLAY_SPAN_SEGMENT_M).abs() < 0.01,
            "segment {segment} m"
        );
        // A 300 mm model gets about the same segment length, not 32 panels.
        let tiny = make(9, 0.30);
        assert!(tiny >= 4);
    }

    #[test]
    fn an_absurd_span_is_capped_to_what_the_mesher_accepts() {
        let scene = scene_with(
            r#"{"schema_version":"0.1.0","case_name":"huge",
                "operating_point":{"angle_of_attack_deg":0.0,"reynolds_number":1e6},
                "aircraft":{"name":"huge","components":[
                  {"name":"w","kind":"wing","params":{
                     "kind":"wing","span_m":5000.0,"root_chord_m":1.0,"tip_chord_m":1.0,
                     "thickness_ratio":0.12,"span_stations":9,"chord_points":12}}]}}"#,
        );
        let panels = display_wing(&scene, ColorMap::Viridis).0.span_panels;
        assert_eq!(panels, blackbird_ui::mesh_field::MAX_DISPLAY_SPAN_PANELS);
    }

    #[test]
    fn sweep_and_dihedral_reach_the_display_sheet() {
        // A swept, raised trainer: the display must draw both, because the view
        // otherwise showed an unswept flat wing for the model the scene names.
        let scene = scene_with(
            r#"{"schema_version":"0.1.0","case_name":"swept",
                "operating_point":{"angle_of_attack_deg":4.0,"reynolds_number":1e6},
                "aircraft":{"name":"swept","components":[
                  {"name":"main_wing","kind":"wing","params":{
                     "kind":"wing","span_m":10.0,"root_chord_m":1.5,"tip_chord_m":1.0,
                     "sweep_deg":25.0,"dihedral_deg":5.0,
                     "thickness_ratio":0.12,"span_stations":9,"chord_points":24}}]}}"#,
        );
        let (wing, _) = display_wing(&scene, ColorMap::Viridis);
        assert!((wing.sweep_deg - 25.0).abs() < 1.0e-5, "sweep {}", wing.sweep_deg);
        assert!((wing.dihedral_deg - 5.0).abs() < 1.0e-5, "dihedral {}", wing.dihedral_deg);

        // An older scene carries no angles, so it stays unswept and flat.
        let old = scene_with(
            r#"{"schema_version":"0.1.0","case_name":"old",
                "operating_point":{"angle_of_attack_deg":4.0,"reynolds_number":1e6},
                "aircraft":{"name":"old","components":[
                  {"name":"main_wing","kind":"wing","params":{
                     "kind":"wing","span_m":10.0,"root_chord_m":1.5,"tip_chord_m":1.0,
                     "thickness_ratio":0.12,"span_stations":9,"chord_points":24}}]}}"#,
        );
        let (wing, _) = display_wing(&old, ColorMap::Viridis);
        assert_eq!(wing.sweep_deg, 0.0);
        assert_eq!(wing.dihedral_deg, 0.0);
    }

    #[test]
    fn project_save_load_round_trip_through_the_app() {
        // F1 at the UI layer: core `Project` has its own tests, but
        // `open_project_file` / `save_project_file` — the methods the
        // Project menu actually calls — had none. The round trip must
        // preserve the scene and the view state, and a missing file
        // must log an actionable error instead of crashing or
        // silently keeping the demo scene.
        let dir = std::env::temp_dir().join("blackbird_ui_project_roundtrip");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("roundtrip.blackbird.json");

        let mut app = test_app(None, None);
        app.colormap = ColorMap::Turbo;
        app.camera.distance = 5.0;
        app.save_project_file(&path);
        assert!(path.is_file(), "save must write the file");
        assert!(
            app.logs.iter().any(|l| l.contains("Saved project")),
            "save must log: {:?}",
            app.logs
        );

        let mut other = test_app(None, None);
        other.open_project_file(&path);
        assert_eq!(other.demo_scene.case_name, app.demo_scene.case_name);
        assert_eq!(other.colormap, ColorMap::Turbo, "the saved colormap must come back");
        assert!(
            (other.camera.distance - 5.0).abs() < 1e-5,
            "the saved camera distance must come back: {}",
            other.camera.distance
        );
        assert!(
            other.logs.iter().any(|l| l.contains("Opened project")),
            "open must log: {:?}",
            other.logs
        );

        // Missing file: actionable log, demo scene untouched.
        let mut third = test_app(None, None);
        let missing = dir.join("no_such_project.blackbird.json");
        third.open_project_file(&missing);
        assert!(
            third.logs.iter().any(|l| l.contains("Could not open project")),
            "missing file must log: {:?}",
            third.logs
        );
        assert!(third.geometry_is_demo, "a failed open must keep the demo scene");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn ui_state_round_trip_preserves_the_view() {
        // F2 at the UI layer: `current_ui_state` / `apply_ui_state`
        // had no test, so a renamed colormap string or a dropped field
        // would silently reset the view on project load.
        let mut app = test_app(None, None);
        app.camera.azimuth_rad = 1.1;
        app.camera.elevation_rad = 0.3;
        app.camera.distance = 5.0;
        app.colormap = ColorMap::Turbo;
        app.clip_enabled = true;
        app.clip_z = 0.5;
        app.live_mode = LiveSimMode::CylinderLbm;
        let state = app.current_ui_state();
        let mut other = test_app(None, None);
        other.apply_ui_state(&state);
        assert!((other.camera.azimuth_rad - 1.1).abs() < 1e-5);
        assert!((other.camera.elevation_rad - 0.3).abs() < 1e-5);
        assert!((other.camera.distance - 5.0).abs() < 1e-5);
        assert_eq!(other.colormap, ColorMap::Turbo);
        assert!(other.clip_enabled);
        assert!((other.clip_z - 0.5).abs() < 1e-5);
        assert_eq!(other.live_mode, LiveSimMode::CylinderLbm);
    }

    #[test]
    fn load_materials_with_a_missing_directory_reports_the_directory() {
        // F4 at the UI layer: `load_materials` with a bad directory
        // must leave an error naming the directory the user can fix,
        // not an empty list with no explanation.
        let mut app = test_app(None, None);
        app.materials_dir_text = "/definitely/not/a/materials/dir".to_string();
        app.load_materials();
        assert!(app.materials.is_empty());
        let err = app
            .materials_error
            .as_ref()
            .expect("a missing materials directory must report an error");
        assert!(err.contains("/definitely/not/a/materials/dir"), "{err}");
    }
}

#[cfg(test)]
mod png_tests {
    use super::*;

    #[test]
    fn png_writer_emits_real_png_signature() {
        let dir = std::env::temp_dir();
        let path = dir.join("blackbird_png_sig_test.png");
        let rgba = [255u8, 0, 0, 255];
        write_rgba_png(&path, 1, 1, &rgba).unwrap();
        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(&bytes[0..8], &[0x89, b'P', b'N', b'G', 0x0d, 0x0a, 0x1a, 0x0a]);
        assert_eq!(&bytes[12..16], b"IHDR");
        let _ = std::fs::remove_file(&path);
    }
}

#[cfg(test)]
mod screenshot_size_tests {
    use super::*;

    /// Item 20 (screenshot size + legend): the stated size is parsed as
    /// the non-uniform size it claims to be (320x200 is not square), and
    /// it round-trips through the same parser the CLI uses.
    #[test]
    fn screenshot_size_parses_a_non_uniform_size() {
        let (w, h) = parse_screenshot_size("320x200");
        assert_eq!((w, h), (320, 200));
        assert_ne!(w, h, "the gate size must be non-uniform");
        assert_eq!(parse_screenshot_size(" 1024 x 768 "), (1024, 768));
        assert_eq!(parse_screenshot_size("640x640"), (640, 640), "a square size is the caller's choice");
    }

    /// The legend text a capture carries: on the screenshot path the
    /// stress-strain chart's key is drawn above the axes, so the rows
    /// exist as data before any pixel is taken. This pins that the
    /// chart the materials panel shows on the capture path produces
    /// non-empty legend labels including the yield and ultimate rows —
    /// the two rows a reader needs to interpret the picture.
    #[test]
    fn capture_chart_carries_legend_text() {
        use blackbird_ui::styled_plot::stress_strain_chart;
        use blackbird_structures::StressStrainCurve;
        let curve =
            StressStrainCurve::from_numbers(71.7e9, 503e6, 572e6, Some(0.11), 120).unwrap();
        let chart = stress_strain_chart(&curve);
        let rows = chart.legend_data();
        assert!(!rows.is_empty(), "a capture without legend rows loses its key");
        let labels: Vec<&str> = rows.iter().map(|r| r.label.as_str()).collect();
        assert!(labels.contains(&"yield"), "legend must name yield: {labels:?}");
        assert!(labels.contains(&"ultimate"), "legend must name ultimate: {labels:?}");
        assert!(labels.iter().all(|l| !l.is_empty()), "no empty legend label");
    }
}

#[cfg(test)]
mod extensions_probe_tests {
    use super::*;
    use blackbird_ui::extensions_manager::{compose_overlays, ExtensionsManager};
    use blackbird_ui::mesh_field::ColorMap;

    /// The fixture the `--extensions-probe` writes boots under the standard
    /// profile, marks the registry `MODDED`, draws one triangle over the
    /// first-flight scene, never enters picking, and a reload with moved
    /// geometry (same vertex count) changes the composite while the base
    /// snapshot stays bit-identical.
    #[test]
    fn the_probe_fixture_marks_modded_draws_an_overlay_and_leaves_picking_alone() {
        let base_dir = std::env::var_os("CARGO_TARGET_TMPDIR")
            .map(PathBuf::from)
            .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/tmp"));
        let root = base_dir.join(format!("bb-ui-ext-probe-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let (base, _scene, _range) = first_flight_snapshot(ColorMap::Viridis);
        let base_fp = snapshot_fingerprint(&base);
        let base_pick = base.pick_positions.len();
        let base_mesh = base.mesh_vertices.len();

        write_extensions_probe_mod(&root, base.bbox_min, base.bbox_max, 0.0)
            .expect("write fixture");
        let mut manager = ExtensionsManager::new(&root);
        manager.ensure_booted();
        assert_eq!(manager.loaded_count(), 1, "standard boot loads the fixture");
        assert!(manager.modded(), "the fixture's override marks the registry modded");
        assert_eq!(manager.overlays().len(), 1);

        let composed = compose_overlays(&base, manager.overlays(), ColorMap::Viridis, base.version + 1);
        let composed_fp = snapshot_fingerprint(&composed);
        assert_eq!(composed.version, base.version + 1, "the caller's version is installed");
        assert_ne!(composed_fp, base_fp, "the overlay changes the composite");
        assert_eq!(composed.mesh_vertices.len(), base_mesh + 3, "one overlay triangle");
        assert_eq!(
            composed.pick_positions.len(),
            base_pick,
            "picking never enters overlays"
        );
        assert_eq!(composed.pick_tris.len(), base.pick_tris.len());
        assert_eq!(composed.pick_cp.len(), base.pick_cp.len());
        // A ray through the overlay's own centroid on the side away from the
        // wing: the base snapshot misses (positive control), and so does the
        // composite, even though the triangle sits on the ray. Picking reads
        // `pick_tris`, which never gains an overlay vertex.
        let ray_through_overlay = |snap: &DisplaySnapshot, p: &[[f32; 3]]| {
            let (a, b, c) = (
                glam::Vec3::from_array(p[0]),
                glam::Vec3::from_array(p[1]),
                glam::Vec3::from_array(p[2]),
            );
            let centroid = (a + b + c) / 3.0;
            let mut n = (b - a).cross(c - a).normalize_or(glam::Vec3::Y);
            if n.y < 0.0 {
                n = -n;
            }
            // Start just under the triangle and go up through its centroid;
            // the wing lies below, so a hit could only be the overlay.
            blackbird_ui::mesh_field::probe_mesh(
                snap,
                centroid - n * 0.01,
                n,
            )
        };
        assert!(
            ray_through_overlay(&base, &manager.overlays()[0].output.positions).is_none(),
            "positive control: the base wing is not on the ray"
        );
        assert!(
            ray_through_overlay(&composed, &manager.overlays()[0].output.positions).is_none(),
            "an overlay must never answer a pick"
        );
        assert_eq!(
            snapshot_fingerprint(&base),
            base_fp,
            "composing must not mutate the base snapshot"
        );

        manager.unload(PROBE_EXT_ID);
        assert!(!manager.modded());
        assert!(manager.overlays().is_empty());
        assert!(manager.overlay_key().is_none());
        // The app's `sync_overlay_snapshot` returns the base `Arc` when no
        // overlay is loaded; at the compose level an empty overlay set at the
        // base's own version is also bit-identical to the base.
        let restored = compose_overlays(&base, manager.overlays(), ColorMap::Viridis, base.version);
        assert_eq!(snapshot_fingerprint(&restored), base_fp);
        assert_eq!(restored.version, base.version);
        assert_eq!(restored.mesh_vertices.len(), base_mesh);
        assert_eq!(restored.pick_positions.len(), base_pick);
        assert_eq!(restored.bbox_min, base.bbox_min);
        assert_eq!(restored.bbox_max, base.bbox_max);
        assert_eq!(
            snapshot_fingerprint(&base),
            base_fp,
            "the base snapshot is still bit-identical after unload"
        );

        // Rewriting the pack with moved geometry (same vertex count) and
        // reloading must change the composed picture.
        write_extensions_probe_mod(&root, base.bbox_min, base.bbox_max, 0.35)
            .expect("rewrite fixture");
        manager.reload(PROBE_EXT_ID);
        assert_eq!(manager.overlays().len(), 1);
        assert!(manager.modded());
        let moved = compose_overlays(&base, manager.overlays(), ColorMap::Viridis, base.version + 2);
        assert_eq!(moved.mesh_vertices.len(), base_mesh + 3);
        assert_eq!(moved.pick_positions.len(), base_pick);
        assert_ne!(
            snapshot_fingerprint(&moved),
            composed_fp,
            "a reload with moved geometry must change the composite"
        );
        assert!(
            ray_through_overlay(&moved, &manager.overlays()[0].output.positions).is_none(),
            "the reloaded overlay still answers no pick"
        );
        // Unloading after the reload restores the base bit-identically.
        manager.unload(PROBE_EXT_ID);
        assert!(!manager.modded());
        assert!(manager.overlays().is_empty());
        let restored_after_reload =
            compose_overlays(&base, manager.overlays(), ColorMap::Viridis, base.version);
        assert_eq!(snapshot_fingerprint(&restored_after_reload), base_fp);
        assert_eq!(
            snapshot_fingerprint(&base),
            base_fp,
            "the base snapshot is unchanged by load, reload and unload"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn the_probe_project_is_named_from_the_log_stem() {
        let p = extensions_probe_project(Path::new("target/tmp/probe a.b.json"));
        assert_eq!(
            p.file_name().unwrap().to_string_lossy(),
            "extensions_probe_project_probe_a_b"
        );
    }
}
#[cfg(test)]
mod live_mod_tests {
    use super::*;
    use blackbird_ui::extensions_manager::ExtensionsManager;

    /// A Rune module that speaks the `live_stepper` protocol (Mods.md §3.4):
    /// `describe` reports `dt_s` 0.01 and an initial state, `step` advances
    /// `x` by `dt_s * (2 + aoa)`, and `apply_parameter_update` stores a new
    /// `aoa` and reports the boundary-condition event.
    const RUNE_LIVE_STEPPER: &str = r##"
pub fn main() {
    let req = json::parse(BB_EXT_ARGS);
    let op = req.get("op").unwrap();
    if op == "describe" {
        #{
            "name": "ui_line",
            "dt_s": 0.01,
            "state": #{ "x": 0.0, "aoa": 0.0 }
        }
    } else if op == "step" {
        let state = req.get("state").unwrap();
        let x = state.get("x").unwrap();
        let aoa = state.get("aoa").unwrap();
        let dt = req.get("dt_s").unwrap();
        let nx = x + dt * (2.0 + aoa);
        #{
            "state": #{ "x": nx, "aoa": aoa },
            "monitors": #{
                "residual_or_error": dt,
                "primary_metric": nx,
                "secondary_metric": aoa,
                "mass_or_energy": 1.0
            },
            "field": #{ "ScalarTrace": #{ "label": "ui_line", "primary": nx, "secondary": aoa } }
        }
    } else {
        let state = req.get("state").unwrap();
        let x = state.get("x").unwrap();
        let old_aoa = state.get("aoa").unwrap();
        let update = req.get("update").unwrap();
        let new_aoa = match update.get("AoA") {
            Some(v) => v,
            None => old_aoa
        };
        #{
            "state": #{ "x": x, "aoa": new_aoa },
            "events": [#{
                "sim_time_s": req.get("sim_time_s").unwrap(),
                "parameter": "aoa",
                "old_value": old_aoa,
                "new_value": new_aoa
            }]
        }
    }
}
"##;

    fn live_test_root(name: &str) -> PathBuf {
        let base_dir = std::env::var_os("CARGO_TARGET_TMPDIR")
            .map(PathBuf::from)
            .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/tmp"));
        let root = base_dir.join(format!("bb-ui-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        root
    }

    /// Writes a Rune `live_stepper` fixture, additive or overriding the
    /// `builtin.poiseuille` slot.
    fn write_rune_live_mod(
        root: &Path,
        id: &str,
        target: Option<&str>,
    ) -> Result<(), String> {
        let dir = root.join("extensions").join(id);
        std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let cap = match target {
            Some(t) => serde_json::json!({
                "kind": "live_stepper",
                "id": format!("{id}.main"),
                "mode": "override",
                "target": t,
                "priority": 0,
                "description": "UI live-mode test fixture"
            }),
            None => serde_json::json!({
                "kind": "live_stepper",
                "id": format!("{id}.main"),
                "mode": "add",
                "description": "UI live-mode test fixture"
            }),
        };
        let manifest = serde_json::json!({
            "schema_version": "0.1.0",
            "abi_version": 1,
            "id": id,
            "name": id,
            "version": "0.1.0",
            "description": "Mods.md P2-1 UI live-mode fixture",
            "backend": "rune",
            "entry": "mod.rn",
            "capabilities": [cap],
            "license": "MIT OR Apache-2.0"
        });
        std::fs::write(
            dir.join("extension.json"),
            serde_json::to_string_pretty(&manifest).map_err(|e| e.to_string())?,
        )
        .map_err(|e| e.to_string())?;
        std::fs::write(dir.join("mod.rn"), RUNE_LIVE_STEPPER).map_err(|e| e.to_string())?;
        Ok(())
    }

    fn wait_for_live_step(app: &mut BlackbirdApp, want: usize) {
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(20);
        loop {
            let (mons, err) = {
                let h = app.live_handle.as_ref().expect("live handle");
                (h.poll_monitors(), h.last_error())
            };
            app.live_monitors.extend(mons);
            if app.live_monitors.iter().any(|m| m.step_index >= want) {
                return;
            }
            if let Some(err) = err {
                panic!("live mod stepper failed before step {want}: {err}");
            }
            assert!(
                std::time::Instant::now() < deadline,
                "timed out waiting for the live mod stepper to reach step {want}"
            );
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
    }

    /// Gate P2-1 at the UI layer: a loaded mod `live_stepper` is offered in
    /// `live_steppers`, selected as `live_mod` and started on the live
    /// handle with the mod's own `dt_s`; unloading the mod reconciles the
    /// selection back to the builtin mode and the builtin stepper spawns.
    #[test]
    fn a_mod_live_stepper_is_selected_and_unload_returns_to_the_builtin() {
        let root = live_test_root("live-mod");
        write_rune_live_mod(&root, "user.ui.live", None).expect("write rune fixture");
        let mut app = test_app(None, None);
        app.live_mode = LiveSimMode::Poiseuille;
        app.extensions = ExtensionsManager::new(&root);
        app.extensions.ensure_booted();

        let choices = app.extensions.live_steppers().to_vec();
        assert_eq!(choices.len(), 1, "{choices:?}");
        let choice = &choices[0];
        assert_eq!(choice.ext_id, "user.ui.live");
        assert_eq!(choice.address, "live_stepper:user.ui.live.main");
        let label = format!(
            "Mod: {} ({})",
            choice.ext_id,
            choice.address.rsplit(':').next().unwrap_or(&choice.address)
        );
        app.live_mod = Some(LiveModMode {
            address: choice.address.clone(),
            label,
        });

        app.spawn_live_selection(true);
        assert!(app.live_handle.is_some(), "the mod worker must start");
        assert!(app.live_running);
        assert_eq!(app.live_active_mod.as_deref(), Some("live_stepper:user.ui.live.main"));
        assert_eq!(app.live_active_mode, None);
        assert!(
            (app.live_dt_s - 0.01).abs() < 1e-12,
            "the mod's describe dt_s must pace the accumulator: {}",
            app.live_dt_s
        );
        wait_for_live_step(&mut app, 1);
        let first = app
            .live_monitors
            .iter()
            .find(|m| m.step_index == 1)
            .expect("step 1 monitor");
        assert!(
            (first.primary_metric - 0.02).abs() < 1e-9,
            "the mod's own arithmetic: expected 0.02, got {}",
            first.primary_metric
        );

        app.extensions.unload("user.ui.live");
        assert!(app.extensions.live_steppers().is_empty());
        let respawn = app
            .reconcile_live_selection(true)
            .expect("unloading the running mod must request a respawn");
        assert!(respawn, "the running session must keep running on the builtin");
        assert!(app.live_mod.is_none(), "the stale mod selection is cleared");
        assert!(app
            .logs
            .iter()
            .any(|l| l.contains("no longer loaded") && l.contains("Poiseuille")));
        app.spawn_live_selection(respawn);
        assert!(app.live_handle.is_some(), "the builtin stepper must start");
        assert_eq!(app.live_active_mod, None, "no mod answers the builtin now");
        assert_eq!(app.live_active_mode, Some(LiveSimMode::Poiseuille));
        assert!(
            (app.live_dt_s - 0.001).abs() < 1e-12,
            "the builtin's own dt_s: {}",
            app.live_dt_s
        );
        assert!(app.live_running);
        // Reconciling an aligned selection asks for no respawn.
        assert_eq!(app.reconcile_live_selection(true), None);
        app.stop_live_mode();
        let _ = std::fs::remove_dir_all(&root);
    }

    /// A mod overriding `live_stepper:builtin.poiseuille` is what the
    /// builtin Poiseuille mode runs while loaded; unloading it makes the same
    /// mode run the first-party stepper again.
    #[test]
    fn a_mod_override_of_a_builtin_live_slot_runs_then_unload_restores_the_builtin() {
        let root = live_test_root("live-override");
        write_rune_live_mod(
            &root,
            "user.ui.override",
            Some("live_stepper:builtin.poiseuille"),
        )
        .expect("write rune fixture");
        let mut app = test_app(None, None);
        app.live_mode = LiveSimMode::Poiseuille;
        app.extensions = ExtensionsManager::new(&root);
        app.extensions.ensure_booted();
        assert_eq!(
            app.extensions.edited_live_stepper("builtin.poiseuille").as_deref(),
            Some("live_stepper:builtin.poiseuille")
        );

        app.spawn_live_selection(true);
        assert_eq!(app.live_active_mode, Some(LiveSimMode::Poiseuille));
        assert_eq!(
            app.live_active_mod.as_deref(),
            Some("live_stepper:builtin.poiseuille"),
            "the builtin mode runs the overriding mod while it is loaded"
        );
        assert!((app.live_dt_s - 0.01).abs() < 1e-12);
        wait_for_live_step(&mut app, 1);

        app.extensions.unload("user.ui.override");
        assert_eq!(
            app.extensions.edited_live_stepper("builtin.poiseuille"),
            None
        );
        let respawn = app
            .reconcile_live_selection(true)
            .expect("unloading the override must request a respawn");
        assert!(respawn);
        assert!(app
            .logs
            .iter()
            .any(|l| l.contains("Mod override of Poiseuille Channel (CPU LBM) unloaded")));
        app.spawn_live_selection(respawn);
        assert_eq!(app.live_active_mode, Some(LiveSimMode::Poiseuille));
        assert_eq!(app.live_active_mod, None, "the builtin stepper runs again");
        assert!((app.live_dt_s - 0.001).abs() < 1e-12);
        assert!(app.live_handle.is_some());
        app.stop_live_mode();
        let _ = std::fs::remove_dir_all(&root);
    }
}

#[cfg(test)]
mod live_frame_rate_label_tests {
    use super::live_frame_rate_label;

    #[test]
    fn an_unmeasured_frame_is_labelled_not_floored_into_a_fake_ratio() {
        assert_eq!(live_frame_rate_label(10.0, 0.0), "unmeasured");
        assert_eq!(live_frame_rate_label(10.0, -1.0), "unmeasured");
    }

    #[test]
    fn a_measured_frame_reports_real_time_or_slow_mo() {
        assert_eq!(live_frame_rate_label(10.0, 5.0), "2.00x real-time");
        assert_eq!(live_frame_rate_label(10.0, 20.0), "0.50x slow-mo");
    }
}