// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Interactive parametric sketch view (thin egui panel over
//! `blackbird_cad::sketch_editor`).
//!
//! The panel holds no sketch logic of its own: every command forwards to the
//! library `SketchEditor` (solver, validation, exact-wire bridge). State
//! methods are public and pure enough to drive from headless tests.

use std::path::{Path, PathBuf};

use blackbird_cad::document::{CadOperation, WireSegment};
use blackbird_cad::sketch_advanced::{SketchCircle, SketchPlane};
use blackbird_cad::sketch_editor::{
    error_code, DrawOutcome, EntityRef, SketchDiagnostics, SketchEditor, SketchStatus, SketchTool,
    ViewTransform, DEFAULT_SNAP_TOLERANCE_PX,
};

pub const SKETCH_VIEW_SCHEMA: &str = "bb-ui-sketch-view/1";

/// Headless-drivable state of the sketch editor panel.
#[derive(Debug, Clone)]
pub struct SketchViewState {
    pub editor: SketchEditor,
    /// Text buffer for editing the selected dimension constraint.
    pub dimension_buffer: String,
    /// Constraint selected in the constraint list, edited by the buffer.
    pub selected_constraint: Option<u64>,
    /// Last save/open path.
    pub path: Option<PathBuf>,
    /// Editable save-path text shown beside the Save button. Kept in
    /// sync with `path` on save/open; empty means Save refuses by name
    /// instead of silently doing nothing.
    pub path_buffer: String,
    /// Last status / error message shown in the panel.
    pub message: String,
    /// Extrude depth text buffer (metres).
    pub extrude_depth_buffer: String,
    pub symmetric_extrude: bool,
}

impl Default for SketchViewState {
    fn default() -> Self {
        Self::new()
    }
}

impl SketchViewState {
    pub fn new() -> Self {
        let mut editor = SketchEditor::default();
        editor.snap_tolerance_px = DEFAULT_SNAP_TOLERANCE_PX;
        Self {
            editor,
            dimension_buffer: String::new(),
            selected_constraint: None,
            path: None,
            path_buffer: String::new(),
            message: String::new(),
            extrude_depth_buffer: "0.01".to_string(),
            symmetric_extrude: false,
        }
    }

    pub fn with_editor(editor: SketchEditor) -> Self {
        Self {
            editor,
            ..Self::new()
        }
    }

    fn note_err(&mut self, err: &impl std::fmt::Display) {
        self.message = err.to_string();
    }

    // ------------------------------------------------------------------
    // Commands issued by the toolbar / canvas
    // ------------------------------------------------------------------

    pub fn set_tool(&mut self, tool: SketchTool) {
        self.editor.set_tool(tool);
        self.message = format!("tool: {}", tool.label());
    }

    pub fn toggle_construction(&mut self) {
        let next = !self.editor.construction;
        self.editor.set_construction(next);
        self.message = format!("construction: {next}");
    }

    pub fn set_plane(&mut self, plane: SketchPlane) -> Result<(), String> {
        self.editor.set_plane(plane).map_err(|e| {
            let msg = format!("{}: {e}", error_code(&e));
            self.message = msg.clone();
            msg
        })
    }

    /// Canvas click at a world point (metres in the sketch frame).
    pub fn click_world(
        &mut self,
        world: [f64; 2],
        additive: bool,
    ) -> Result<Option<DrawOutcome>, String> {
        if self.editor.tool == SketchTool::Select && additive {
            if let Ok(Some(entity)) = self.editor.hit_test(world, self.editor.snap_tolerance_px) {
                self.editor.select(entity, true);
                return Ok(None);
            }
        }
        match self.editor.canvas_click(world, self.editor.snap_tolerance_px) {
            Ok(out) => {
                if let Some(o) = &out {
                    if !o.inferred.is_empty() {
                        self.editor.last_inferred = o.inferred.clone();
                    }
                    self.message = "geometry added".to_string();
                } else {
                    self.message.clear();
                }
                Ok(out)
            }
            Err(e) => {
                let msg = format!("{}: {e}", error_code(&e));
                self.note_err(&msg);
                Err(msg)
            }
        }
    }

    pub fn hover_world(&mut self, world: [f64; 2]) -> Result<(), String> {
        self.editor
            .hover_snap(world, self.editor.snap_tolerance_px)
            .map(|_| ())
            .map_err(|e| {
                let msg = format!("{}: {e}", error_code(&e));
                self.note_err(&msg);
                msg
            })
    }

    pub fn clear_hover(&mut self) {
        self.editor.clear_snap_indicator();
    }

    pub fn undo(&mut self) -> bool {
        let ok = self.editor.undo();
        self.message = if ok { "undo".into() } else { "nothing to undo".into() };
        ok
    }

    pub fn redo(&mut self) -> bool {
        let ok = self.editor.redo();
        self.message = if ok { "redo".into() } else { "nothing to redo".into() };
        ok
    }

    pub fn delete_selected(&mut self) -> Result<Vec<EntityRef>, String> {
        match self.editor.delete_selected() {
            Ok(removed) => {
                self.message = format!("deleted {} entit(ies)", removed.len());
                Ok(removed)
            }
            Err(e) => {
                let msg = format!("{}: {e}", error_code(&e));
                self.note_err(&msg);
                Err(msg)
            }
        }
    }

    pub fn add_constraint(&mut self, c: blackbird_cad::sketch_advanced::AdvancedConstraint) -> Result<u64, String> {
        match self.editor.add_constraint(c) {
            Ok(id) => {
                self.message = format!("constraint {id} added");
                Ok(id)
            }
            Err(e) => {
                let msg = format!("{}: {e}", error_code(&e));
                self.note_err(&msg);
                Err(msg)
            }
        }
    }

    pub fn delete_constraint(&mut self, id: u64) -> Result<(), String> {
        match self.editor.delete_constraint(id) {
            Ok(()) => {
                if self.selected_constraint == Some(id) {
                    self.selected_constraint = None;
                }
                Ok(())
            }
            Err(e) => {
                let msg = format!("{}: {e}", error_code(&e));
                self.note_err(&msg);
                Err(msg)
            }
        }
    }

    pub fn select_constraint(&mut self, id: Option<u64>) {
        self.selected_constraint = id;
        self.dimension_buffer.clear();
        if let Some(id) = id {
            if let Some(s) = self.editor.constraint_summaries().into_iter().find(|c| c.id == id) {
                if let Some((_, v)) = s.parameters.first() {
                    self.dimension_buffer = format!("{v}");
                }
            }
        }
    }

    /// Applies the dimension buffer to the selected constraint. Refuses an
    /// unparsable or non-finite buffer by name.
    pub fn commit_dimension_buffer(&mut self) -> Result<(), String> {
        let Some(id) = self.selected_constraint else {
            self.message = "no constraint selected".into();
            return Err("no constraint selected".into());
        };
        let value: f64 = match self.dimension_buffer.trim().parse() {
            Ok(v) => v,
            Err(_) => {
                let msg = format!("bad dimension value: {:?}", self.dimension_buffer);
                self.note_err(&msg);
                return Err(msg);
            }
        };
        if !value.is_finite() {
            let msg = "bad dimension value: not finite".to_string();
            self.note_err(&msg);
            return Err(msg);
        }
        self.edit_dimension(id, value)
    }

    pub fn edit_dimension(&mut self, id: u64, value_m: f64) -> Result<(), String> {
        match self.editor.edit_dimension(id, value_m) {
            Ok(rep) => {
                self.editor.last_status = Some(SketchStatus::from_report_status(&rep.status));
                self.message = format!("dimension {id} = {value_m} m ({})", rep.status);
                Ok(())
            }
            Err(e) => {
                let msg = format!("{}: {e}", error_code(&e));
                self.note_err(&msg);
                Err(msg)
            }
        }
    }

    pub fn diagnose(&mut self) -> Result<SketchDiagnostics, String> {
        self.editor.diagnose().map_err(|e| {
            let msg = format!("{}: {e}", error_code(&e));
            self.note_err(&msg);
            msg
        })
    }

    pub fn exact_wire_segments(&self) -> Result<Vec<WireSegment>, String> {
        self.editor
            .exact_wire_segments()
            .map_err(|e| format!("{}: {e}", error_code(&e)))
    }

    /// Builds the exact extrude operation from the depth buffer.
    pub fn extrude_from_buffer(&mut self) -> Result<CadOperation, String> {
        let depth: f64 = match self.extrude_depth_buffer.trim().parse() {
            Ok(v) => v,
            Err(_) => {
                let msg = format!("bad extrude depth: {:?}", self.extrude_depth_buffer);
                self.note_err(&msg);
                return Err(msg);
            }
        };
        match self.editor.extrude_operation(depth, self.symmetric_extrude) {
            Ok(op) => {
                self.message = format!("extrude operation ready (depth {depth} m)");
                Ok(op)
            }
            Err(e) => {
                let msg = format!("{}: {e}", error_code(&e));
                self.note_err(&msg);
                Err(msg)
            }
        }
    }

    /// Save using the path typed beside the Save button. An empty or
    /// whitespace-only buffer is refused by name (and shown in the
    /// panel message) rather than the click being silently ignored.
    pub fn save_from_buffer(&mut self) -> Result<(), String> {
        let trimmed = self.path_buffer.trim();
        if trimmed.is_empty() {
            let msg = "sketch_save_path_empty: type a sketch file path before Save".to_string();
            self.note_err(&msg);
            return Err(msg);
        }
        let path = PathBuf::from(trimmed);
        self.save(&path)
    }

    pub fn save(&mut self, path: &Path) -> Result<(), String> {
        match self.editor.save_json(path) {
            Ok(()) => {
                self.path = Some(path.to_path_buf());
                self.path_buffer = path.display().to_string();
                self.message = format!("saved {}", path.display());
                Ok(())
            }
            Err(e) => {
                let msg = e.to_string();
                self.note_err(&msg);
                Err(msg)
            }
        }
    }

    pub fn open(path: &Path) -> Result<Self, String> {
        match SketchEditor::load_json(path) {
            Ok(editor) => {
                let mut state = Self::with_editor(editor);
                state.path = Some(path.to_path_buf());
                state.path_buffer = path.display().to_string();
                state.message = format!("opened {}", path.display());
                Ok(state)
            }
            Err(e) => Err(e.to_string()),
        }
    }

    pub fn reset(&mut self) {
        self.editor = SketchEditor::default();
        // A new sketch must not inherit the previous file path: Save
        // would otherwise silently overwrite the old sketch file.
        self.path = None;
        self.path_buffer.clear();
        self.selected_constraint = None;
        self.dimension_buffer.clear();
        self.message = "new sketch".into();
    }

    pub fn set_view(&mut self, zoom_px_per_m: f64, pan_px: [f64; 2]) -> Result<(), String> {
        match ViewTransform::new(zoom_px_per_m, pan_px) {
            Ok(v) => {
                self.editor.view = v;
                Ok(())
            }
            Err(e) => Err(format!("{}: {e}", error_code(&e))),
        }
    }

    // ------------------------------------------------------------------
    // Render data (display only)
    // ------------------------------------------------------------------

    /// Profile + construction geometry as screen-space polylines for the
    /// painter and headless assertions. Circles/arcs are approximated for
    /// display only; the exact bridge uses the stored parameters.
    pub fn screen_polylines(&self) -> Vec<(Vec<[f32; 2]>, bool)> {
        let v = &self.editor.view;
        let p = &self.editor.profile;
        let to_screen = |q: [f64; 2]| -> [f32; 2] {
            let s = v.world_to_screen(q);
            [s[0] as f32, s[1] as f32]
        };
        let pt = |id: usize| p.points.iter().find(|q| q.id == id).map(|q| [q.x, q.y]);
        let mut out: Vec<(Vec<[f32; 2]>, bool)> = Vec::new();
        let mut push_lines = |lines: &[[usize; 2]], construction: bool| {
            for l in lines {
                if let (Some(a), Some(b)) = (pt(l[0]), pt(l[1])) {
                    out.push((vec![to_screen(a), to_screen(b)], construction));
                }
            }
        };
        push_lines(&p.lines, false);
        push_lines(&p.construction_lines, true);
        for SketchCircle { center, radius_m, construction } in &p.circles {
            if let Some(c) = pt(*center) {
                let mut poly = Vec::with_capacity(33);
                for k in 0..=32 {
                    let t = k as f64 / 32.0 * std::f64::consts::TAU;
                    poly.push(to_screen([c[0] + radius_m * t.cos(), c[1] + radius_m * t.sin()]));
                }
                out.push((poly, *construction));
            }
        }
        for a in &p.arcs {
            let (Some(c), Some(s), Some(e)) = (pt(a.center), pt(a.start), pt(a.end)) else {
                continue;
            };
            let r = (s[0] - c[0]).hypot(s[1] - c[1]);
            let a0 = (s[1] - c[1]).atan2(s[0] - c[0]);
            let mut a1 = (e[1] - c[1]).atan2(e[0] - c[0]);
            while a1 <= a0 {
                a1 += std::f64::consts::TAU;
            }
            let n = 24usize;
            let mut poly = Vec::with_capacity(n + 1);
            for k in 0..=n {
                let t = a0 + (a1 - a0) * k as f64 / n as f64;
                poly.push(to_screen([c[0] + r * t.cos(), c[1] + r * t.sin()]));
            }
            out.push((poly, a.construction));
        }
        out
    }

    pub fn status_label(&mut self) -> String {
        match self.editor.diagnose() {
            Ok(d) => d.status_label,
            Err(e) => format!("Solver failure ({})", error_code(&e)),
        }
    }

    // ------------------------------------------------------------------
    // egui panel (thin rendering only)
    // ------------------------------------------------------------------

    /// Renders the toolbar, canvas, entity/constraint lists and diagnostics.
    ///
    /// Returns `true` when the user clicked Build Extrude and the
    /// profile/depth validated: the caller (which owns the CAD
    /// document) must add the feature. The button previously built
    /// the operation, discarded it, and only printed "ready".
    pub fn ui(&mut self, ui: &mut egui::Ui) -> bool {
        let mut build_extrude_requested = false;
        ui.horizontal_wrapped(|ui| {
            for tool in SketchTool::all() {
                let selected = self.editor.tool == tool;
                if ui.selectable_label(selected, tool.label()).clicked() {
                    self.set_tool(tool);
                }
            }
            if ui.checkbox(&mut self.editor.construction, "Construction").changed() {
                self.message = format!("construction: {}", self.editor.construction);
            }
            if ui.button("Undo").clicked() {
                self.undo();
            }
            if ui.button("Redo").clicked() {
                self.redo();
            }
            if ui.button("Delete").clicked() {
                let _ = self.delete_selected();
            }
            if ui.button("New").clicked() {
                self.reset();
            }
            ui.add(
                egui::TextEdit::singleline(&mut self.path_buffer)
                    .hint_text("path/to/sketch.json")
                    .desired_width(180.0),
            );
            if ui.button("Save").clicked() {
                let _ = self.save_from_buffer();
            }
        });

        ui.horizontal(|ui| {
            ui.label("Plane:");
            for (name, plane) in [
                ("XY", SketchPlane::xy()),
                ("XZ", SketchPlane::xz()),
                ("YZ", SketchPlane::yz()),
            ] {
                if ui
                    .selectable_label(self.editor.profile.plane.kind == plane.kind, name)
                    .clicked()
                {
                    let _ = self.set_plane(plane);
                }
            }
            ui.separator();
            ui.label("Extrude m:");
            ui.add(egui::TextEdit::singleline(&mut self.extrude_depth_buffer).desired_width(60.0));
            ui.checkbox(&mut self.symmetric_extrude, "Symmetric");
            if ui.button("Build Extrude").clicked() {
                match self.extrude_from_buffer() {
                    Ok(_) => {
                        self.message = "extrude validated; adding feature to document".into();
                        build_extrude_requested = true;
                    }
                    Err(_) => {
                        // Reason already in `message`, shown above the canvas.
                    }
                }
            }
        });

        // Status/refusal message directly under the toolbar, where the
        // user clicked. It used to render below the 380px canvas, which
        // is off-view in the workbench window, so e.g. the empty-path
        // Save refusal was never seen live.
        if !self.message.is_empty() {
            ui.colored_label(
                egui::Color32::from_rgb(220, 190, 110),
                egui::RichText::new(&self.message).strong(),
            );
        }

        let canvas_size = egui::vec2(560.0, 380.0);
        let (rect, response) = ui.allocate_exact_size(canvas_size, egui::Sense::click_and_drag());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 4.0, egui::Color32::from_gray(22));
        let origin = egui::pos2(rect.left() + 280.0, rect.top() + 190.0);
        self.editor.view.pan_px = [280.0, 190.0];

        // Grid (every 10 mm) and origin axes.
        let grid = egui::Stroke::new(1.0, egui::Color32::from_gray(38));
        let step = 0.01 * self.editor.view.zoom_px_per_m as f32;
        if step >= 4.0 {
            let mut x = origin.x;
            while x < rect.right() {
                painter.line_segment([egui::pos2(x, rect.top()), egui::pos2(x, rect.bottom())], grid);
                x += step;
            }
            let mut x = origin.x - step;
            while x > rect.left() {
                painter.line_segment([egui::pos2(x, rect.top()), egui::pos2(x, rect.bottom())], grid);
                x -= step;
            }
            let mut y = origin.y;
            while y < rect.bottom() {
                painter.line_segment([egui::pos2(rect.left(), y), egui::pos2(rect.right(), y)], grid);
                y += step;
            }
            let mut y = origin.y - step;
            while y > rect.top() {
                painter.line_segment([egui::pos2(rect.left(), y), egui::pos2(rect.right(), y)], grid);
                y -= step;
            }
        }
        let axis = egui::Stroke::new(1.5, egui::Color32::from_gray(110));
        painter.line_segment([egui::pos2(rect.left(), origin.y), egui::pos2(rect.right(), origin.y)], axis);
        painter.line_segment([egui::pos2(origin.x, rect.top()), egui::pos2(origin.x, rect.bottom())], axis);

        // Geometry.
        let selected_lines: Vec<usize> = self
            .editor
            .selection
            .iter()
            .filter_map(|e| match e {
                EntityRef::Line { index } => Some(*index),
                _ => None,
            })
            .collect();
        let _ = selected_lines;
        for (pts, construction) in self.screen_polylines() {
            let color = if construction {
                egui::Color32::from_rgb(130, 150, 190)
            } else {
                egui::Color32::from_rgb(230, 230, 230)
            };
            let stroke = if construction {
                egui::Stroke::new(1.0, color)
            } else {
                egui::Stroke::new(2.0, color)
            };
            let screen: Vec<egui::Pos2> = pts
                .iter()
                .map(|p| egui::pos2(rect.left() + p[0], rect.top() + p[1]))
                .collect();
            if screen.len() >= 2 {
                painter.add(egui::Shape::line(screen, stroke));
            }
        }
        // Points.
        for p in &self.editor.profile.points {
            let s = self.editor.view.world_to_screen([p.x, p.y]);
            painter.circle_filled(
                egui::pos2(rect.left() + s[0] as f32, rect.top() + s[1] as f32),
                2.5,
                egui::Color32::from_rgb(200, 120, 60),
            );
        }
        // Snap indicator.
        if let Some(s) = &self.editor.snap_indicator {
            let sc = self.editor.view.world_to_screen(s.position_m);
            painter.circle_stroke(
                egui::pos2(rect.left() + sc[0] as f32, rect.top() + sc[1] as f32),
                7.0,
                egui::Stroke::new(2.0, egui::Color32::from_rgb(90, 220, 120)),
            );
        }

        // Pointer handling: hover snap, click to issue the active tool.
        if let Some(pos) = response.hover_pos() {
            let rel = [pos.x - rect.left(), pos.y - rect.top()];
            let world = self.editor.view.screen_to_world([rel[0] as f64, rel[1] as f64]);
            let _ = self.hover_world(world);
        } else {
            self.clear_hover();
        }
        if response.clicked() {
            if let Some(pos) = response.interact_pointer_pos() {
                let rel = [pos.x - rect.left(), pos.y - rect.top()];
                let world = self.editor.view.screen_to_world([rel[0] as f64, rel[1] as f64]);
                let additive = ui.input(|i| i.modifiers.shift);
                let _ = self.click_world(world, additive);
            }
        }

        ui.separator();
        ui.horizontal(|ui| {
            if ui.button("Solve").clicked() {
                let _ = self.diagnose();
            }
            if let Ok(d) = self.editor.diagnose() {
                ui.label(format!("Status: {}", d.status_label));
                ui.label(format!("free DOF: {}", d.free_dofs));
                ui.label(format!("redundant: {}", d.redundant_equations));
            }
        });
        ui.columns(2, |cols| {
            egui::ScrollArea::vertical().id_salt("sketch_entities").max_height(160.0).show(&mut cols[0], |ui| {
                ui.label("Entities");
                let line_count = self.editor.profile.lines.len();
                let radii: Vec<f64> = self.editor.profile.circles.iter().map(|c| c.radius_m).collect();
                let arc_count = self.editor.profile.arcs.len();
                for i in 0..line_count {
                    let label = format!("line {i}");
                    let sel = self.editor.selection.contains(&EntityRef::Line { index: i });
                    if ui.selectable_label(sel, label).clicked() {
                        self.editor.select(EntityRef::Line { index: i }, false);
                    }
                }
                for (i, r) in radii.iter().enumerate() {
                    let label = format!("circle {i} r={r:.4} m");
                    let sel = self.editor.selection.contains(&EntityRef::Circle { index: i });
                    if ui.selectable_label(sel, label).clicked() {
                        self.editor.select(EntityRef::Circle { index: i }, false);
                    }
                }
                for i in 0..arc_count {
                    let label = format!("arc {i}");
                    let sel = self.editor.selection.contains(&EntityRef::Arc { index: i });
                    if ui.selectable_label(sel, label).clicked() {
                        self.editor.select(EntityRef::Arc { index: i }, false);
                    }
                }
            });
            egui::ScrollArea::vertical().id_salt("sketch_constraints").max_height(160.0).show(&mut cols[1], |ui| {
                ui.label("Constraints");
                let summaries = self.editor.constraint_summaries();
                for c in summaries {
                    let label = format!("{} {} {}", c.id, c.kind, if c.valid { "" } else { "(invalid)" });
                    if ui.selectable_label(self.selected_constraint == Some(c.id), label).clicked() {
                        self.select_constraint(Some(c.id));
                    }
                }
                ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut self.dimension_buffer).desired_width(80.0));
                    if ui.button("Apply").clicked() {
                        let _ = self.commit_dimension_buffer();
                    }
                });
            });
        });

        if let Ok(d) = self.editor.diagnose() {
            ui.label(format!(
                "Profile: {}",
                match &d.profile {
                    Ok(p) => format!("{} outer, {} hole, {} segments", p.outer_loops, p.hole_loops, p.segments),
                    Err(e) => format!("invalid ({e})"),
                }
            ));
            for id in &d.invalid_constraints {
                ui.colored_label(egui::Color32::from_rgb(230, 110, 110), format!("constraint {id} invalid"));
            }
        }
        build_extrude_requested
    }
}


#[cfg(test)]
mod tests {
    use super::*;
    use blackbird_cad::sketch_advanced::{AdvancedConstraint, SketchCircle};

    fn state() -> SketchViewState {
        let mut s = SketchViewState::new();
        s.set_view(4000.0, [280.0, 190.0]).unwrap();
        s.editor.snap_tolerance_px = 10.0;
        s
    }

    fn rect_at(s: &mut SketchViewState, a: [f64; 2], b: [f64; 2]) -> DrawOutcome {
        s.set_tool(SketchTool::Rectangle);
        assert!(s.click_world(a, false).unwrap().is_none());
        s.click_world(b, false).unwrap().unwrap()
    }

    #[test]
    fn headless_gui_workflow_to_exact_wire() {
        let mut s = state();

        // New sketch -> rectangle through the canvas clicks.
        let rect = rect_at(&mut s, [0.0, 0.0], [0.02, 0.01]);
        assert_eq!(rect.lines_created.len(), 4);
        assert_eq!(s.editor.profile.points.len(), 4);

        // Fix the origin corner and add width/height dimensions by constraint.
        s.editor.set_point_fixed(0, true).unwrap();
        let w = s
            .add_constraint(AdvancedConstraint::DistanceX { a: 0, b: 1, value_m: 0.02 })
            .unwrap();
        let h = s
            .add_constraint(AdvancedConstraint::DistanceY { a: 1, b: 2, value_m: 0.01 })
            .unwrap();
        let d = s.diagnose().unwrap();
        assert_eq!(d.status, SketchStatus::FullyConstrained, "{d:?}");
        assert_eq!(d.status_label, "Fully constrained");
        assert!(d.profile.is_ok(), "{d:?}");

        // Dimension edit through the buffer the panel uses.
        s.select_constraint(Some(w));
        assert_eq!(s.dimension_buffer, "0.02");
        assert!(s.commit_dimension_buffer().is_ok());
        s.dimension_buffer = "0.03".into();
        s.commit_dimension_buffer().unwrap();
        assert!((s.editor.profile.points[1].x - 0.03).abs() < 1e-8);
        s.select_constraint(Some(h));
        s.dimension_buffer = "not-a-number".into();
        assert!(s.commit_dimension_buffer().is_err());
        assert!(s.message.contains("bad dimension value"));
        s.dimension_buffer = "0.015".into();
        s.commit_dimension_buffer().unwrap();
        assert!((s.editor.profile.points[2].y - 0.015).abs() < 1e-8);

        // Circle + diameter.
        s.set_tool(SketchTool::Circle);
        assert!(s.click_world([0.1, 0.1], false).unwrap().is_none());
        s.click_world([0.105, 0.1], false).unwrap().unwrap();
        let did = s
            .add_constraint(AdvancedConstraint::Diameter { circle: 0, value_m: 0.008 })
            .unwrap();
        s.diagnose().unwrap();
        assert!((s.editor.profile.circles[0].radius_m - 0.004).abs() < 1e-9);

        // Second contour (circle + rectangle) is valid but multi-loop; exact
        // wire refuses it by name.
        let d = s.diagnose().unwrap();
        assert_eq!(d.profile.as_ref().unwrap().outer_loops, 2);
        let err = s.extrude_from_buffer().unwrap_err();
        assert!(err.contains("exact_wire_refused"), "{err}");

        // Remove circle + its constraint -> single valid contour again.
        s.delete_constraint(did).unwrap();
        s.editor.delete_entity(EntityRef::Circle { index: 0 }).unwrap();
        assert_eq!(s.diagnose().unwrap().profile.as_ref().unwrap().outer_loops, 1);

        // Invalid profile: open polyline -> detected.
        s.editor.h_v_inference = false;
        s.set_tool(SketchTool::Polyline);
        assert!(s.click_world([0.2, 0.2], false).unwrap().is_none());
        // Polyline segments commit on each subsequent click (no outcome until
        // the chain is closed).
        assert!(s.click_world([0.22, 0.2], false).unwrap().is_none());
        assert!(s.click_world([0.22, 0.21], false).unwrap().is_none());
        assert!(s.editor.finish_polyline().unwrap());
        let d = s.diagnose().unwrap();
        assert!(d.profile.is_err());
        assert!(d.profile.unwrap_err().contains("open"));
        // Fix by undoing the two open-polyline segments.
        assert!(s.undo());
        assert!(s.undo());
        assert!(s.diagnose().unwrap().profile.is_ok());

        // Save/reopen preserves geometry + constraints, then exact extrude.
        let dir = std::env::temp_dir().join(format!("bb_sketch_view_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("sketch.json");
        s.save(&path).unwrap();
        let mut reopened = SketchViewState::open(&path).unwrap();
        assert_eq!(reopened.editor.profile.points, s.editor.profile.points);
        assert_eq!(reopened.editor.profile.lines, s.editor.profile.lines);
        assert_eq!(reopened.editor.profile.constraints, s.editor.profile.constraints);
        reopened.set_view(4000.0, [280.0, 190.0]).unwrap();
        let wire = reopened.exact_wire_segments().unwrap();
        assert_eq!(wire.len(), 4);
        reopened.extrude_depth_buffer = "0.01".into();
        match reopened.extrude_from_buffer().unwrap() {
            CadOperation::ExtrudeWire {
                segments,
                depth_m,
                symmetric,
                frame,
            } => {
                assert_eq!(segments.len(), 4);
                assert!((depth_m - 0.01).abs() < 1e-15);
                assert!(!symmetric);
                assert!(frame.is_identity());
            }
            other => panic!("unexpected {other:?}"),
        }
        // A non-XY plane extrudes along its own normal: the operation
        // carries the XZ frame.
        reopened.set_plane(SketchPlane::xz()).unwrap();
        match reopened.extrude_from_buffer().unwrap() {
            CadOperation::ExtrudeWire { frame, .. } => {
                assert_eq!(frame, blackbird_cad::PlaneFrame::xz());
            }
            other => panic!("unexpected {other:?}"),
        }
        reopened.extrude_depth_buffer = "0".into();
        let err = reopened.extrude_from_buffer().unwrap_err();
        assert!(err.contains("bad_value"), "{err}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn panel_state_handles_selection_undo_redo_and_render_data() {
        let mut s = state();
        assert!(s.editor.profile.points.is_empty());
        let out = rect_at(&mut s, [0.0, 0.0], [0.02, 0.01]);
        assert_eq!(s.screen_polylines().len(), 4);
        // Construction toggle colours the geometry as construction.
        s.set_tool(SketchTool::Line);
        s.toggle_construction();
        s.click_world([0.05, 0.05], false).unwrap();
        s.click_world([0.06, 0.05], false).unwrap().unwrap();
        assert!(s.screen_polylines().iter().any(|(_, c)| *c));
        // Undo/redo.
        assert!(s.undo());
        assert_eq!(s.screen_polylines().len(), 4);
        assert!(s.redo());
        assert_eq!(s.screen_polylines().len(), 5);
        // Select via the select tool + shift additive click; delete refuses
        // geometry referenced by a constraint by name.
        s.set_tool(SketchTool::Select);
        s.click_world([0.0, 0.006], false).unwrap();
        assert!(!s.editor.selection.is_empty());
        let err = s.delete_selected().unwrap_err();
        assert!(err.contains("geometry_in_use"), "{err}");
        // Snap indicator renders through hover.
        s.hover_world([0.0003, 0.0002]).unwrap();
        assert!(s.editor.snap_indicator.is_some());
        s.clear_hover();
        assert!(s.editor.snap_indicator.is_none());
        // Reset clears the session.
        s.reset();
        assert!(s.editor.profile.points.is_empty());
        let _ = out;
    }

    #[test]
    fn save_button_path_refuses_empty_and_round_trips_typed_path() {
        let mut s = state();
        // Empty / whitespace path: named refusal, shown in panel message.
        let err = s.save_from_buffer().unwrap_err();
        assert!(err.contains("sketch_save_path_empty"), "{err}");
        assert!(s.message.contains("sketch_save_path_empty"));
        s.path_buffer = "   ".into();
        assert!(s.save_from_buffer().is_err());
        assert!(s.path.is_none());

        // Typed path actually saves and syncs path + buffer.
        let _ = rect_at(&mut s, [0.0, 0.0], [0.02, 0.01]);
        let dir = std::env::temp_dir().join(format!("bb_sketch_save_btn_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("typed.json");
        s.path_buffer = format!("  {}  ", path.display());
        s.save_from_buffer().unwrap();
        assert_eq!(s.path.as_deref(), Some(path.as_path()));
        assert_eq!(s.path_buffer, path.display().to_string());
        assert!(path.exists());
        let reopened = SketchViewState::open(&path).unwrap();
        assert_eq!(reopened.path_buffer, path.display().to_string());

        // New sketch drops the inherited path instead of overwriting it.
        s.reset();
        assert!(s.path.is_none());
        assert!(s.path_buffer.is_empty());
        assert!(s.save_from_buffer().is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Regression (live GUI verify 2027-01-01): the empty-path Save
    /// refusal was set in `message` but painted below the 380px canvas,
    /// off-view in the workbench. It must paint under the toolbar.
    #[test]
    fn save_refusal_message_paints_above_the_canvas() {
        let mut s = state();
        assert!(s.save_from_buffer().is_err());
        let ctx = egui::Context::default();
        let mut painted: Vec<(String, f32)> = Vec::new();
        for _ in 0..2 {
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(900.0, 700.0),
                )),
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| {
                let _ = s.ui(ui);
            });
            fn walk(shape: &egui::epaint::Shape, out: &mut Vec<(String, f32)>) {
                match shape {
                    egui::epaint::Shape::Text(text) => {
                        out.push((text.galley.text().to_string(), text.pos.y));
                    }
                    egui::epaint::Shape::Vec(shapes) => {
                        for shape in shapes {
                            walk(shape, out);
                        }
                    }
                    _ => {}
                }
            }
            painted.clear();
            for clipped in &out.shapes {
                walk(&clipped.shape, &mut painted);
            }
            out.textures_delta.clear();
        }
        let refusal_y = painted
            .iter()
            .find(|(t, _)| t.contains("sketch_save_path_empty"))
            .map(|(_, y)| *y)
            .expect("refusal message is painted");
        // Toolbar is two rows (~60px); the canvas starts below it and
        // runs 380px. Above-canvas means well under 200px from the top.
        assert!(refusal_y < 200.0, "refusal painted at y={refusal_y}");
    }

    #[test]
    fn second_circle_only_profile_maps_to_single_circle_wire() {
        let mut s = state();
        s.set_tool(SketchTool::Circle);
        s.click_world([0.0, 0.0], false).unwrap();
        s.click_world([0.02, 0.0], false).unwrap().unwrap();
        let wire = s.exact_wire_segments().unwrap();
        assert_eq!(wire.len(), 1);
        assert!(matches!(wire[0], WireSegment::Circle { .. }));
        // A construction circle is ignored by the profile.
        s.editor.set_construction(true);
        s.set_tool(SketchTool::Circle);
        s.click_world([0.1, 0.1], false).unwrap();
        s.click_world([0.12, 0.1], false).unwrap().unwrap();
        assert_eq!(s.diagnose().unwrap().profile.as_ref().unwrap().segments, 1);
        let _ = SketchCircle { center: 0, radius_m: 0.01, construction: false };
    }
}
