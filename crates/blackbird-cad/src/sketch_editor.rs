// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Interactive sketch editor session (M1).
//!
//! A thin command/state layer over [`SketchProfile`]: the profile remains the
//! one geometry and constraint model. The editor owns only session state
//! (active tool, selection, pending clicks, bounded undo/redo snapshots, last
//! solve report, snap indicator). Every geometric or constraint change goes
//! through `SketchProfile` and is validated by its solver/validator.
//!
//! The egui panel in `blackbird-ui::sketch_view` renders this session and
//! issues these commands; it holds no sketch logic of its own.

use std::path::Path;

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::document::{CadOperation, WireSegment};
use crate::sketch_advanced::{
    AdvPoint, AdvSketchError, AdvSolveReport, AdvancedConstraint, ConstraintDiagnostic,
    ConstraintMeta, ProfileReport, SketchArc, SketchCircle, SketchPlane, SketchProfile,
};

/// Maximum number of undo snapshots kept; the oldest is dropped first.
pub const UNDO_CAPACITY: usize = 128;
/// Default solve iteration budget used by editor operations.
pub const DEFAULT_SOLVE_ITERS: usize = 200;
/// Default solver convergence tolerance (metres / radians).
pub const DEFAULT_SOLVE_TOL: f64 = 1e-9;
/// Default screen-space snap tolerance in pixels.
pub const DEFAULT_SNAP_TOLERANCE_PX: f64 = 8.0;
/// Lines drawn within this angle (degrees) of horizontal/vertical receive an
/// inferred Horizontal/Vertical constraint and are snapped exactly level.
pub const HV_INFERENCE_ANGLE_DEG: f64 = 8.0;
/// Minimum drawn line length accepted by the rectangle/circle/arc tools
/// (metres). A shorter drag is refused rather than creating a zero-size body.
pub const MIN_DRAW_SIZE_M: f64 = 1e-9;

#[derive(Debug, Error)]
pub enum SketchEditorError {
    #[error(transparent)]
    Sketch(#[from] AdvSketchError),
    #[error("sketch JSON: {0}")]
    Json(String),
    #[error("sketch I/O error for '{path}': {message}")]
    Io { path: String, message: String },
}

/// Active drawing tool.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SketchTool {
    Select,
    Line,
    Rectangle,
    Circle,
    Arc,
    Polyline,
}

impl SketchTool {
    pub fn label(self) -> &'static str {
        match self {
            Self::Select => "Select",
            Self::Line => "Line",
            Self::Rectangle => "Rectangle",
            Self::Circle => "Circle",
            Self::Arc => "Arc",
            Self::Polyline => "Polyline",
        }
    }

    pub fn all() -> [Self; 6] {
        [
            Self::Select,
            Self::Line,
            Self::Rectangle,
            Self::Circle,
            Self::Arc,
            Self::Polyline,
        ]
    }
}

/// Reference to one sketch entity for selection, hit-testing and deletion.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum EntityRef {
    Point { id: usize },
    Line { index: usize },
    Circle { index: usize },
    Arc { index: usize },
}

impl EntityRef {
    pub fn describe(&self) -> String {
        match self {
            Self::Point { id } => format!("point:{id}"),
            Self::Line { index } => format!("line:{index}"),
            Self::Circle { index } => format!("circle:{index}"),
            Self::Arc { index } => format!("arc:{index}"),
        }
    }
}

/// Viewport mapping between world metres and screen pixels for snapping and
/// hit-testing. `zoom_px_per_m` must be finite and positive.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ViewTransform {
    pub zoom_px_per_m: f64,
    pub pan_px: [f64; 2],
}

impl Default for ViewTransform {
    fn default() -> Self {
        Self {
            zoom_px_per_m: 4000.0,
            pan_px: [0.0, 0.0],
        }
    }
}

impl ViewTransform {
    pub fn new(zoom_px_per_m: f64, pan_px: [f64; 2]) -> Result<Self, AdvSketchError> {
        let v = Self {
            zoom_px_per_m,
            pan_px,
        };
        v.validate()?;
        Ok(v)
    }

    pub fn validate(&self) -> Result<(), AdvSketchError> {
        if !self.zoom_px_per_m.is_finite() || self.zoom_px_per_m <= 0.0 {
            return Err(AdvSketchError::BadValue {
                field: "view.zoom_px_per_m".to_string(),
                value: self.zoom_px_per_m,
            });
        }
        if self.pan_px.iter().any(|v| !v.is_finite()) {
            return Err(AdvSketchError::NonFinite {
                field: "view.pan_px".to_string(),
            });
        }
        Ok(())
    }

    /// World point to pixel coordinates (origin at pan, +y up).
    pub fn world_to_screen(&self, p: [f64; 2]) -> [f64; 2] {
        [
            self.pan_px[0] + p[0] * self.zoom_px_per_m,
            self.pan_px[1] - p[1] * self.zoom_px_per_m,
        ]
    }

    /// Pixel coordinates to world point.
    pub fn screen_to_world(&self, p: [f64; 2]) -> [f64; 2] {
        [
            (p[0] - self.pan_px[0]) / self.zoom_px_per_m,
            (self.pan_px[1] - p[1]) / self.zoom_px_per_m,
        ]
    }

    /// Converts a pixel tolerance to a world-space distance in metres.
    pub fn world_tolerance(&self, tolerance_px: f64) -> Result<f64, AdvSketchError> {
        self.validate()?;
        if !tolerance_px.is_finite() || tolerance_px <= 0.0 {
            return Err(AdvSketchError::BadValue {
                field: "snap.tolerance_px".to_string(),
                value: tolerance_px,
            });
        }
        Ok(tolerance_px / self.zoom_px_per_m)
    }
}

/// What a snap candidate attached to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SnapKind {
    Endpoint,
    Midpoint,
    CircleCenter,
    ArcCenter,
    Intersection,
}

impl SnapKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Endpoint => "Endpoint",
            Self::Midpoint => "Midpoint",
            Self::CircleCenter => "Centre",
            Self::ArcCenter => "Arc centre",
            Self::Intersection => "Intersection",
        }
    }
}

/// One snap result with the visible indicator data.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SnapResult {
    pub kind: SnapKind,
    /// Snapped sketch-local point (metres).
    pub position_m: [f64; 2],
    /// Screen-space distance from the cursor to the snapped point (pixels).
    pub distance_px: f64,
    /// Existing sketch point id when the snap targets an existing point
    /// (endpoint / centre / intersection that already has a point); drawing
    /// reuses this point id for automatic coincidence.
    pub existing_point: Option<usize>,
    /// Human-readable source (e.g. `line:0-1`, `circle:2`).
    pub source: String,
    /// True when the snap is an automatic coincidence with existing geometry.
    pub auto_coincident: bool,
}

/// Result of adding geometry, naming the created indices and any inferred
/// automatic constraints.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DrawOutcome {
    pub points_created: Vec<usize>,
    pub lines_created: Vec<usize>,
    pub circles_created: Vec<usize>,
    pub arcs_created: Vec<usize>,
    pub constraint_ids: Vec<u64>,
    pub inferred: Vec<String>,
}

/// One row of the constraint list shown in the UI.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ConstraintSummary {
    pub id: u64,
    pub kind: String,
    pub references: Vec<String>,
    pub parameters: Vec<(String, f64)>,
    pub valid: bool,
    pub error: Option<String>,
}

/// Solver status mapped explicitly from the report's status string.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum SketchStatus {
    UnderConstrained,
    FullyConstrained,
    OverConstrained,
    Inconsistent,
    SolverFailure,
}

impl SketchStatus {
    pub fn from_report_status(status: &str) -> Self {
        match status {
            "fully-constrained" => Self::FullyConstrained,
            "under-constrained" => Self::UnderConstrained,
            "over-constrained" => Self::OverConstrained,
            "inconsistent" => Self::Inconsistent,
            "solver-failure" => Self::SolverFailure,
            other => {
                // Deterministic mapping: an unknown solver status is labelled
                // with the same text in `label()`; never silently mapped to
                // "fully constrained".
                let _ = other;
                Self::SolverFailure
            }
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::UnderConstrained => "Under-constrained",
            Self::FullyConstrained => "Fully constrained",
            Self::OverConstrained => "Over-constrained",
            Self::Inconsistent => "Inconsistent",
            Self::SolverFailure => "Solver failure",
        }
    }
}

/// Complete diagnostics snapshot for one solve/validation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SketchDiagnostics {
    pub status: SketchStatus,
    pub status_label: String,
    pub converged: bool,
    pub free_dofs: usize,
    pub redundant_equations: usize,
    pub constraints: Vec<ConstraintDiagnostic>,
    pub invalid_constraints: Vec<u64>,
    pub profile: Result<ProfileReport, String>,
}

/// A pending multi-click drawing in progress.
#[derive(Debug, Clone, PartialEq)]
enum PendingDraw {
    None,
    Line {
        start: [f64; 2],
        start_point: Option<usize>,
    },
    Rectangle {
        start: [f64; 2],
        start_point: Option<usize>,
    },
    Circle {
        center: [f64; 2],
        center_point: Option<usize>,
    },
    Arc {
        center: [f64; 2],
        center_point: Option<usize>,
        start: Option<[f64; 2]>,
        start_point: Option<usize>,
    },
    Polyline {
        first: [f64; 2],
        first_point: Option<usize>,
        last_point: Option<usize>,
        points: Vec<usize>,
    },
}

/// The interactive sketch editor session.
#[derive(Debug, Clone)]
pub struct SketchEditor {
    pub profile: SketchProfile,
    pub tool: SketchTool,
    pub construction: bool,
    pub selection: Vec<EntityRef>,
    pub view: ViewTransform,
    pub snap_tolerance_px: f64,
    pub h_v_inference: bool,
    /// The most recent hover snap (visual indicator state).
    pub snap_indicator: Option<SnapResult>,
    pub last_report: Option<AdvSolveReport>,
    pub last_status: Option<SketchStatus>,
    pub status_message: Option<String>,
    pub last_inferred: Vec<String>,
    undo_stack: Vec<SketchProfile>,
    redo_stack: Vec<SketchProfile>,
    pending: PendingDraw,
}

impl Default for SketchEditor {
    fn default() -> Self {
        Self::new(SketchProfile::default())
    }
}

impl SketchEditor {
    pub fn new(profile: SketchProfile) -> Self {
        Self {
            profile,
            tool: SketchTool::Select,
            construction: false,
            selection: Vec::new(),
            view: ViewTransform::default(),
            snap_tolerance_px: DEFAULT_SNAP_TOLERANCE_PX,
            h_v_inference: true,
            snap_indicator: None,
            last_report: None,
            last_status: None,
            status_message: None,
            last_inferred: Vec::new(),
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            pending: PendingDraw::None,
        }
    }

    /// Loads a sketch from a JSON file written by [`Self::save_json`].
    pub fn load_json(path: &Path) -> Result<Self, SketchEditorError> {
        let text = std::fs::read_to_string(path).map_err(|e| SketchEditorError::Io {
            path: path.display().to_string(),
            message: e.to_string(),
        })?;
        let profile: SketchProfile =
            serde_json::from_str(&text).map_err(|e| SketchEditorError::Json(e.to_string()))?;
        profile.validate()?;
        Ok(Self::new(profile))
    }

    /// Writes the profile through the existing `SketchProfile` serde contract.
    pub fn save_json(&self, path: &Path) -> Result<(), SketchEditorError> {
        let text = serde_json::to_string_pretty(&self.profile)
            .map_err(|e| SketchEditorError::Json(e.to_string()))?;
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent).map_err(|e| SketchEditorError::Io {
                    path: parent.display().to_string(),
                    message: e.to_string(),
                })?;
            }
        }
        std::fs::write(path, text).map_err(|e| SketchEditorError::Io {
            path: path.display().to_string(),
            message: e.to_string(),
        })
    }

    /// Canonical profile JSON string (round-trips through
    /// [`SketchEditor::from_json`]).
    pub fn to_json(&self) -> Result<String, SketchEditorError> {
        serde_json::to_string(&self.profile).map_err(|e| SketchEditorError::Json(e.to_string()))
    }

    /// Loads a profile from JSON text.
    pub fn from_json(text: &str) -> Result<Self, SketchEditorError> {
        let profile: SketchProfile =
            serde_json::from_str(text).map_err(|e| SketchEditorError::Json(e.to_string()))?;
        profile.validate()?;
        Ok(Self::new(profile))
    }

    // ------------------------------------------------------------------
    // Undo / redo
    // ------------------------------------------------------------------

    fn record(&mut self) {
        self.undo_stack.push(self.profile.clone());
        if self.undo_stack.len() > UNDO_CAPACITY {
            self.undo_stack.remove(0);
        }
        self.redo_stack.clear();
    }

    pub fn can_undo(&self) -> bool {
        !self.undo_stack.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redo_stack.is_empty()
    }

    pub fn undo_depth(&self) -> usize {
        self.undo_stack.len()
    }

    /// Restores the previous profile snapshot. Returns false when empty.
    pub fn undo(&mut self) -> bool {
        let Some(prev) = self.undo_stack.pop() else {
            return false;
        };
        self.redo_stack.push(self.profile.clone());
        self.profile = prev;
        self.selection.clear();
        self.pending = PendingDraw::None;
        true
    }

    /// Re-applies the last undone snapshot. Returns false when empty.
    pub fn redo(&mut self) -> bool {
        let Some(next) = self.redo_stack.pop() else {
            return false;
        };
        self.undo_stack.push(self.profile.clone());
        self.profile = next;
        self.selection.clear();
        self.pending = PendingDraw::None;
        true
    }

    // ------------------------------------------------------------------
    // Plane
    // ------------------------------------------------------------------

    /// Sets the sketch plane after validating its frame. Geometry is unchanged
    /// (sketch coordinates are local to the plane).
    pub fn set_plane(&mut self, plane: SketchPlane) -> Result<(), AdvSketchError> {
        plane.validate()?;
        self.record();
        self.profile.plane = plane;
        Ok(())
    }

    // ------------------------------------------------------------------
    // Point / geometry creation
    // ------------------------------------------------------------------

    fn next_point_id(&self) -> usize {
        self.profile
            .points
            .iter()
            .map(|p| p.id)
            .max()
            .map(|m| m + 1)
            .unwrap_or(0)
    }

    fn push_point(
        &mut self,
        x: f64,
        y: f64,
        fixed: bool,
        created: &mut Vec<usize>,
    ) -> Result<usize, AdvSketchError> {
        if !x.is_finite() || !y.is_finite() {
            return Err(AdvSketchError::NonFinite {
                field: "point".to_string(),
            });
        }
        let id = self.next_point_id();
        self.profile.points.push(AdvPoint { id, x, y, fixed });
        created.push(id);
        Ok(id)
    }

    /// Adds a free point and returns its id.
    pub fn add_point(&mut self, x: f64, y: f64, fixed: bool) -> Result<usize, AdvSketchError> {
        if !x.is_finite() || !y.is_finite() {
            return Err(AdvSketchError::NonFinite {
                field: "point".to_string(),
            });
        }
        self.record();
        let mut created = Vec::new();
        let id = self.push_point(x, y, fixed, &mut created)?;
        Ok(id)
    }

    /// Sets a point's fixed flag (a fixed point is not a solver variable).
    pub fn set_point_fixed(&mut self, id: usize, fixed: bool) -> Result<(), AdvSketchError> {
        let Some(p) = self.profile.points.iter().position(|p| p.id == id) else {
            return Err(AdvSketchError::UnknownPoint(id));
        };
        self.record();
        self.profile.points[p].fixed = fixed;
        Ok(())
    }

    fn push_constraint_raw(&mut self, c: AdvancedConstraint) -> u64 {
        self.profile.constraints.push(c);
        self.profile.ensure_constraint_meta();
        let ids = self.profile.constraint_ids();
        ids.last().copied().unwrap_or(1)
    }

    /// Applies horizontal/vertical inference to a drawn segment and returns
    /// the auto constraint id when one was added.
    fn infer_hv(
        &mut self,
        a: [f64; 2],
        b: [f64; 2],
        pa: usize,
        pb: usize,
        out: &mut DrawOutcome,
    ) -> Option<[f64; 2]> {
        if !self.h_v_inference {
            return None;
        }
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let tol = HV_INFERENCE_ANGLE_DEG.to_radians().tan();
        if dx.abs() <= MIN_DRAW_SIZE_M && dy.abs() <= MIN_DRAW_SIZE_M {
            return None;
        }
        if dy.abs() <= tol * dx.abs() {
            let id = self.push_constraint_raw(AdvancedConstraint::Horizontal { a: pa, b: pb });
            out.constraint_ids.push(id);
            out.inferred.push("horizontal".to_string());
            Some([b[0], a[1]])
        } else if dx.abs() <= tol * dy.abs() {
            let id = self.push_constraint_raw(AdvancedConstraint::Vertical { a: pa, b: pb });
            out.constraint_ids.push(id);
            out.inferred.push("vertical".to_string());
            Some([a[0], b[1]])
        } else {
            None
        }
    }

    /// Adds a line segment. Construction segments go into
    /// `construction_lines`; profile segments into `lines`. When
    /// `reuse_start`/`reuse_end` name existing point ids the segment shares
    /// those points (auto-coincidence).
    pub fn add_line_with_points(
        &mut self,
        start: [f64; 2],
        end: [f64; 2],
        reuse_start: Option<usize>,
        reuse_end: Option<usize>,
    ) -> Result<(DrawOutcome, usize), AdvSketchError> {
        if start.iter().chain(end.iter()).any(|v| !v.is_finite()) {
            return Err(AdvSketchError::NonFinite {
                field: "line".to_string(),
            });
        }
        let len = (end[0] - start[0]).hypot(end[1] - start[1]);
        if len <= MIN_DRAW_SIZE_M {
            return Err(AdvSketchError::BadValue {
                field: "line.length_m".to_string(),
                value: len,
            });
        }
        for id in [reuse_start, reuse_end].into_iter().flatten() {
            if !self.profile.points.iter().any(|p| p.id == id) {
                return Err(AdvSketchError::UnknownPoint(id));
            }
        }
        self.record();
        let mut out = DrawOutcome {
            points_created: Vec::new(),
            lines_created: Vec::new(),
            circles_created: Vec::new(),
            arcs_created: Vec::new(),
            constraint_ids: Vec::new(),
            inferred: Vec::new(),
        };
        let pa = match reuse_start {
            Some(id) => id,
            None => self.push_point(start[0], start[1], false, &mut out.points_created)?,
        };
        let pb = match reuse_end {
            Some(id) => id,
            None => self.push_point(end[0], end[1], false, &mut out.points_created)?,
        };
        let a = self
            .profile
            .points
            .iter()
            .find(|p| p.id == pa)
            .map(|p| [p.x, p.y])
            .ok_or(AdvSketchError::UnknownPoint(pa))?;
        let b = self
            .profile
            .points
            .iter()
            .find(|p| p.id == pb)
            .map(|p| [p.x, p.y])
            .ok_or(AdvSketchError::UnknownPoint(pb))?;
        let inferred = self.infer_hv(a, b, pa, pb, &mut out);
        if let Some(level) = inferred {
            // Snap the free endpoint onto the inferred level direction.
            if let Some(p) = self.profile.points.iter_mut().find(|p| p.id == pb) {
                if !p.fixed {
                    p.x = level[0];
                    p.y = level[1];
                }
            }
        }
        let idx = if self.construction {
            self.profile.construction_lines.push([pa, pb]);
            self.profile.construction_lines.len() - 1
        } else {
            self.profile.lines.push([pa, pb]);
            self.profile.lines.len() - 1
        };
        out.lines_created.push(idx);
        Ok((out, idx))
    }

    /// Adds a line segment, returning its index (in `lines` or
    /// `construction_lines` according to `self.construction`).
    pub fn add_line(
        &mut self,
        start: [f64; 2],
        end: [f64; 2],
    ) -> Result<(DrawOutcome, usize), AdvSketchError> {
        self.add_line_with_points(start, end, None, None)
    }

    /// Adds an axis-aligned rectangle from two opposite corners with four
    /// lines and inferred horizontal/vertical constraints (construction mode
    /// puts all four into `construction_lines`). Corner order is normalised.
    pub fn add_rectangle(
        &mut self,
        corner_a: [f64; 2],
        corner_b: [f64; 2],
    ) -> Result<DrawOutcome, AdvSketchError> {
        if corner_a
            .iter()
            .chain(corner_b.iter())
            .any(|v| !v.is_finite())
        {
            return Err(AdvSketchError::NonFinite {
                field: "rectangle".to_string(),
            });
        }
        let x0 = corner_a[0].min(corner_b[0]);
        let x1 = corner_a[0].max(corner_b[0]);
        let y0 = corner_a[1].min(corner_b[1]);
        let y1 = corner_a[1].max(corner_b[1]);
        if (x1 - x0) <= MIN_DRAW_SIZE_M || (y1 - y0) <= MIN_DRAW_SIZE_M {
            return Err(AdvSketchError::BadValue {
                field: "rectangle.size_m".to_string(),
                value: (x1 - x0).min(y1 - y0),
            });
        }
        self.record();
        let mut out = DrawOutcome {
            points_created: Vec::new(),
            lines_created: Vec::new(),
            circles_created: Vec::new(),
            arcs_created: Vec::new(),
            constraint_ids: Vec::new(),
            inferred: Vec::new(),
        };
        let corners = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
        let mut ids = [0usize; 4];
        for (k, c) in corners.iter().enumerate() {
            ids[k] = self.push_point(c[0], c[1], false, &mut out.points_created)?;
        }
        for k in 0..4 {
            let a = ids[k];
            let b = ids[(k + 1) % 4];
            let idx = if self.construction {
                self.profile.construction_lines.push([a, b]);
                self.profile.construction_lines.len() - 1
            } else {
                self.profile.lines.push([a, b]);
                self.profile.lines.len() - 1
            };
            out.lines_created.push(idx);
            let c = if k % 2 == 0 {
                AdvancedConstraint::Horizontal { a, b }
            } else {
                AdvancedConstraint::Vertical { a, b }
            };
            let cid = self.push_constraint_raw(c);
            out.constraint_ids.push(cid);
            out.inferred
                .push(if k % 2 == 0 { "horizontal" } else { "vertical" }.to_string());
        }
        Ok(out)
    }

    /// Adds a circle with its own centre point unless `center_point` reuses an
    /// existing point id.
    pub fn add_circle_at_point(
        &mut self,
        center: [f64; 2],
        radius_m: f64,
        center_point: Option<usize>,
    ) -> Result<(DrawOutcome, usize), AdvSketchError> {
        if center.iter().any(|v| !v.is_finite()) || !radius_m.is_finite() || radius_m <= 0.0 {
            return Err(AdvSketchError::BadValue {
                field: "circle.radius_m".to_string(),
                value: radius_m,
            });
        }
        if let Some(id) = center_point {
            if !self.profile.points.iter().any(|p| p.id == id) {
                return Err(AdvSketchError::UnknownPoint(id));
            }
        }
        self.record();
        let mut out = DrawOutcome {
            points_created: Vec::new(),
            lines_created: Vec::new(),
            circles_created: Vec::new(),
            arcs_created: Vec::new(),
            constraint_ids: Vec::new(),
            inferred: Vec::new(),
        };
        let c = match center_point {
            Some(id) => id,
            None => self.push_point(center[0], center[1], false, &mut out.points_created)?,
        };
        self.profile.circles.push(SketchCircle {
            center: c,
            radius_m,
            construction: self.construction,
        });
        let idx = self.profile.circles.len() - 1;
        out.circles_created.push(idx);
        Ok((out, idx))
    }

    pub fn add_circle(
        &mut self,
        center: [f64; 2],
        radius_m: f64,
    ) -> Result<(DrawOutcome, usize), AdvSketchError> {
        self.add_circle_at_point(center, radius_m, None)
    }

    /// Adds a counter-clockwise arc from `start` to `end` around `centre`.
    /// `start`/`end` may reuse existing points; the centre may too. A zero or
    /// > 360 deg sweep is refused by `SketchProfile::validate`.
    pub fn add_arc_with_points(
        &mut self,
        center: [f64; 2],
        start: [f64; 2],
        end: [f64; 2],
        center_point: Option<usize>,
        start_point: Option<usize>,
        end_point: Option<usize>,
    ) -> Result<(DrawOutcome, usize), AdvSketchError> {
        if center
            .iter()
            .chain(start.iter())
            .chain(end.iter())
            .any(|v| !v.is_finite())
        {
            return Err(AdvSketchError::NonFinite {
                field: "arc".to_string(),
            });
        }
        for id in [center_point, start_point, end_point].into_iter().flatten() {
            if !self.profile.points.iter().any(|p| p.id == id) {
                return Err(AdvSketchError::UnknownPoint(id));
            }
        }
        self.record();
        let mut out = DrawOutcome {
            points_created: Vec::new(),
            lines_created: Vec::new(),
            circles_created: Vec::new(),
            arcs_created: Vec::new(),
            constraint_ids: Vec::new(),
            inferred: Vec::new(),
        };
        let pc = match center_point {
            Some(id) => id,
            None => self.push_point(center[0], center[1], false, &mut out.points_created)?,
        };
        let ps = match start_point {
            Some(id) => id,
            None => self.push_point(start[0], start[1], false, &mut out.points_created)?,
        };
        let pe = match end_point {
            Some(id) => id,
            None => self.push_point(end[0], end[1], false, &mut out.points_created)?,
        };
        self.profile.arcs.push(SketchArc {
            center: pc,
            start: ps,
            end: pe,
            construction: self.construction,
        });
        let idx = self.profile.arcs.len() - 1;
        // Validate the arc's geometry immediately; roll back on refusal.
        if let Err(err) = self.profile.validate() {
            if let Some(p) = self.undo_stack.pop() {
                self.profile = p;
            }
            return Err(err);
        }
        out.arcs_created.push(idx);
        Ok((out, idx))
    }

    pub fn add_arc(
        &mut self,
        center: [f64; 2],
        start: [f64; 2],
        end: [f64; 2],
    ) -> Result<(DrawOutcome, usize), AdvSketchError> {
        self.add_arc_with_points(center, start, end, None, None, None)
    }

    /// Adds a chain of lines through the given points. When `closed`, a final
    /// segment returns to the first point (sharing its point id).
    pub fn add_polyline(
        &mut self,
        points: &[[f64; 2]],
        closed: bool,
    ) -> Result<DrawOutcome, AdvSketchError> {
        if points.len() < 2 {
            return Err(AdvSketchError::BadValue {
                field: "polyline.point_count".to_string(),
                value: points.len() as f64,
            });
        }
        if points.iter().flatten().any(|v| !v.is_finite()) {
            return Err(AdvSketchError::NonFinite {
                field: "polyline".to_string(),
            });
        }
        self.record();
        let mut out = DrawOutcome {
            points_created: Vec::new(),
            lines_created: Vec::new(),
            circles_created: Vec::new(),
            arcs_created: Vec::new(),
            constraint_ids: Vec::new(),
            inferred: Vec::new(),
        };
        let mut ids = Vec::with_capacity(points.len());
        for p in points {
            ids.push(self.push_point(p[0], p[1], false, &mut out.points_created)?);
        }
        let mut chain = ids.clone();
        if closed {
            chain.push(ids[0]);
        }
        for pair in chain.windows(2) {
            let a = pair[0];
            let b = pair[1];
            let (pa, pb) = (
                self.profile
                    .points
                    .iter()
                    .find(|p| p.id == a)
                    .map(|p| [p.x, p.y]),
                self.profile
                    .points
                    .iter()
                    .find(|p| p.id == b)
                    .map(|p| [p.x, p.y]),
            );
            let (Some(pa), Some(pb)) = (pa, pb) else {
                if let Some(p) = self.undo_stack.pop() {
                    self.profile = p;
                }
                return Err(AdvSketchError::UnknownPoint(a));
            };
            let len = (pb[0] - pa[0]).hypot(pb[1] - pa[1]);
            if len <= MIN_DRAW_SIZE_M {
                if let Some(p) = self.undo_stack.pop() {
                    self.profile = p;
                }
                return Err(AdvSketchError::BadValue {
                    field: "polyline.segment_length_m".to_string(),
                    value: len,
                });
            }
            let inferred = self.infer_hv(pa, pb, a, b, &mut out);
            if let Some(level) = inferred {
                if let Some(p) = self.profile.points.iter_mut().find(|p| p.id == b) {
                    if !p.fixed {
                        p.x = level[0];
                        p.y = level[1];
                    }
                }
            }
            let idx = if self.construction {
                self.profile.construction_lines.push([a, b]);
                self.profile.construction_lines.len() - 1
            } else {
                self.profile.lines.push([a, b]);
                self.profile.lines.len() - 1
            };
            out.lines_created.push(idx);
        }
        Ok(out)
    }

    // ------------------------------------------------------------------
    // Selection, hit testing, deletion
    // ------------------------------------------------------------------

    pub fn select(&mut self, entity: EntityRef, additive: bool) {
        if !additive {
            self.selection.clear();
        }
        if !self.selection.contains(&entity) {
            self.selection.push(entity);
        }
    }

    pub fn deselect(&mut self, entity: EntityRef) {
        self.selection.retain(|e| *e != entity);
    }

    pub fn clear_selection(&mut self) {
        self.selection.clear();
    }

    /// Point coordinates for an id, or `None`.
    fn point_xy(&self, id: usize) -> Option<[f64; 2]> {
        self.profile
            .points
            .iter()
            .find(|p| p.id == id)
            .map(|p| [p.x, p.y])
    }

    /// Deterministic hit test in world coordinates within the screen-space
    /// tolerance. Points win ties, then lines, then circles, then arcs.
    pub fn hit_test(
        &self,
        cursor_world: [f64; 2],
        tolerance_px: f64,
    ) -> Result<Option<EntityRef>, AdvSketchError> {
        let tol = self.view.world_tolerance(tolerance_px)?;
        let dist = |p: [f64; 2]| (p[0] - cursor_world[0]).hypot(p[1] - cursor_world[1]);
        let mut best: Option<(f64, u8, EntityRef)> = None;
        let mut consider = |d: f64, rank: u8, e: EntityRef| {
            if d <= tol {
                let better = match &best {
                    None => true,
                    Some((bd, br, _)) => d < *bd || (d == *bd && rank < *br),
                };
                if better {
                    best = Some((d, rank, e));
                }
            }
        };
        for p in &self.profile.points {
            consider(dist([p.x, p.y]), 0, EntityRef::Point { id: p.id });
        }
        for (i, line) in self.profile.lines.iter().enumerate() {
            if let (Some(a), Some(b)) = (self.point_xy(line[0]), self.point_xy(line[1])) {
                consider(
                    point_segment_distance(cursor_world, a, b),
                    1,
                    EntityRef::Line { index: i },
                );
            }
        }
        for (i, line) in self.profile.construction_lines.iter().enumerate() {
            if let (Some(a), Some(b)) = (self.point_xy(line[0]), self.point_xy(line[1])) {
                consider(
                    point_segment_distance(cursor_world, a, b),
                    1,
                    EntityRef::Line { index: i },
                );
            }
        }
        for (i, c) in self.profile.circles.iter().enumerate() {
            if let Some(center) = self.point_xy(c.center) {
                let d = ((dist(center) - c.radius_m).abs()).abs();
                consider(d, 2, EntityRef::Circle { index: i });
            }
        }
        for (i, a) in self.profile.arcs.iter().enumerate() {
            if let (Some(c), Some(s), Some(e)) = (
                self.point_xy(a.center),
                self.point_xy(a.start),
                self.point_xy(a.end),
            ) {
                let r = (s[0] - c[0]).hypot(s[1] - c[1]);
                let ang = (cursor_world[1] - c[1])
                    .atan2(cursor_world[0] - c[0])
                    .to_degrees()
                    .rem_euclid(360.0);
                let a0 = (s[1] - c[1])
                    .atan2(s[0] - c[0])
                    .to_degrees()
                    .rem_euclid(360.0);
                let a1 = (e[1] - c[1])
                    .atan2(e[0] - c[0])
                    .to_degrees()
                    .rem_euclid(360.0);
                let sweep = (a1 - a0).rem_euclid(360.0);
                let rel = (ang - a0).rem_euclid(360.0);
                if rel <= sweep + 1e-9 {
                    let chord = (dist(c) - r).abs();
                    consider(chord, 3, EntityRef::Arc { index: i });
                }
            }
        }
        Ok(best.map(|(_, _, e)| e))
    }

    fn constraint_uses_reference(&self, reference: &str) -> Option<u64> {
        let ids = self.profile.constraint_ids();
        for (i, c) in self.profile.constraints.iter().enumerate() {
            if c.references().iter().any(|r| r == reference) {
                return Some(ids.get(i).copied().unwrap_or((i + 1) as u64));
            }
        }
        None
    }

    fn constraint_uses_point(&self, id: usize) -> Option<u64> {
        self.constraint_uses_reference(&format!("point:{id}"))
    }

    fn constraint_uses_line(&self, a: usize, b: usize) -> Option<u64> {
        self.constraint_uses_reference(&format!("line:{a}-{b}"))
            .or_else(|| self.constraint_uses_reference(&format!("line:{b}-{a}")))
    }

    fn constraint_uses_circle(&self, idx: usize) -> Option<u64> {
        self.constraint_uses_reference(&format!("circle:{idx}"))
    }

    /// Deletes one entity. Refuses by name when a constraint references it
    /// (`GeometryInUse` naming the constraint id); deletes the entity and any
    /// now-unused helper points. Returns the deleted entity's point cleanup.
    pub fn delete_entity(&mut self, entity: EntityRef) -> Result<(), AdvSketchError> {
        match entity {
            EntityRef::Point { id } => {
                if self.profile.points.iter().all(|p| p.id != id) {
                    return Err(AdvSketchError::UnknownPoint(id));
                }
                if let Some(cid) = self.constraint_uses_point(id) {
                    return Err(AdvSketchError::GeometryInUse(format!("point:{id}"), cid));
                }
                let used_by = self.profile.lines.iter().any(|l| l[0] == id || l[1] == id)
                    || self
                        .profile
                        .construction_lines
                        .iter()
                        .any(|l| l[0] == id || l[1] == id)
                    || self.profile.circles.iter().any(|c| c.center == id)
                    || self
                        .profile
                        .arcs
                        .iter()
                        .any(|a| a.center == id || a.start == id || a.end == id)
                    || self.profile.ellipses.iter().any(|e| e.center == id)
                    || self
                        .profile
                        .splines
                        .iter()
                        .any(|s| s.control_points.contains(&id));
                if used_by {
                    return Err(AdvSketchError::GeometryReferenced(
                        format!("point:{id}"),
                        "sketch geometry".to_string(),
                    ));
                }
                self.record();
                self.profile.points.retain(|p| p.id != id);
                self.selection.retain(|e| *e != entity);
                Ok(())
            }
            EntityRef::Line { index } => {
                let (a, b) = if index < self.profile.lines.len() {
                    let l = self.profile.lines[index];
                    (l[0], l[1])
                } else {
                    let ci = index.saturating_sub(self.profile.lines.len());
                    let l = *self.profile.construction_lines.get(ci).ok_or(
                        AdvSketchError::GeometryReferenced(
                            format!("line:{index}"),
                            "out of range".to_string(),
                        ),
                    )?;
                    (l[0], l[1])
                };
                if let Some(cid) = self
                    .constraint_uses_line(a, b)
                    .or_else(|| self.constraint_uses_point(a))
                    .or_else(|| self.constraint_uses_point(b))
                {
                    return Err(AdvSketchError::GeometryInUse(format!("line:{a}-{b}"), cid));
                }
                self.record();
                if index < self.profile.lines.len() {
                    self.profile.lines.remove(index);
                } else {
                    let ci = index - self.profile.lines.len();
                    if ci < self.profile.construction_lines.len() {
                        self.profile.construction_lines.remove(ci);
                    }
                }
                self.cleanup_points(&[a, b]);
                self.selection.clear();
                Ok(())
            }
            EntityRef::Circle { index } => {
                let c =
                    *self
                        .profile
                        .circles
                        .get(index)
                        .ok_or(AdvSketchError::GeometryReferenced(
                            format!("circle:{index}"),
                            "out of range".to_string(),
                        ))?;
                if let Some(cid) = self.constraint_uses_circle(index) {
                    return Err(AdvSketchError::GeometryInUse(
                        format!("circle:{index}"),
                        cid,
                    ));
                }
                // Constraints that reference the centre point directly also block.
                if let Some(cid) = self.constraint_uses_point(c.center) {
                    return Err(AdvSketchError::GeometryInUse(
                        format!("point:{}", c.center),
                        cid,
                    ));
                }
                self.record();
                self.profile.circles.remove(index);
                self.cleanup_points(&[c.center]);
                self.selection.clear();
                Ok(())
            }
            EntityRef::Arc { index } => {
                let a = self.profile.arcs.get(index).cloned().ok_or(
                    AdvSketchError::GeometryReferenced(
                        format!("arc:{index}"),
                        "out of range".to_string(),
                    ),
                )?;
                for pid in [a.center, a.start, a.end] {
                    if let Some(cid) = self.constraint_uses_point(pid) {
                        return Err(AdvSketchError::GeometryInUse(format!("point:{pid}"), cid));
                    }
                }
                self.record();
                self.profile.arcs.remove(index);
                self.cleanup_points(&[a.center, a.start, a.end]);
                self.selection.clear();
                Ok(())
            }
        }
    }

    /// Removes helper points that no entity or constraint references any more.
    /// Point ids are stable, so remaining references stay valid.
    fn cleanup_points(&mut self, candidates: &[usize]) {
        for &id in candidates {
            let used = self.profile.lines.iter().any(|l| l[0] == id || l[1] == id)
                || self
                    .profile
                    .construction_lines
                    .iter()
                    .any(|l| l[0] == id || l[1] == id)
                || self.profile.circles.iter().any(|c| c.center == id)
                || self
                    .profile
                    .arcs
                    .iter()
                    .any(|a| a.center == id || a.start == id || a.end == id)
                || self.profile.ellipses.iter().any(|e| e.center == id)
                || self
                    .profile
                    .splines
                    .iter()
                    .any(|s| s.control_points.contains(&id))
                || self.constraint_uses_point(id).is_some();
            if !used {
                self.profile.points.retain(|p| p.id != id);
            }
        }
    }

    /// Deletes every selected entity; stops at the first refusal, leaving
    /// already-deleted entities removed (the caller may undo).
    pub fn delete_selected(&mut self) -> Result<Vec<EntityRef>, AdvSketchError> {
        let selected = self.selection.clone();
        let mut removed = Vec::new();
        for e in selected {
            self.delete_entity(e)?;
            removed.push(e);
        }
        Ok(removed)
    }

    // ------------------------------------------------------------------
    // Snapping
    // ------------------------------------------------------------------

    /// Deterministic snap query at a world cursor position. Candidate targets
    /// are ordered by (pixel distance, kind rank, source id); ties are broken
    /// by the smaller source index, never by iteration randomness.
    pub fn snap_at(
        &self,
        cursor_world: [f64; 2],
        tolerance_px: f64,
    ) -> Result<Option<SnapResult>, AdvSketchError> {
        let tol_m = self.view.world_tolerance(tolerance_px)?;
        if cursor_world.iter().any(|v| !v.is_finite()) {
            return Err(AdvSketchError::NonFinite {
                field: "snap.cursor".to_string(),
            });
        }
        struct Candidate {
            kind_rank: u8,
            source_rank: usize,
            position: [f64; 2],
            kind: SnapKind,
            existing_point: Option<usize>,
            source: String,
        }
        let mut cands: Vec<Candidate> = Vec::new();
        for p in &self.profile.points {
            cands.push(Candidate {
                kind_rank: 0,
                source_rank: p.id,
                position: [p.x, p.y],
                kind: SnapKind::Endpoint,
                existing_point: Some(p.id),
                source: format!("point:{}", p.id),
            });
        }
        for (i, line) in self
            .profile
            .lines
            .iter()
            .chain(self.profile.construction_lines.iter())
            .enumerate()
        {
            let Some(a) = self.point_xy(line[0]) else {
                continue;
            };
            let Some(b) = self.point_xy(line[1]) else {
                continue;
            };
            cands.push(Candidate {
                kind_rank: 1,
                source_rank: i,
                position: [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5],
                kind: SnapKind::Midpoint,
                existing_point: None,
                source: format!("line:{}-{}", line[0], line[1]),
            });
        }
        for (i, c) in self.profile.circles.iter().enumerate() {
            if let Some(p) = self.point_xy(c.center) {
                cands.push(Candidate {
                    kind_rank: 2,
                    source_rank: i,
                    position: p,
                    kind: SnapKind::CircleCenter,
                    existing_point: Some(c.center),
                    source: format!("circle:{i}"),
                });
            }
        }
        for (i, a) in self.profile.arcs.iter().enumerate() {
            if let Some(p) = self.point_xy(a.center) {
                cands.push(Candidate {
                    kind_rank: 3,
                    source_rank: i,
                    position: p,
                    kind: SnapKind::ArcCenter,
                    existing_point: Some(a.center),
                    source: format!("arc:{i}"),
                });
            }
        }
        // Line-line intersections (profile and construction segments).
        let all_lines: Vec<[usize; 2]> = self
            .profile
            .lines
            .iter()
            .chain(self.profile.construction_lines.iter())
            .copied()
            .collect();
        for i in 0..all_lines.len() {
            for j in (i + 1)..all_lines.len() {
                let (a, b) = match (
                    self.point_xy(all_lines[i][0]),
                    self.point_xy(all_lines[i][1]),
                ) {
                    (Some(a), Some(b)) => (a, b),
                    _ => continue,
                };
                let (c, d) = match (
                    self.point_xy(all_lines[j][0]),
                    self.point_xy(all_lines[j][1]),
                ) {
                    (Some(c), Some(d)) => (c, d),
                    _ => continue,
                };
                if let Some(p) = line_line_intersection(a, b, c, d) {
                    // If the intersection coincides with an existing point the
                    // endpoint candidate already covers it with rank 0.
                    let existing = self
                        .profile
                        .points
                        .iter()
                        .find(|pt| (pt.x - p[0]).hypot(pt.y - p[1]) <= 1e-9)
                        .map(|pt| pt.id);
                    cands.push(Candidate {
                        kind_rank: 4,
                        source_rank: i * 1000 + j,
                        position: p,
                        kind: SnapKind::Intersection,
                        existing_point: existing,
                        source: format!("intersection:{i}x{j}"),
                    });
                }
            }
        }
        let mut best: Option<(f64, u8, usize, SnapResult)> = None;
        for c in cands {
            let dist_m = (c.position[0] - cursor_world[0]).hypot(c.position[1] - cursor_world[1]);
            if dist_m > tol_m {
                continue;
            }
            let dist_px = dist_m * self.view.zoom_px_per_m;
            let better = match &best {
                None => true,
                Some((bd, br, bs, _)) => {
                    dist_px < bd - 1e-12
                        || ((dist_px - bd).abs() <= 1e-12
                            && (c.kind_rank < *br || (c.kind_rank == *br && c.source_rank < *bs)))
                }
            };
            if better {
                best = Some((
                    dist_px,
                    c.kind_rank,
                    c.source_rank,
                    SnapResult {
                        kind: c.kind,
                        position_m: c.position,
                        distance_px: dist_px,
                        existing_point: c.existing_point,
                        source: c.source,
                        auto_coincident: c.existing_point.is_some() && c.kind != SnapKind::Midpoint,
                    },
                ));
            }
        }
        Ok(best.map(|(_, _, _, r)| r))
    }

    /// Updates the visible snap indicator from a hover cursor.
    pub fn hover_snap(
        &mut self,
        cursor_world: [f64; 2],
        tolerance_px: f64,
    ) -> Result<Option<SnapResult>, AdvSketchError> {
        let s = self.snap_at(cursor_world, tolerance_px)?;
        self.snap_indicator = s.clone();
        Ok(s)
    }

    pub fn clear_snap_indicator(&mut self) {
        self.snap_indicator = None;
    }

    // ------------------------------------------------------------------
    // Tool click pipeline
    // ------------------------------------------------------------------

    pub fn set_tool(&mut self, tool: SketchTool) {
        self.tool = tool;
        self.pending = PendingDraw::None;
        self.last_inferred.clear();
    }

    pub fn set_construction(&mut self, construction: bool) {
        self.construction = construction;
    }

    pub fn cancel_pending(&mut self) {
        self.pending = PendingDraw::None;
    }

    pub fn has_pending(&self) -> bool {
        !matches!(self.pending, PendingDraw::None)
    }

    /// One canvas click in world coordinates with the active tool. Snapping
    /// is applied against the current `view` and `snap_tolerance_px`. Returns
    /// the draw outcome when the click completed a shape (or `None` when it
    /// only started/continued one).
    pub fn canvas_click(
        &mut self,
        cursor_world: [f64; 2],
        tolerance_px: f64,
    ) -> Result<Option<DrawOutcome>, AdvSketchError> {
        let snap = self.snap_at(cursor_world, tolerance_px)?;
        self.snap_indicator = snap.clone();
        let pt = snap.as_ref().map(|s| s.position_m).unwrap_or(cursor_world);
        match self.tool {
            SketchTool::Select => {
                match self.hit_test(cursor_world, tolerance_px)? {
                    Some(e) => self.select(e, false),
                    None => self.clear_selection(),
                }
                Ok(None)
            }
            SketchTool::Line => match self.pending.clone() {
                PendingDraw::Line { start, start_point } => {
                    let reuse_end = snap.as_ref().and_then(|s| s.existing_point);
                    let (out, _) = self.add_line_with_points(start, pt, start_point, reuse_end)?;
                    self.last_inferred = out.inferred.clone();
                    self.pending = PendingDraw::None;
                    Ok(Some(out))
                }
                _ => {
                    self.pending = PendingDraw::Line {
                        start: pt,
                        start_point: snap.as_ref().and_then(|s| s.existing_point),
                    };
                    Ok(None)
                }
            },
            SketchTool::Rectangle => match self.pending.clone() {
                PendingDraw::Rectangle { start, .. } => {
                    let out = self.add_rectangle(start, pt)?;
                    self.last_inferred = out.inferred.clone();
                    self.pending = PendingDraw::None;
                    Ok(Some(out))
                }
                _ => {
                    self.pending = PendingDraw::Rectangle {
                        start: pt,
                        start_point: snap.as_ref().and_then(|s| s.existing_point),
                    };
                    Ok(None)
                }
            },
            SketchTool::Circle => match self.pending.clone() {
                PendingDraw::Circle {
                    center,
                    center_point,
                } => {
                    let radius = (pt[0] - center[0]).hypot(pt[1] - center[1]);
                    let (out, _) = self.add_circle_at_point(center, radius, center_point)?;
                    self.pending = PendingDraw::None;
                    Ok(Some(out))
                }
                _ => {
                    self.pending = PendingDraw::Circle {
                        center: pt,
                        center_point: snap.as_ref().and_then(|s| s.existing_point),
                    };
                    Ok(None)
                }
            },
            SketchTool::Arc => match self.pending.clone() {
                PendingDraw::Arc {
                    center,
                    center_point,
                    start: None,
                    ..
                } => {
                    self.pending = PendingDraw::Arc {
                        center,
                        center_point,
                        start: Some(pt),
                        start_point: snap.as_ref().and_then(|s| s.existing_point),
                    };
                    Ok(None)
                }
                PendingDraw::Arc {
                    center,
                    center_point,
                    start: Some(start),
                    start_point,
                } => {
                    let (out, _) = self.add_arc_with_points(
                        center,
                        start,
                        pt,
                        center_point,
                        start_point,
                        snap.as_ref().and_then(|s| s.existing_point),
                    )?;
                    self.pending = PendingDraw::None;
                    Ok(Some(out))
                }
                _ => {
                    self.pending = PendingDraw::Arc {
                        center: pt,
                        center_point: snap.as_ref().and_then(|s| s.existing_point),
                        start: None,
                        start_point: None,
                    };
                    Ok(None)
                }
            },
            SketchTool::Polyline => match self.pending.clone() {
                PendingDraw::Polyline {
                    first,
                    first_point,
                    last_point,
                    mut points,
                } => {
                    let reuse = snap.as_ref().and_then(|s| s.existing_point);
                    // The chain's start point is created lazily on the first
                    // segment click so a cancelled one-click chain leaves no
                    // orphan point behind.
                    let first_id = match first_point {
                        Some(id) => id,
                        None => self.add_point(first[0], first[1], false)?,
                    };
                    // Clicking the first point again closes the chain.
                    if reuse == Some(first_id) && points.len() >= 3 {
                        let (out, _) = self.close_polyline_from(first, first_id, &points)?;
                        self.pending = PendingDraw::None;
                        return Ok(Some(out));
                    }
                    let start_id = last_point.unwrap_or(first_id);
                    if reuse == Some(start_id) {
                        self.pending = PendingDraw::Polyline {
                            first,
                            first_point: Some(first_id),
                            last_point: Some(start_id),
                            points,
                        };
                        return Ok(None);
                    }
                    let start_xy = self.point_xy(start_id).unwrap_or(first);
                    let (out, _) =
                        self.add_line_with_points(start_xy, pt, Some(start_id), reuse)?;
                    let end_id = reuse
                        .or_else(|| out.points_created.last().copied())
                        .unwrap_or(start_id);
                    if points.is_empty() {
                        points.push(first_id);
                    }
                    points.push(end_id);
                    self.pending = PendingDraw::Polyline {
                        first,
                        first_point: Some(first_id),
                        last_point: Some(end_id),
                        points,
                    };
                    self.last_inferred = out.inferred.clone();
                    Ok(None)
                }
                _ => {
                    // First click creates or reuses the start point.
                    let first_point = snap.as_ref().and_then(|s| s.existing_point);
                    self.pending = PendingDraw::Polyline {
                        first: pt,
                        first_point,
                        last_point: first_point,
                        points: first_point.into_iter().collect(),
                    };
                    Ok(None)
                }
            },
        }
    }

    fn close_polyline_from(
        &mut self,
        first: [f64; 2],
        first_id: usize,
        points: &[usize],
    ) -> Result<(DrawOutcome, usize), AdvSketchError> {
        let last = *points.last().unwrap_or(&first_id);
        let start_xy = self.point_xy(last).unwrap_or(first);
        self.add_line_with_points(start_xy, first, Some(last), Some(first_id))
    }

    /// Finishes the active polyline chain without closing it (segments are
    /// committed on each click). Returns false when there is no pending
    /// polyline.
    pub fn finish_polyline(&mut self) -> Result<bool, AdvSketchError> {
        if matches!(self.pending, PendingDraw::Polyline { .. }) {
            self.pending = PendingDraw::None;
            Ok(true)
        } else {
            Ok(false)
        }
    }

    // ------------------------------------------------------------------
    // Constraints and dimensions
    // ------------------------------------------------------------------

    /// Validates one constraint against the current profile without mutating.
    fn validate_new_constraint(&self, c: &AdvancedConstraint) -> Result<(), AdvSketchError> {
        let mut probe = self.profile.clone();
        probe.constraints.push(c.clone());
        probe.validate()?;
        probe.ensure_constraint_meta();
        let _ = probe.solve(1, 1.0)?;
        Ok(())
    }

    /// Adds a constraint and returns its stable id. The profile is unchanged
    /// if the constraint names unknown geometry or a bad value.
    pub fn add_constraint(&mut self, c: AdvancedConstraint) -> Result<u64, AdvSketchError> {
        self.validate_new_constraint(&c)?;
        self.record();
        let id = self.push_constraint_raw(c);
        Ok(id)
    }

    /// Deletes a constraint by stable id.
    pub fn delete_constraint(&mut self, id: u64) -> Result<(), AdvSketchError> {
        let ids = self.profile.constraint_ids();
        let Some(pos) = ids.iter().position(|i| *i == id) else {
            return Err(AdvSketchError::UnknownConstraint(id));
        };
        self.record();
        self.profile.ensure_constraint_meta();
        if pos < self.profile.constraints.len() {
            self.profile.constraints.remove(pos);
        }
        if pos < self.profile.constraint_meta.len() {
            self.profile.constraint_meta.remove(pos);
        }
        Ok(())
    }

    /// Edits the numeric parameter of a dimension constraint and re-solves.
    /// Angular constraints edit `value_deg`; all others edit `value_m`.
    pub fn edit_dimension(
        &mut self,
        id: u64,
        new_value: f64,
    ) -> Result<AdvSolveReport, AdvSketchError> {
        if !new_value.is_finite() {
            return Err(AdvSketchError::NonFinite {
                field: "dimension".to_string(),
            });
        }
        let ids = self.profile.constraint_ids();
        let Some(pos) = ids.iter().position(|i| *i == id) else {
            return Err(AdvSketchError::UnknownConstraint(id));
        };
        let updated = match &self.profile.constraints[pos] {
            AdvancedConstraint::DistanceX { a, b, .. } => {
                if new_value < 0.0 {
                    return Err(AdvSketchError::BadValue {
                        field: "distance_x.value_m".to_string(),
                        value: new_value,
                    });
                }
                AdvancedConstraint::DistanceX {
                    a: *a,
                    b: *b,
                    value_m: new_value,
                }
            }
            AdvancedConstraint::DistanceY { a, b, .. } => {
                if new_value < 0.0 {
                    return Err(AdvSketchError::BadValue {
                        field: "distance_y.value_m".to_string(),
                        value: new_value,
                    });
                }
                AdvancedConstraint::DistanceY {
                    a: *a,
                    b: *b,
                    value_m: new_value,
                }
            }
            AdvancedConstraint::Distance { a, b, .. } => {
                if new_value <= 0.0 {
                    return Err(AdvSketchError::BadValue {
                        field: "distance.value_m".to_string(),
                        value: new_value,
                    });
                }
                AdvancedConstraint::Distance {
                    a: *a,
                    b: *b,
                    value_m: new_value,
                }
            }
            AdvancedConstraint::Radius { circle, .. } => {
                if new_value <= 0.0 {
                    return Err(AdvSketchError::BadValue {
                        field: "radius.value_m".to_string(),
                        value: new_value,
                    });
                }
                AdvancedConstraint::Radius {
                    circle: *circle,
                    value_m: new_value,
                }
            }
            AdvancedConstraint::Diameter { circle, .. } => {
                if new_value <= 0.0 {
                    return Err(AdvSketchError::BadValue {
                        field: "diameter.value_m".to_string(),
                        value: new_value,
                    });
                }
                AdvancedConstraint::Diameter {
                    circle: *circle,
                    value_m: new_value,
                }
            }
            AdvancedConstraint::Angle { line_a, line_b, .. } => AdvancedConstraint::Angle {
                line_a: *line_a,
                line_b: *line_b,
                value_deg: new_value,
            },
            AdvancedConstraint::Fixed { point, y_m, .. } => AdvancedConstraint::Fixed {
                point: *point,
                x_m: new_value,
                y_m: *y_m,
            },
            _ => {
                return Err(AdvSketchError::BadValue {
                    field: "constraint.is_dimension".to_string(),
                    value: 0.0,
                });
            }
        };
        self.record();
        self.profile.constraints[pos] = updated;
        self.profile.ensure_constraint_meta();
        let rep = self.solve()?;
        Ok(rep)
    }

    /// Constraint rows with stable ids and last diagnostics.
    pub fn constraint_summaries(&self) -> Vec<ConstraintSummary> {
        let ids = self.profile.constraint_ids();
        let mut out = Vec::with_capacity(self.profile.constraints.len());
        for (i, c) in self.profile.constraints.iter().enumerate() {
            let id = ids.get(i).copied().unwrap_or((i + 1) as u64);
            let meta = self
                .profile
                .constraint_meta
                .get(i)
                .cloned()
                .unwrap_or_else(|| ConstraintMeta::fresh(id, c));
            out.push(ConstraintSummary {
                id,
                kind: c.kind_name().to_string(),
                references: meta.references.clone(),
                parameters: meta
                    .parameters
                    .iter()
                    .map(|p| (p.name.clone(), p.value))
                    .collect(),
                valid: meta.valid,
                error: meta.error.clone(),
            });
        }
        out
    }

    // ------------------------------------------------------------------
    // Solve / diagnostics / profile validation / wire
    // ------------------------------------------------------------------

    /// Solves with the default budget and records the report/status.
    pub fn solve(&mut self) -> Result<AdvSolveReport, AdvSketchError> {
        let rep = self.profile.solve(DEFAULT_SOLVE_ITERS, DEFAULT_SOLVE_TOL)?;
        self.last_status = Some(SketchStatus::from_report_status(&rep.status));
        self.last_report = Some(rep.clone());
        Ok(rep)
    }

    /// Full diagnostics: solve, report status, invalid constraint ids and
    /// structured profile validation outcome.
    pub fn diagnose(&mut self) -> Result<SketchDiagnostics, AdvSketchError> {
        let rep = self.solve()?;
        let invalid_constraints = rep
            .diagnostics
            .iter()
            .filter(|d| !d.satisfied)
            .map(|d| d.constraint_id)
            .collect();
        let profile = match self.profile.validate_profile() {
            Ok(r) => Ok(r),
            Err(e) => Err(format!("{}: {e}", error_code(&e))),
        };
        Ok(SketchDiagnostics {
            status: SketchStatus::from_report_status(&rep.status),
            status_label: SketchStatus::from_report_status(&rep.status)
                .label()
                .to_string(),
            converged: rep.converged,
            free_dofs: rep.free_dofs,
            redundant_equations: rep.redundant_equations,
            constraints: rep.diagnostics.clone(),
            invalid_constraints,
            profile,
        })
    }

    /// Structured profile validation.
    pub fn validate_profile(&self) -> Result<ProfileReport, AdvSketchError> {
        self.profile.validate_profile()
    }

    /// Exact-wire extraction for the exact kernel.
    pub fn exact_wire_segments(&self) -> Result<Vec<WireSegment>, AdvSketchError> {
        self.profile.exact_wire_segments()
    }

    /// Builds the exact `ExtrudeWire` CAD operation from this sketch.
    pub fn extrude_operation(
        &self,
        depth_m: f64,
        symmetric: bool,
    ) -> Result<CadOperation, AdvSketchError> {
        self.profile.extrude_wire_operation(depth_m, symmetric)
    }
}

/// Stable machine-readable code for each sketch error (for reports/UI).
pub fn error_code(e: &AdvSketchError) -> &'static str {
    match e {
        AdvSketchError::UnknownPoint(_) => "unknown_point",
        AdvSketchError::DuplicatePoint(_) => "duplicate_point",
        AdvSketchError::UnknownCircle { .. } => "unknown_circle",
        AdvSketchError::BadValue { .. } => "bad_value",
        AdvSketchError::NonFinite { .. } => "non_finite",
        AdvSketchError::BadTolerance(_) => "bad_tolerance",
        AdvSketchError::DidNotConverge(_) => "did_not_converge",
        AdvSketchError::Stalled { .. } => "stalled",
        AdvSketchError::OpenProfile(_, _) => "open_profile",
        AdvSketchError::DegenerateLoop(_) => "degenerate_loop",
        AdvSketchError::BadSpline(_) => "bad_spline",
        AdvSketchError::NegativeRadius(_, _) => "negative_radius",
        AdvSketchError::UnknownPlaneKind(_) => "unknown_plane_kind",
        AdvSketchError::BadPlaneFrame(_) => "bad_plane_frame",
        AdvSketchError::FacePlaneWithoutReference => "face_plane_without_reference",
        AdvSketchError::PointOffPlane { .. } => "point_off_plane",
        AdvSketchError::ZeroLengthLine { .. } => "zero_length_line",
        AdvSketchError::DuplicateEntity { .. } => "duplicate_entity",
        AdvSketchError::SelfIntersection { .. } => "self_intersection",
        AdvSketchError::InvalidArc { .. } => "invalid_arc",
        AdvSketchError::UnsupportedProfileEntity { .. } => "unsupported_profile_entity",
        AdvSketchError::OverlappingContours { .. } => "overlapping_contours",
        AdvSketchError::ExactWireRefused(_) => "exact_wire_refused",
        AdvSketchError::UnknownConstraint(_) => "unknown_constraint",
        AdvSketchError::GeometryInUse(_, _) | AdvSketchError::GeometryReferenced(_, _) => {
            "geometry_in_use"
        }
    }
}

fn point_segment_distance(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len2 = dx * dx + dy * dy;
    if len2 <= 0.0 {
        return (p[0] - a[0]).hypot(p[1] - a[1]);
    }
    let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0);
    (p[0] - (a[0] + t * dx)).hypot(p[1] - (a[1] + t * dy))
}

fn line_line_intersection(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> Option<[f64; 2]> {
    let r = [b[0] - a[0], b[1] - a[1]];
    let s = [d[0] - c[0], d[1] - c[1]];
    let denom = r[0] * s[1] - r[1] * s[0];
    let scale = r[0]
        .abs()
        .max(r[1].abs())
        .max(s[0].abs())
        .max(s[1].abs())
        .max(1.0);
    if denom.abs() <= 1e-12 * scale * scale {
        return None;
    }
    let qmp = [c[0] - a[0], c[1] - a[1]];
    let t = (qmp[0] * s[1] - qmp[1] * s[0]) / denom;
    let u = (qmp[0] * r[1] - qmp[1] * r[0]) / denom;
    let eps = 1e-9;
    if (-eps..=1.0 + eps).contains(&t) && (-eps..=1.0 + eps).contains(&u) {
        Some([a[0] + t * r[0], a[1] + t * r[1]])
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn editor_with_zoom() -> SketchEditor {
        SketchEditor {
            view: ViewTransform::new(1000.0, [400.0, 300.0]).unwrap(),
            snap_tolerance_px: 10.0,
            ..SketchEditor::default()
        }
    }

    fn constrained_rectangle() -> (SketchEditor, Vec<u64>) {
        let mut ed = editor_with_zoom();
        ed.set_construction(false);
        let out = ed.add_rectangle([0.0, 0.0], [0.02, 0.01]).unwrap();
        let mut ids = out.constraint_ids.clone();
        ed.set_point_fixed(0, true).unwrap();
        let w = ed
            .add_constraint(AdvancedConstraint::DistanceX {
                a: 0,
                b: 1,
                value_m: 0.02,
            })
            .unwrap();
        let h = ed
            .add_constraint(AdvancedConstraint::DistanceY {
                a: 1,
                b: 2,
                value_m: 0.01,
            })
            .unwrap();
        ids.push(w);
        ids.push(h);
        (ed, ids)
    }

    #[test]
    fn rectangle_dims_and_fixed_point_are_fully_constrained() {
        let (mut ed, _) = constrained_rectangle();
        let rep = ed.solve().unwrap();
        assert!(rep.converged, "{rep:?}");
        assert_eq!(rep.free_dofs, 0, "{rep:?}");
        assert_eq!(rep.status, "fully-constrained", "{rep:?}");
        assert_eq!(
            SketchStatus::from_report_status(&rep.status),
            SketchStatus::FullyConstrained
        );
        let diag = ed.diagnose().unwrap();
        assert_eq!(diag.status_label, "Fully constrained");
        assert!(diag.invalid_constraints.is_empty(), "{diag:?}");
        assert!(diag.profile.is_ok());
        assert!(ed.constraint_summaries().iter().all(|c| c.valid));
    }

    #[test]
    fn dimension_edit_resizes_and_reports_under_constrained_until_fully_dimensioned() {
        let mut ed = editor_with_zoom();
        let out = ed.add_rectangle([0.0, 0.0], [0.02, 0.01]).unwrap();
        let _ = out;
        ed.set_point_fixed(0, true).unwrap();
        let w = ed
            .add_constraint(AdvancedConstraint::DistanceX {
                a: 0,
                b: 1,
                value_m: 0.02,
            })
            .unwrap();
        let h = ed
            .add_constraint(AdvancedConstraint::DistanceY {
                a: 1,
                b: 2,
                value_m: 0.01,
            })
            .unwrap();
        // Without the fixed corner the translation is free.
        ed.set_point_fixed(0, false).unwrap();
        let rep = ed.solve().unwrap();
        assert_eq!(rep.status, "under-constrained", "{rep:?}");
        assert_eq!(
            ed.diagnose().unwrap().status,
            SketchStatus::UnderConstrained
        );
        ed.set_point_fixed(0, true).unwrap();
        let rep = ed.edit_dimension(w, 0.03).unwrap();
        assert!(rep.converged, "{rep:?}");
        assert_eq!(rep.status, "fully-constrained");
        assert!(
            (ed.profile.points[1].x - 0.03).abs() < 1e-8,
            "{:?}",
            ed.profile.points
        );
        let _ = ed.edit_dimension(h, 0.015).unwrap();
        assert!((ed.profile.points[2].y - 0.015).abs() < 1e-8);
        // Unknown id and non-dimension refusal.
        assert!(matches!(
            ed.edit_dimension(9999, 1.0),
            Err(AdvSketchError::UnknownConstraint(9999))
        ));
        assert!(matches!(
            ed.edit_dimension(w, -1.0),
            Err(AdvSketchError::BadValue { .. })
        ));
        // Delete dimension by stable id.
        ed.delete_constraint(w).unwrap();
        assert!(!ed.profile.constraint_ids().contains(&w));
    }

    #[test]
    fn circle_diameter_constraint_and_second_contour_profile() {
        let mut ed = editor_with_zoom();
        let (_, ci) = ed.add_circle([0.05, 0.05], 0.5).unwrap();
        assert_eq!(ci, 0);
        let did = ed
            .add_constraint(AdvancedConstraint::Diameter {
                circle: 0,
                value_m: 0.004,
            })
            .unwrap();
        let rep = ed.solve().unwrap();
        assert!(rep.converged, "{rep:?}");
        assert!(
            (ed.profile.circles[0].radius_m - 0.002).abs() < 1e-9,
            "{:?}",
            ed.profile.circles
        );
        let _ = did;
        // A lone circle is one outer loop and maps to a lone Circle wire.
        let report = ed.validate_profile().unwrap();
        assert_eq!(
            (report.outer_loops, report.hole_loops),
            (1, 0),
            "{report:?}"
        );
        let wire = ed.exact_wire_segments().unwrap();
        assert_eq!(wire.len(), 1);
        assert!(matches!(wire[0], WireSegment::Circle { .. }));
        // Add a rectangle as a second outer contour: multi-loop is refused by
        // the exact-wire bridge by name, not silently subset.
        ed.add_rectangle([0.2, 0.2], [0.25, 0.24]).unwrap();
        let report = ed.validate_profile().unwrap();
        assert_eq!(report.outer_loops, 2, "{report:?}");
        let err = ed.exact_wire_segments().unwrap_err();
        assert_eq!(error_code(&err), "exact_wire_refused");
        assert!(err.to_string().contains("2 loop"), "{err}");
        // Deleting the circle while its Diameter constraint exists is refused.
        assert!(matches!(
            ed.delete_entity(EntityRef::Circle { index: 0 }),
            Err(AdvSketchError::GeometryInUse(_, _))
        ));
    }

    #[test]
    fn invalid_open_profile_is_detected_and_fixed_by_closing_segment() {
        let mut ed = editor_with_zoom();
        ed.set_construction(false);
        let out = ed
            .add_polyline(&[[0.0, 0.0], [0.02, 0.0], [0.02, 0.01], [0.0, 0.01]], false)
            .unwrap();
        assert_eq!(out.lines_created.len(), 3);
        let err = ed.validate_profile().unwrap_err();
        assert_eq!(error_code(&err), "open_profile");
        assert!(err.to_string().contains("incident"), "{err}");
        let diag = ed.diagnose().unwrap();
        assert!(diag.profile.is_err());
        // Close the chain using the shared endpoint ids (auto-coincidence).
        ed.add_line_with_points([0.0, 0.01], [0.0, 0.0], Some(3), Some(0))
            .unwrap();
        let report = ed.validate_profile().unwrap();
        assert_eq!(
            (report.outer_loops, report.hole_loops, report.segments),
            (1, 0, 4),
            "{report:?}"
        );
        let wire = ed.exact_wire_segments().unwrap();
        assert_eq!(wire.len(), 4);
        assert!(wire.iter().all(|s| matches!(s, WireSegment::Line { .. })));
    }

    #[test]
    fn duplicate_zero_length_and_self_intersecting_profiles_use_stable_codes() {
        // Duplicate line refuses.
        let mut dup = editor_with_zoom();
        dup.h_v_inference = false;
        dup.add_line([0.0, 0.0], [0.01, 0.0]).unwrap();
        dup.add_line([0.0, 0.0], [0.01, 0.0]).unwrap();
        let e = dup.validate_profile().unwrap_err();
        assert_eq!(error_code(&e), "duplicate_entity");
        // Zero-length line refuses at creation.
        let mut zero = editor_with_zoom();
        zero.h_v_inference = false;
        let e = zero.add_line([0.0, 0.0], [0.0, 0.0]).unwrap_err();
        assert_eq!(error_code(&e), "bad_value");
        // Crossing lines are refused as self-intersection.
        let mut cross = editor_with_zoom();
        cross.h_v_inference = false;
        cross.add_line([0.0, 0.0], [1.0, 1.0]).unwrap();
        cross.add_line([0.0, 1.0], [1.0, 0.0]).unwrap();
        let e = cross.validate_profile().unwrap_err();
        assert_eq!(error_code(&e), "self_intersection");
        // Unsupported non-construction spline is refused by name.
        let mut ed = editor_with_zoom();
        let a = ed.add_point(0.0, 0.0, false).unwrap();
        let b = ed.add_point(0.01, 0.0, false).unwrap();
        let c = ed.add_point(0.01, 0.01, false).unwrap();
        ed.profile
            .splines
            .push(crate::sketch_advanced::SketchSpline {
                control_points: vec![a, b, c],
                closed: false,
                construction: false,
            });
        let e = ed.validate_profile().unwrap_err();
        assert_eq!(error_code(&e), "unsupported_profile_entity");
        // Construction geometry is excluded from the closed profile.
        let mut cons = editor_with_zoom();
        cons.set_construction(true);
        cons.add_line([0.0, 0.0], [0.1, 0.0]).unwrap();
        cons.set_construction(false);
        cons.add_rectangle([0.2, 0.2], [0.3, 0.3]).unwrap();
        let report = cons.validate_profile().unwrap();
        assert_eq!(report.outer_loops, 1, "{report:?}");
        assert_eq!(report.segments, 4, "{report:?}");
    }

    #[test]
    fn undo_redo_is_bounded_and_round_trips_the_profile() {
        let mut ed = editor_with_zoom();
        assert!(!ed.can_undo() && !ed.can_redo());
        ed.add_rectangle([0.0, 0.0], [0.02, 0.01]).unwrap();
        assert_eq!(ed.profile.lines.len(), 4);
        let after_rect = ed.profile.clone();
        ed.add_circle([0.05, 0.05], 0.01).unwrap();
        assert_eq!(ed.profile.circles.len(), 1);
        assert!(ed.undo());
        assert!(ed.profile.circles.is_empty());
        assert_eq!(ed.profile, after_rect);
        assert!(ed.can_redo());
        assert!(ed.redo());
        assert_eq!(ed.profile.circles.len(), 1);
        assert!(!ed.redo());
        // A new edit clears the redo stack.
        assert!(ed.undo());
        ed.add_point(0.1, 0.1, false).unwrap();
        assert!(!ed.can_redo());
        // Bounded stack: capacity never exceeded.
        let mut bounded = editor_with_zoom();
        for i in 0..(UNDO_CAPACITY + 7) {
            bounded.add_point(i as f64 * 0.001, 0.0, false).unwrap();
        }
        assert_eq!(bounded.undo_depth(), UNDO_CAPACITY);
        // Undo to the start leaves the most recent capacity edits only.
        for _ in 0..UNDO_CAPACITY {
            assert!(bounded.undo());
        }
        assert!(!bounded.undo());
        assert_eq!(bounded.profile.points.len(), 7);
    }

    #[test]
    fn snapping_finds_endpoint_midpoint_centre_and_intersection_deterministically() {
        let mut ed = editor_with_zoom();
        ed.h_v_inference = false;
        ed.add_line([0.0, 0.0], [1.0, 0.0]).unwrap();
        // Endpoint snap.
        let s = ed.snap_at([0.0005, 0.0004], 10.0).unwrap().unwrap();
        assert_eq!(s.kind, SnapKind::Endpoint, "{s:?}");
        assert_eq!(s.existing_point, Some(0));
        assert!(s.auto_coincident);
        assert_eq!(s.position_m, [0.0, 0.0]);
        // Midpoint snap.
        let s = ed.snap_at([0.5004, 0.0], 10.0).unwrap().unwrap();
        assert_eq!(s.kind, SnapKind::Midpoint, "{s:?}");
        assert_eq!(s.existing_point, None);
        assert!((s.position_m[0] - 0.5).abs() < 1e-12);
        // Circle centre snap reports the centre point.
        let (_, _) = ed.add_circle([0.3, 0.4], 0.1).unwrap();
        let s = ed.snap_at([0.3004, 0.4003], 10.0).unwrap().unwrap();
        assert!(
            (s.position_m[0] - 0.3).abs() < 1e-12 && (s.position_m[1] - 0.4).abs() < 1e-12,
            "{s:?}"
        );
        assert!(s.existing_point.is_some());
        // Line-line intersection snap (two crossing lines with no shared point).
        let mut inter = editor_with_zoom();
        inter.h_v_inference = false;
        inter.add_line([-1.0, -1.0], [1.0, 1.0]).unwrap();
        inter.add_line([-1.0, 0.6], [1.0, 0.6]).unwrap();
        let s = inter.snap_at([0.6002, 0.6003], 10.0).unwrap().unwrap();
        assert_eq!(s.kind, SnapKind::Intersection, "{s:?}");
        assert!((s.position_m[0] - 0.6).abs() < 1e-12 && (s.position_m[1] - 0.6).abs() < 1e-12);
        // Outside tolerance snaps to nothing; indicator is updated by hover.
        assert!(ed.snap_at([0.75, 0.25], 10.0).unwrap().is_none());
        assert!(ed.hover_snap([0.0005, 0.0004], 10.0).unwrap().is_some());
        assert!(ed.snap_indicator.is_some());
        ed.clear_snap_indicator();
        assert!(ed.snap_indicator.is_none());
        // Invalid tolerance / view refused by name.
        assert!(ed.snap_at([0.0, 0.0], 0.0).is_err());
        assert!(ViewTransform::new(0.0, [0.0, 0.0]).is_err());
    }

    #[test]
    fn h_v_inference_adds_visible_removable_constraints_and_levels_the_line() {
        let mut ed = editor_with_zoom();
        let (out, _) = ed.add_line([0.0, 0.0], [1.0, 0.02]).unwrap();
        assert_eq!(out.inferred, vec!["horizontal".to_string()]);
        assert_eq!(out.constraint_ids.len(), 1);
        let end = ed.profile.points.iter().find(|p| p.id == 1).unwrap();
        assert!(end.y.abs() < 1e-12, "end y = {}", end.y);
        let cid = out.constraint_ids[0];
        assert!(ed.profile.constraint_ids().contains(&cid));
        ed.delete_constraint(cid).unwrap();
        assert!(!ed.profile.constraint_ids().contains(&cid));
        // Inference can be turned off.
        ed.h_v_inference = false;
        let (out, _) = ed.add_line([2.0, 2.0], [3.0, 2.01]).unwrap();
        assert!(out.inferred.is_empty());
        // A diagonal line gets no H/V constraint.
        ed.h_v_inference = true;
        let (out, _) = ed.add_line([0.0, 0.0], [1.0, 1.0]).unwrap();
        assert!(out.inferred.is_empty());
    }

    #[test]
    fn canvas_clicks_draw_rectangle_circle_and_arc_with_snap_indicator() {
        let mut ed = editor_with_zoom();
        ed.set_tool(SketchTool::Rectangle);
        assert!(ed.canvas_click([0.0, 0.0], 10.0).unwrap().is_none());
        assert!(ed.has_pending());
        let out = ed.canvas_click([0.02, 0.01], 10.0).unwrap().unwrap();
        assert_eq!(out.lines_created.len(), 4);
        assert!(!ed.has_pending());
        // Circle: centre click then radius click on a snapped endpoint reuses it.
        ed.set_tool(SketchTool::Circle);
        assert!(ed.canvas_click([0.05, 0.05], 10.0).unwrap().is_none());
        let out = ed.canvas_click([0.06, 0.05], 10.0).unwrap().unwrap();
        assert_eq!(out.circles_created.len(), 1);
        assert!((ed.profile.circles[0].radius_m - 0.01).abs() < 1e-9);
        // Arc: centre, start, end.
        ed.set_tool(SketchTool::Arc);
        assert!(ed.canvas_click([0.2, 0.2], 10.0).unwrap().is_none());
        assert!(ed.canvas_click([0.21, 0.2], 10.0).unwrap().is_none());
        let out = ed.canvas_click([0.2, 0.21], 10.0).unwrap().unwrap();
        assert_eq!(out.arcs_created.len(), 1);
        assert_eq!(ed.profile.arcs.len(), 1);
        // Select tool click selects, click on empty clears.
        ed.set_tool(SketchTool::Select);
        ed.canvas_click([0.0, 0.0], 10.0).unwrap();
        assert!(!ed.selection.is_empty());
        ed.canvas_click([0.5, 0.5], 10.0).unwrap();
        assert!(ed.selection.is_empty());
        // Pending is cancelled when the tool changes.
        ed.set_tool(SketchTool::Line);
        ed.canvas_click([0.3, 0.3], 10.0).unwrap();
        assert!(ed.has_pending());
        ed.set_tool(SketchTool::Select);
        assert!(!ed.has_pending());
    }

    #[test]
    fn selection_delete_constraints_and_dangling_refs_refuse_by_name() {
        let mut ed = editor_with_zoom();
        let out = ed.add_rectangle([0.0, 0.0], [0.02, 0.01]).unwrap();
        let hid = out.constraint_ids[0];
        // Selecting is deterministic and multi-select appends.
        ed.select(EntityRef::Line { index: 0 }, false);
        ed.select(EntityRef::Point { id: 2 }, true);
        assert_eq!(ed.selection.len(), 2);
        ed.deselect(EntityRef::Point { id: 2 });
        assert_eq!(ed.selection.len(), 1);
        // Line 0 is referenced by an inferred constraint: delete refuses.
        let err = ed.delete_entity(EntityRef::Line { index: 0 }).unwrap_err();
        assert_eq!(error_code(&err), "geometry_in_use", "{err}");
        assert!(err.to_string().contains(&hid.to_string()), "{err}");
        // A constraint naming an unknown point is refused without mutation.
        let before = ed.profile.clone();
        let err = ed
            .add_constraint(AdvancedConstraint::Coincident { a: 0, b: 999 })
            .unwrap_err();
        assert_eq!(error_code(&err), "unknown_point");
        assert_eq!(ed.profile, before);
        // A point used by geometry but not a constraint refuses as referenced.
        let p = ed.add_point(0.5, 0.5, false).unwrap();
        ed.add_line_with_points([0.5, 0.5], [0.6, 0.5], Some(p), None)
            .unwrap();
        let err = ed.delete_entity(EntityRef::Point { id: p }).unwrap_err();
        assert_eq!(error_code(&err), "geometry_in_use", "{err}");
        // Remove the inferred constraints, then delete the line and its points.
        for id in out.constraint_ids {
            ed.delete_constraint(id).unwrap();
        }
        ed.delete_entity(EntityRef::Line { index: 3 }).unwrap(); // closing edge
                                                                 // Four rectangle edges plus the extra line added above remain.
        assert_eq!(ed.profile.lines.len(), 4);
    }

    #[test]
    fn json_save_reopen_preserves_geometry_constraints_and_plane() {
        let (mut ed, _) = constrained_rectangle();
        ed.set_plane(SketchPlane::xz()).unwrap();
        ed.profile.constraint_meta.clear(); // legacy JSON without metadata
        let dir = std::env::temp_dir().join(format!("bb_sketch_editor_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("sketch.json");
        ed.save_json(&path).unwrap();
        let reopened = SketchEditor::load_json(&path).unwrap();
        assert_eq!(reopened.profile.points, ed.profile.points);
        assert_eq!(reopened.profile.lines, ed.profile.lines);
        assert_eq!(reopened.profile.constraints, ed.profile.constraints);
        assert_eq!(reopened.profile.plane, ed.profile.plane);
        // Legacy metadata gets deterministic ids.
        assert_eq!(
            reopened.profile.constraint_ids(),
            ed.profile.constraint_ids()
        );
        // In-memory JSON round-trip too.
        let text = ed.to_json().unwrap();
        let again = SketchEditor::from_json(&text).unwrap();
        assert_eq!(again.profile, ed.profile);
        // A non-XY plane extracts the same local wire; the plane travels
        // as the extrude operation's frame.
        assert_eq!(ed.exact_wire_segments().unwrap().len(), 4);
        match ed.extrude_operation(0.01, false).unwrap() {
            CadOperation::ExtrudeWire { frame, .. } => {
                assert_eq!(frame, crate::plane_frame::PlaneFrame::xz());
            }
            other => panic!("unexpected operation {other:?}"),
        }
        // Unknown JSON field refused by serde deny_unknown_fields.
        assert!(SketchEditor::from_json(r#"{"points":[],"bogus":1}"#).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn plane_transforms_round_trip_and_face_plane_requires_reference() {
        let p = SketchPlane::xz();
        let w = p.local_to_world([0.5, -0.25]).unwrap();
        assert!((w[0] - 0.5).abs() < 1e-12 && w[1].abs() < 1e-12 && (w[2] + 0.25).abs() < 1e-12);
        assert_eq!(p.world_to_local(w).unwrap(), [0.5, -0.25]);
        assert!(p.world_to_local([0.0, 0.01, 0.0]).is_err());
        assert!(SketchPlane::face("", [0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]).is_err());
        let f = SketchPlane::face("face:top", [0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        assert_eq!(f.normal_m().unwrap(), [0.0, 0.0, 1.0]);
        assert!(SketchPlane::custom([0.0; 3], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0]).is_err());
        let mut ed = editor_with_zoom();
        assert!(ed.set_plane(SketchPlane::xy()).is_ok());
        let mut bad = SketchPlane::xy();
        bad.kind = "nope".to_string();
        assert_eq!(
            error_code(&ed.set_plane(bad).unwrap_err()),
            "unknown_plane_kind"
        );
    }

    #[test]
    fn extruding_requires_single_contour_and_positive_finite_depth() {
        let (ed, _) = constrained_rectangle();
        let op = ed.extrude_operation(0.01, false).unwrap();
        match op {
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
            other => panic!("unexpected operation {other:?}"),
        }
        assert_eq!(
            error_code(&ed.extrude_operation(0.0, false).unwrap_err()),
            "bad_value"
        );
        assert_eq!(
            error_code(&ed.extrude_operation(f64::NAN, false).unwrap_err()),
            "bad_value"
        );
        // Non-construction ellipse is refused.
        let mut ell = editor_with_zoom();
        let c = ell.add_point(0.5, 0.5, false).unwrap();
        ell.profile
            .ellipses
            .push(crate::sketch_advanced::SketchEllipse {
                center: c,
                rx_m: 0.1,
                ry_m: 0.05,
                construction: false,
            });
        assert_eq!(
            error_code(&ell.validate_profile().unwrap_err()),
            "unsupported_profile_entity"
        );
        // Solver-failure mapping is deterministic.
        assert_eq!(
            SketchStatus::from_report_status("solver-failure"),
            SketchStatus::SolverFailure
        );
        assert_eq!(
            SketchStatus::from_report_status("inconsistent"),
            SketchStatus::Inconsistent
        );
        assert_eq!(
            SketchStatus::from_report_status("over-constrained"),
            SketchStatus::OverConstrained
        );
    }

    #[test]
    fn polyline_clicks_commit_segments_from_free_space_and_close_on_first_point() {
        let mut ed = editor_with_zoom();
        ed.h_v_inference = false;
        ed.set_tool(SketchTool::Polyline);
        // Free-space start: the start point is created lazily on the first
        // segment click; a single click leaves no orphan point.
        assert!(ed.canvas_click([0.0, 0.0], 10.0).unwrap().is_none());
        assert_eq!(ed.profile.points.len(), 0, "no point before a segment");
        assert!(ed.canvas_click([0.05, 0.0], 10.0).unwrap().is_none());
        assert_eq!(ed.profile.lines.len(), 1);
        assert_eq!(ed.profile.points.len(), 2);
        assert!(ed.canvas_click([0.05, 0.05], 10.0).unwrap().is_none());
        assert_eq!(ed.profile.lines.len(), 2);
        assert!(ed.canvas_click([0.0, 0.05], 10.0).unwrap().is_none());
        assert_eq!(ed.profile.lines.len(), 3);
        // Clicking the first point closes the chain and returns the closing
        // segment's outcome.
        let out = ed.canvas_click([0.0001, 0.0001], 10.0).unwrap().unwrap();
        assert_eq!(out.lines_created.len(), 1);
        assert_eq!(ed.profile.lines.len(), 4);
        assert!(!ed.has_pending());
        let report = ed.validate_profile().unwrap();
        assert_eq!(
            (report.outer_loops, report.hole_loops, report.segments),
            (1, 0, 4),
            "{report:?}"
        );
        // Cancelled single click leaves nothing behind.
        ed.set_tool(SketchTool::Polyline);
        assert!(ed.canvas_click([0.5, 0.5], 10.0).unwrap().is_none());
        ed.cancel_pending();
        assert_eq!(ed.profile.points.len(), 4);
    }
}
