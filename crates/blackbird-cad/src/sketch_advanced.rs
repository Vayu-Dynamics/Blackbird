//! Expanded 2D parametric sketcher (Milestone 2), additive to [`crate::sketch`].
//!
//! Entities: points, line segments, circles, arcs (centre/start/end points),
//! ellipses and spline control polylines. Constraints (20 kinds): coincident,
//! horizontal, vertical, parallel, perpendicular, collinear, tangent
//! (line–circle), concentric, equal radius, equal length, symmetric,
//! midpoint, point-on-line, distance X / Y / aligned, radius, diameter, angle
//! and fixed.
//!
//! The solver is Levenberg–Marquardt over the free point coordinates and
//! circle radii, with a finite-difference Jacobian and a rank-based mobility
//! count. The report separates under-constrained (free DOF), fully
//! constrained, redundant/over-constrained (more equations than independent
//! rows) and inconsistent (did not converge) states. Profile validation
//! traces closed loops from the line segments and classifies nesting depth
//! into outer boundary / hole loops.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};
use thiserror::Error;

const LM_LAMBDA_MIN: f64 = 1e-12;
const LM_LAMBDA_MAX: f64 = 1e12;
const LM_MAX_DAMPING_TRIES: usize = 40;
const MIN_RELATIVE_PIVOT_TOL: f64 = 1e-12;
const LOOP_AREA_MIN_M2: f64 = 1e-12;

#[derive(Debug, Error)]
pub enum AdvSketchError {
    #[error("sketch: point id {0} not found")]
    UnknownPoint(usize),
    #[error("sketch: duplicate point id {0}")]
    DuplicatePoint(usize),
    #[error("sketch: circle index {index} out of range ({count} circle(s))")]
    UnknownCircle { index: usize, count: usize },
    #[error("sketch: constraint value '{field}' is invalid ({value})")]
    BadValue { field: String, value: f64 },
    #[error("sketch: constraint value '{field}' is not finite")]
    NonFinite { field: String },
    #[error("sketch: tolerance must be finite and positive (got {0})")]
    BadTolerance(f64),
    #[error("sketch: solver did not converge (residual {0:.3e})")]
    DidNotConverge(f64),
    #[error("sketch: solver stalled (residual {residual:.3e}, damping {damping:.3e})")]
    Stalled { residual: f64, damping: f64 },
    #[error("sketch profile is not closed: point {0} has {1} incident line segment(s)")]
    OpenProfile(usize, usize),
    #[error("sketch profile has a degenerate loop (|area| {0:.3e} m^2)")]
    DegenerateLoop(f64),
    #[error("sketch: spline needs at least 3 control points (got {0})")]
    BadSpline(usize),
    #[error("sketch: negative radius result on circle {0} ({1})")]
    NegativeRadius(usize, f64),
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AdvPoint {
    pub id: usize,
    pub x: f64,
    pub y: f64,
    pub fixed: bool,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct SketchCircle {
    pub center: usize,
    pub radius_m: f64,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SketchArc {
    pub center: usize,
    pub start: usize,
    pub end: usize,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct SketchEllipse {
    pub center: usize,
    pub rx_m: f64,
    pub ry_m: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct SketchSpline {
    pub control_points: Vec<usize>,
    pub closed: bool,
}

/// Line segments reference point ids. Segments are used by profile validation
/// and by the parallel/perpendicular/collinear/angle constraints.
pub type LineRef = [usize; 2];

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum AdvancedConstraint {
    Coincident { a: usize, b: usize },
    Horizontal { a: usize, b: usize },
    Vertical { a: usize, b: usize },
    Parallel { line_a: LineRef, line_b: LineRef },
    Perpendicular { line_a: LineRef, line_b: LineRef },
    Collinear { a: usize, b: usize, c: usize },
    TangentLineCircle { line: LineRef, circle: usize },
    Concentric { circle_a: usize, circle_b: usize },
    EqualRadius { circle_a: usize, circle_b: usize },
    EqualLength { line_a: LineRef, line_b: LineRef },
    Symmetric { a: usize, b: usize, axis: LineRef },
    Midpoint { point: usize, a: usize, b: usize },
    PointOnLine { point: usize, line: LineRef },
    DistanceX { a: usize, b: usize, value_m: f64 },
    DistanceY { a: usize, b: usize, value_m: f64 },
    Distance { a: usize, b: usize, value_m: f64 },
    Radius { circle: usize, value_m: f64 },
    Diameter { circle: usize, value_m: f64 },
    Angle { line_a: LineRef, line_b: LineRef, value_deg: f64 },
    Fixed { point: usize, x_m: f64, y_m: f64 },
}

impl AdvancedConstraint {
    pub fn kind_name(&self) -> &'static str {
        match self {
            Self::Coincident { .. } => "coincident",
            Self::Horizontal { .. } => "horizontal",
            Self::Vertical { .. } => "vertical",
            Self::Parallel { .. } => "parallel",
            Self::Perpendicular { .. } => "perpendicular",
            Self::Collinear { .. } => "collinear",
            Self::TangentLineCircle { .. } => "tangent_line_circle",
            Self::Concentric { .. } => "concentric",
            Self::EqualRadius { .. } => "equal_radius",
            Self::EqualLength { .. } => "equal_length",
            Self::Symmetric { .. } => "symmetric",
            Self::Midpoint { .. } => "midpoint",
            Self::PointOnLine { .. } => "point_on_line",
            Self::DistanceX { .. } => "distance_x",
            Self::DistanceY { .. } => "distance_y",
            Self::Distance { .. } => "distance",
            Self::Radius { .. } => "radius",
            Self::Diameter { .. } => "diameter",
            Self::Angle { .. } => "angle",
            Self::Fixed { .. } => "fixed",
        }
    }

    /// Number of residual rows this constraint contributes.
    pub fn row_count(&self) -> usize {
        match self {
            Self::Coincident { .. }
            | Self::Concentric { .. }
            | Self::Symmetric { .. }
            | Self::Midpoint { .. }
            | Self::Fixed { .. } => 2,
            _ => 1,
        }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct SketchProfile {
    pub points: Vec<AdvPoint>,
    pub lines: Vec<LineRef>,
    pub circles: Vec<SketchCircle>,
    pub arcs: Vec<SketchArc>,
    pub ellipses: Vec<SketchEllipse>,
    pub splines: Vec<SketchSpline>,
    pub constraints: Vec<AdvancedConstraint>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct AdvSolveReport {
    pub converged: bool,
    pub iterations: usize,
    pub variables: usize,
    pub equations: usize,
    pub rank: usize,
    pub free_dofs: usize,
    pub redundant_equations: usize,
    pub fully_constrained: bool,
    pub over_constrained: bool,
    /// `"fully-constrained"`, `"under-constrained"`,
    /// `"over-constrained"` or `"inconsistent"`.
    pub status: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ProfileLoop {
    pub points: Vec<usize>,
    pub signed_area_m2: f64,
    /// Number of other loops that enclose this loop.
    pub nesting_depth: usize,
    /// `"outer"` (even depth) or `"hole"` (odd depth).
    pub kind: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ProfileReport {
    pub closed: bool,
    pub loops: Vec<ProfileLoop>,
    pub outer_loops: usize,
    pub hole_loops: usize,
    pub segments: usize,
}

#[derive(Clone, Copy)]
enum Var {
    Px(usize),
    Py(usize),
    Rad(usize),
}

/// Tolerance for the fixed real-valued comparisons in the sketch — convergence
/// tolerance is a caller parameter (never guessed); this is only the relative
/// pivot floor documented in the module.
fn finite_field(name: &str, v: f64) -> Result<(), AdvSketchError> {
    if v.is_finite() {
        Ok(())
    } else {
        Err(AdvSketchError::NonFinite { field: name.to_string() })
    }
}

impl SketchProfile {
    fn point_index(&self, id: usize) -> Result<usize, AdvSketchError> {
        self.points
            .iter()
            .position(|p| p.id == id)
            .ok_or(AdvSketchError::UnknownPoint(id))
    }

    fn xy(&self, id: usize) -> Result<(f64, f64), AdvSketchError> {
        let p = self
            .points
            .iter()
            .find(|p| p.id == id)
            .ok_or(AdvSketchError::UnknownPoint(id))?;
        Ok((p.x, p.y))
    }

    fn circle(&self, idx: usize) -> Result<&SketchCircle, AdvSketchError> {
        self.circles.get(idx).ok_or(AdvSketchError::UnknownCircle {
            index: idx,
            count: self.circles.len(),
        })
    }

    /// Validates ids, finite coordinates and positive radii/shape dimensions,
    /// without solving.
    pub fn validate(&self) -> Result<(), AdvSketchError> {
        let mut seen = std::collections::BTreeSet::new();
        for p in &self.points {
            if !seen.insert(p.id) {
                return Err(AdvSketchError::DuplicatePoint(p.id));
            }
            finite_field("point.x", p.x)?;
            finite_field("point.y", p.y)?;
        }
        for line in &self.lines {
            self.point_index(line[0])?;
            self.point_index(line[1])?;
        }
        for c in &self.circles {
            self.point_index(c.center)?;
            if !c.radius_m.is_finite() || c.radius_m <= 0.0 {
                return Err(AdvSketchError::BadValue {
                    field: "circle.radius_m".to_string(),
                    value: c.radius_m,
                });
            }
        }
        for a in &self.arcs {
            self.point_index(a.center)?;
            self.point_index(a.start)?;
            self.point_index(a.end)?;
        }
        for e in &self.ellipses {
            self.point_index(e.center)?;
            for (field, v) in [("ellipse.rx_m", e.rx_m), ("ellipse.ry_m", e.ry_m)] {
                if !v.is_finite() || v <= 0.0 {
                    return Err(AdvSketchError::BadValue { field: field.to_string(), value: v });
                }
            }
        }
        for s in &self.splines {
            if s.control_points.len() < 3 {
                return Err(AdvSketchError::BadSpline(s.control_points.len()));
            }
            for id in &s.control_points {
                self.point_index(*id)?;
            }
        }
        Ok(())
    }

    fn variables(&self) -> Vec<Var> {
        let mut vars = Vec::new();
        for (i, p) in self.points.iter().enumerate() {
            if !p.fixed {
                vars.push(Var::Px(i));
                vars.push(Var::Py(i));
            }
        }
        for i in 0..self.circles.len() {
            vars.push(Var::Rad(i));
        }
        vars
    }

    fn get_var(&self, v: Var) -> f64 {
        match v {
            Var::Px(i) => self.points[i].x,
            Var::Py(i) => self.points[i].y,
            Var::Rad(i) => self.circles[i].radius_m,
        }
    }

    fn set_var(&mut self, v: Var, value: f64) {
        match v {
            Var::Px(i) => self.points[i].x = value,
            Var::Py(i) => self.points[i].y = value,
            Var::Rad(i) => self.circles[i].radius_m = value,
        }
    }

    fn check_constraint_refs(&self, c: &AdvancedConstraint) -> Result<(), AdvSketchError> {
        let check_pt = |id: usize| -> Result<(), AdvSketchError> {
            self.point_index(id).map(|_| ())
        };
        let check_line = |l: &LineRef| -> Result<(), AdvSketchError> {
            check_pt(l[0])?;
            check_pt(l[1])
        };
        match c {
            AdvancedConstraint::Coincident { a, b } => {
                check_pt(*a)?;
                check_pt(*b)
            }
            AdvancedConstraint::Horizontal { a, b }
            | AdvancedConstraint::Vertical { a, b } => {
                check_pt(*a)?;
                check_pt(*b)
            }
            AdvancedConstraint::Parallel { line_a, line_b }
            | AdvancedConstraint::Perpendicular { line_a, line_b }
            | AdvancedConstraint::EqualLength { line_a, line_b } => {
                check_line(line_a)?;
                check_line(line_b)
            }
            AdvancedConstraint::Angle { line_a, line_b, value_deg } => {
                check_line(line_a)?;
                check_line(line_b)?;
                finite_field("value_deg", *value_deg)
            }
            AdvancedConstraint::Collinear { a, b, c } => {
                check_pt(*a)?;
                check_pt(*b)?;
                check_pt(*c)
            }
            AdvancedConstraint::TangentLineCircle { line, circle } => {
                check_line(line)?;
                self.circle(*circle).map(|_| ())
            }
            AdvancedConstraint::Concentric { circle_a, circle_b }
            | AdvancedConstraint::EqualRadius { circle_a, circle_b } => {
                self.circle(*circle_a)?;
                self.circle(*circle_b).map(|_| ())
            }
            AdvancedConstraint::Symmetric { a, b, axis } => {
                check_pt(*a)?;
                check_pt(*b)?;
                check_line(axis)
            }
            AdvancedConstraint::Midpoint { point, a, b } => {
                check_pt(*point)?;
                check_pt(*a)?;
                check_pt(*b)
            }
            AdvancedConstraint::PointOnLine { point, line } => {
                check_pt(*point)?;
                check_line(line)
            }
            AdvancedConstraint::DistanceX { a, b, value_m }
            | AdvancedConstraint::DistanceY { a, b, value_m }
            | AdvancedConstraint::Distance { a, b, value_m } => {
                check_pt(*a)?;
                check_pt(*b)?;
                finite_field("value_m", *value_m)?;
                if matches!(c, AdvancedConstraint::Distance { .. }) && *value_m <= 0.0 {
                    return Err(AdvSketchError::BadValue {
                        field: "value_m".to_string(),
                        value: *value_m,
                    });
                }
                Ok(())
            }
            AdvancedConstraint::Radius { circle, value_m }
            | AdvancedConstraint::Diameter { circle, value_m } => {
                self.circle(*circle)?;
                if !value_m.is_finite() || *value_m <= 0.0 {
                    return Err(AdvSketchError::BadValue {
                        field: "value_m".to_string(),
                        value: *value_m,
                    });
                }
                Ok(())
            }
            AdvancedConstraint::Fixed { point, x_m, y_m } => {
                check_pt(*point)?;
                finite_field("x_m", *x_m)?;
                finite_field("y_m", *y_m)
            }
        }
    }

    fn residuals(&self) -> Result<Vec<f64>, AdvSketchError> {
        let mut res = Vec::new();
        let pt = |id: usize| -> Result<(f64, f64), AdvSketchError> { self.xy(id) };
        let cross = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| -> f64 {
            (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
        };
        let len = |a: (f64, f64), b: (f64, f64)| -> f64 { (b.0 - a.0).hypot(b.1 - a.1) };
        for c in &self.constraints {
            match c {
                AdvancedConstraint::Coincident { a, b } => {
                    let (pa, pb) = (pt(*a)?, pt(*b)?);
                    res.push(pa.0 - pb.0);
                    res.push(pa.1 - pb.1);
                }
                AdvancedConstraint::Horizontal { a, b } => {
                    let (pa, pb) = (pt(*a)?, pt(*b)?);
                    res.push(pb.1 - pa.1);
                }
                AdvancedConstraint::Vertical { a, b } => {
                    let (pa, pb) = (pt(*a)?, pt(*b)?);
                    res.push(pb.0 - pa.0);
                }
                AdvancedConstraint::Parallel { line_a, line_b } => {
                    let (a1, a2, b1, b2) =
                        (pt(line_a[0])?, pt(line_a[1])?, pt(line_b[0])?, pt(line_b[1])?);
                    res.push((a2.0 - a1.0) * (b2.1 - b1.1) - (a2.1 - a1.1) * (b2.0 - b1.0));
                }
                AdvancedConstraint::Perpendicular { line_a, line_b } => {
                    let (a1, a2, b1, b2) =
                        (pt(line_a[0])?, pt(line_a[1])?, pt(line_b[0])?, pt(line_b[1])?);
                    res.push((a2.0 - a1.0) * (b2.0 - b1.0) + (a2.1 - a1.1) * (b2.1 - b1.1));
                }
                AdvancedConstraint::Collinear { a, b, c: cid } => {
                    res.push(cross(pt(*a)?, pt(*b)?, pt(*cid)?));
                }
                AdvancedConstraint::TangentLineCircle { line, circle } => {
                    let (a, b) = (pt(line[0])?, pt(line[1])?);
                    let circ = self.circle(*circle)?;
                    let center = pt(circ.center)?;
                    let l = len(a, b);
                    if l <= 0.0 || !l.is_finite() {
                        return Err(AdvSketchError::BadValue {
                            field: "line_length".to_string(),
                            value: l,
                        });
                    }
                    let dist = cross(a, b, center).abs() / l;
                    res.push(dist - circ.radius_m);
                }
                AdvancedConstraint::Concentric { circle_a, circle_b } => {
                    let ca = pt(self.circle(*circle_a)?.center)?;
                    let cb = pt(self.circle(*circle_b)?.center)?;
                    res.push(ca.0 - cb.0);
                    res.push(ca.1 - cb.1);
                }
                AdvancedConstraint::EqualRadius { circle_a, circle_b } => {
                    res.push(self.circle(*circle_a)?.radius_m - self.circle(*circle_b)?.radius_m);
                }
                AdvancedConstraint::EqualLength { line_a, line_b } => {
                    let (a1, a2, b1, b2) =
                        (pt(line_a[0])?, pt(line_a[1])?, pt(line_b[0])?, pt(line_b[1])?);
                    res.push(len(a1, a2) - len(b1, b2));
                }
                AdvancedConstraint::Symmetric { a, b, axis } => {
                    let (pa, pb) = (pt(*a)?, pt(*b)?);
                    let (c1, c2) = (pt(axis[0])?, pt(axis[1])?);
                    // Midpoint lies on the axis.
                    res.push(cross(c1, c2, ((pa.0 + pb.0) * 0.5, (pa.1 + pb.1) * 0.5)));
                    // Segment a-b is perpendicular to the axis.
                    res.push((c2.0 - c1.0) * (pb.0 - pa.0) + (c2.1 - c1.1) * (pb.1 - pa.1));
                }
                AdvancedConstraint::Midpoint { point, a, b } => {
                    let (pm, pa, pb) = (pt(*point)?, pt(*a)?, pt(*b)?);
                    res.push(pm.0 - (pa.0 + pb.0) * 0.5);
                    res.push(pm.1 - (pa.1 + pb.1) * 0.5);
                }
                AdvancedConstraint::PointOnLine { point, line } => {
                    let (p, a, b) = (pt(*point)?, pt(line[0])?, pt(line[1])?);
                    res.push(cross(a, b, p));
                }
                AdvancedConstraint::DistanceX { a, b, value_m } => {
                    let (pa, pb) = (pt(*a)?, pt(*b)?);
                    res.push((pb.0 - pa.0) - value_m);
                }
                AdvancedConstraint::DistanceY { a, b, value_m } => {
                    let (pa, pb) = (pt(*a)?, pt(*b)?);
                    res.push((pb.1 - pa.1) - value_m);
                }
                AdvancedConstraint::Distance { a, b, value_m } => {
                    res.push(len(pt(*a)?, pt(*b)?) - value_m);
                }
                AdvancedConstraint::Radius { circle, value_m } => {
                    res.push(self.circle(*circle)?.radius_m - value_m);
                }
                AdvancedConstraint::Diameter { circle, value_m } => {
                    res.push(2.0 * self.circle(*circle)?.radius_m - value_m);
                }
                AdvancedConstraint::Angle { line_a, line_b, value_deg } => {
                    let (a1, a2, b1, b2) =
                        (pt(line_a[0])?, pt(line_a[1])?, pt(line_b[0])?, pt(line_b[1])?);
                    let va = (a2.0 - a1.0, a2.1 - a1.1);
                    let vb = (b2.0 - b1.0, b2.1 - b1.1);
                    let current = (va.0 * vb.1 - va.1 * vb.0).atan2(va.0 * vb.0 + va.1 * vb.1);
                    let target = value_deg.to_radians();
                    let mut diff = current - target;
                    while diff > std::f64::consts::PI {
                        diff -= std::f64::consts::TAU;
                    }
                    while diff <= -std::f64::consts::PI {
                        diff += std::f64::consts::TAU;
                    }
                    res.push(diff);
                }
                AdvancedConstraint::Fixed { point, x_m, y_m } => {
                    let p = pt(*point)?;
                    res.push(p.0 - x_m);
                    res.push(p.1 - y_m);
                }
            }
        }
        Ok(res)
    }

    fn max_residual(&self) -> Result<f64, AdvSketchError> {
        Ok(self
            .residuals()?
            .into_iter()
            .map(f64::abs)
            .fold(0.0_f64, f64::max))
    }

    fn jacobian(&mut self, vars: &[Var], r0: &[f64]) -> Result<Vec<Vec<f64>>, AdvSketchError> {
        let eps = 1e-7_f64;
        let mut jac = vec![vec![0.0_f64; vars.len()]; r0.len()];
        for (col, &v) in vars.iter().enumerate() {
            let save = self.get_var(v);
            self.set_var(v, save + eps);
            let rp = self.residuals()?;
            self.set_var(v, save);
            for row in 0..r0.len() {
                jac[row][col] = (rp[row] - r0[row]) / eps;
            }
        }
        Ok(jac)
    }

    fn jacobian_rank(&mut self, vars: &[Var], tol: f64) -> Result<usize, AdvSketchError> {
        if vars.is_empty() {
            return Ok(0);
        }
        let r0 = self.residuals()?;
        let jac = self.jacobian(vars, &r0)?;
        let scale = jac
            .iter()
            .flat_map(|r| r.iter())
            .fold(0.0_f64, |m, v| m.max(v.abs()));
        let pivot_tol = if scale > 0.0 {
            tol.max(MIN_RELATIVE_PIVOT_TOL) * scale
        } else {
            tol
        };
        let n_vars = vars.len();
        let mut rows = jac;
        let mut rank = 0usize;
        for col in 0..n_vars {
            if rank == rows.len() {
                break;
            }
            let mut piv = rank;
            let mut best = rows[rank][col].abs();
            for (r, row) in rows.iter().enumerate().skip(rank + 1) {
                if row[col].abs() > best {
                    best = row[col].abs();
                    piv = r;
                }
            }
            if best <= pivot_tol {
                continue;
            }
            rows.swap(rank, piv);
            let head = rows[rank].clone();
            let inv = 1.0 / head[col];
            for row in rows.iter_mut().skip(rank + 1) {
                let f = row[col] * inv;
                if f != 0.0 {
                    for (j, h) in head.iter().enumerate().skip(col) {
                        row[j] -= f * h;
                    }
                }
            }
            rank += 1;
        }
        Ok(rank)
    }

    fn report(
        &self,
        vars: &[Var],
        equations: usize,
        tol: f64,
        converged: bool,
        iterations: usize,
    ) -> Result<AdvSolveReport, AdvSketchError> {
        let mut copy = self.clone();
        let rank = copy.jacobian_rank(vars, tol)?;
        let free_dofs = vars.len().saturating_sub(rank);
        let redundant = equations.saturating_sub(rank);
        let over = converged && redundant > 0;
        let status = if !converged {
            "inconsistent"
        } else if free_dofs > 0 {
            "under-constrained"
        } else if over {
            "over-constrained"
        } else {
            "fully-constrained"
        };
        Ok(AdvSolveReport {
            converged,
            iterations,
            variables: vars.len(),
            equations,
            rank,
            free_dofs,
            redundant_equations: redundant,
            fully_constrained: converged && free_dofs == 0 && redundant == 0,
            over_constrained: over,
            status: status.to_string(),
        })
    }

    fn check_radii(&self) -> Result<(), AdvSketchError> {
        for (i, c) in self.circles.iter().enumerate() {
            if !c.radius_m.is_finite() || c.radius_m <= 0.0 {
                return Err(AdvSketchError::NegativeRadius(i, c.radius_m));
            }
        }
        Ok(())
    }

    /// Solves all constraints by Levenberg–Marquardt. Fixed points are not
    /// moved; every circle radius is a free variable. A radius that would end
    /// at or below zero is refused by name instead of reported as a solution.
    pub fn solve(&mut self, max_iters: usize, tol: f64) -> Result<AdvSolveReport, AdvSketchError> {
        if !tol.is_finite() || tol <= 0.0 {
            return Err(AdvSketchError::BadTolerance(tol));
        }
        self.validate()?;
        for c in &self.constraints {
            self.check_constraint_refs(c)?;
        }
        let vars = self.variables();
        let n_eq = self.residuals()?.len();
        if vars.is_empty() {
            let res = self.max_residual()?;
            let converged = res <= tol;
            let rep = self.report(&vars, n_eq, tol, converged, 0)?;
            if converged {
                self.check_radii()?;
            }
            return Ok(rep);
        }
        let mut iters = 0usize;
        let mut lambda = 1e-3_f64;
        let mut converged = false;
        let x_norm = self
            .points
            .iter()
            .map(|p| p.x.abs().max(p.y.abs()))
            .chain(self.circles.iter().map(|c| c.radius_m.abs()))
            .fold(1.0_f64, f64::max);

        'outer: for it in 0..max_iters.max(1) {
            iters = it + 1;
            let r = self.residuals()?;
            let max_res = r.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
            if max_res <= tol {
                converged = true;
                break;
            }
            let cost = r.iter().map(|v| v * v).sum::<f64>().sqrt();
            let jac = self.jacobian(&vars, &r)?;
            let n_vars = vars.len();
            let mut accepted = false;
            for _ in 0..LM_MAX_DAMPING_TRIES {
                let mut a = vec![vec![0.0_f64; n_vars]; n_vars];
                let mut b = vec![0.0_f64; n_vars];
                for i in 0..n_vars {
                    for row in 0..n_eq {
                        b[i] -= jac[row][i] * r[row];
                        for j in 0..n_vars {
                            a[i][j] += jac[row][i] * jac[row][j];
                        }
                    }
                }
                for (i, row) in a.iter_mut().enumerate() {
                    row[i] += lambda;
                }
                let Some(dx) = solve_dense(&mut a, &mut b) else {
                    lambda = (lambda * 10.0).min(LM_LAMBDA_MAX);
                    continue;
                };
                let step_norm = dx.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
                let saved: Vec<(Var, f64)> =
                    vars.iter().map(|&v| (v, self.get_var(v))).collect();
                for (col, &v) in vars.iter().enumerate() {
                    self.set_var(v, saved[col].1 + dx[col]);
                }
                let cost_new = self
                    .residuals()?
                    .iter()
                    .map(|v| v * v)
                    .sum::<f64>()
                    .sqrt();
                if cost_new.is_finite() && cost_new <= cost * (1.0 + 1e-14) {
                    lambda = (lambda * 0.3).max(LM_LAMBDA_MIN);
                    accepted = true;
                    if step_norm <= 1e-15 * x_norm {
                        break 'outer;
                    }
                    break;
                }
                for (v, val) in saved {
                    self.set_var(v, val);
                }
                lambda = (lambda * 10.0).min(LM_LAMBDA_MAX);
            }
            if !accepted {
                let res = self.max_residual()?;
                if res <= tol {
                    converged = true;
                    break;
                }
                return Err(AdvSketchError::Stalled { residual: res, damping: lambda });
            }
        }
        let last = self.max_residual()?;
        if last <= tol {
            converged = true;
        }
        if converged {
            self.check_radii()?;
        } else if iters >= max_iters.max(1) {
            // The loop ran out of iterations with a residual above tolerance;
            // report an inconsistent/unconverged sketch rather than an error so
            // callers can show the diagnostics, but set converged=false.
            let rep = self.report(&vars, n_eq, tol, false, iters)?;
            return Ok(rep);
        }
        let rep = self.report(&vars, n_eq, tol, converged, iters)?;
        if !converged {
            return Err(AdvSketchError::DidNotConverge(last));
        }
        Ok(rep)
    }

    /// Traces the line segments into closed loops, orders each loop around its
    /// boundary, computes signed area (positive = counter-clockwise) and
    /// classifies loops by nesting depth: even depth = outer boundary, odd
    /// depth = hole.
    pub fn validate_profile(&self) -> Result<ProfileReport, AdvSketchError> {
        self.validate()?;
        let mut neighbors: HashMap<usize, Vec<(usize, usize)>> = HashMap::new();
        for (idx, line) in self.lines.iter().enumerate() {
            neighbors.entry(line[0]).or_default().push((line[1], idx));
            neighbors.entry(line[1]).or_default().push((line[0], idx));
        }
        for (&id, edges) in &neighbors {
            if edges.len() != 2 {
                return Err(AdvSketchError::OpenProfile(id, edges.len()));
            }
        }
        let mut visited = vec![false; self.lines.len()];
        let mut raw_loops: Vec<Vec<usize>> = Vec::new();
        for start_edge in 0..self.lines.len() {
            if visited[start_edge] {
                continue;
            }
            let start_pt = self.lines[start_edge][0];
            let mut loop_pts = vec![start_pt];
            let mut cur_edge = start_edge;
            let mut cur_pt = start_pt;
            loop {
                visited[cur_edge] = true;
                let line = self.lines[cur_edge];
                let next = if line[0] == cur_pt { line[1] } else { line[0] };
                if next == start_pt {
                    break;
                }
                loop_pts.push(next);
                let edges = &neighbors[&next];
                let next_edge = edges
                    .iter()
                    .find(|(_, idx)| *idx != cur_edge && !visited[*idx])
                    .map(|(_, idx)| *idx);
                let Some(next_edge) = next_edge else {
                    return Err(AdvSketchError::OpenProfile(next, 1));
                };
                cur_edge = next_edge;
                cur_pt = next;
            }
            raw_loops.push(loop_pts);
        }
        let mut coords = Vec::with_capacity(raw_loops.len());
        for pts in &raw_loops {
            let mut poly = Vec::with_capacity(pts.len());
            for id in pts {
                poly.push(self.xy(*id)?);
            }
            let mut area2 = 0.0_f64;
            for i in 0..poly.len() {
                let j = (i + 1) % poly.len();
                area2 += poly[i].0 * poly[j].1 - poly[j].0 * poly[i].1;
            }
            let area = 0.5 * area2;
            if !area.is_finite() || area.abs() <= LOOP_AREA_MIN_M2 {
                return Err(AdvSketchError::DegenerateLoop(area));
            }
            coords.push((poly, area));
        }
        let mut loops = Vec::new();
        let mut outer_loops = 0usize;
        let mut hole_loops = 0usize;
        for i in 0..raw_loops.len() {
            let probe = coords[i].0[0];
            let mut depth = 0usize;
            for (j, (poly_j, _)) in coords.iter().enumerate() {
                if i != j && point_in_polygon(probe, poly_j) {
                    depth += 1;
                }
            }
            let kind = if depth.is_multiple_of(2) {
                outer_loops += 1;
                "outer"
            } else {
                hole_loops += 1;
                "hole"
            };
            loops.push(ProfileLoop {
                points: raw_loops[i].clone(),
                signed_area_m2: coords[i].1,
                nesting_depth: depth,
                kind: kind.to_string(),
            });
        }
        Ok(ProfileReport {
            closed: true,
            loops,
            outer_loops,
            hole_loops,
            segments: self.lines.len(),
        })
    }

    /// All constraint kinds present in this sketch, deduplicated, in a stable
    /// order.
    pub fn constraint_kinds(&self) -> Vec<&'static str> {
        let mut kinds: Vec<&'static str> = self.constraints.iter().map(|c| c.kind_name()).collect();
        kinds.sort_unstable();
        kinds.dedup();
        kinds
    }
}

fn point_in_polygon(p: (f64, f64), poly: &[(f64, f64)]) -> bool {
    let mut inside = false;
    let mut j = poly.len().saturating_sub(1);
    for i in 0..poly.len() {
        let (xi, yi) = poly[i];
        let (xj, yj) = poly[j];
        let crosses = (yi > p.1) != (yj > p.1);
        if crosses {
            let x_at = (xj - xi) * (p.1 - yi) / (yj - yi) + xi;
            if p.0 < x_at {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

fn solve_dense(a: &mut [Vec<f64>], b: &mut [f64]) -> Option<Vec<f64>> {
    let n = b.len();
    for k in 0..n {
        let mut piv = k;
        let mut max_v = a[k][k].abs();
        for (r, row) in a.iter().enumerate().skip(k + 1) {
            if row[k].abs() > max_v {
                max_v = row[k].abs();
                piv = r;
            }
        }
        a.swap(k, piv);
        b.swap(k, piv);
        if a[k][k].abs() <= 1e-14 {
            return None;
        }
        let diag = a[k][k];
        for i in (k + 1)..n {
            let f = a[i][k] / diag;
            let (head, tail) = a.split_at_mut(i);
            for (dst, &src) in tail[0][k..n].iter_mut().zip(head[k][k..n].iter()) {
                *dst -= f * src;
            }
            b[i] -= f * b[k];
        }
    }
    let mut x = vec![0.0_f64; n];
    for i in (0..n).rev() {
        let mut sum = b[i];
        for j in (i + 1)..n {
            sum -= a[i][j] * x[j];
        }
        if a[i][i].abs() <= 1e-14 {
            return None;
        }
        x[i] = sum / a[i][i];
    }
    Some(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(id: usize, x: f64, y: f64, fixed: bool) -> AdvPoint {
        AdvPoint { id, x, y, fixed }
    }

    #[test]
    fn rectangle_is_fully_constrained_with_zero_dof() {
        // Corner 0 fixed at origin, corner 1 horizontal + length 2, corner 2
        // offset from corner 1 by (0, 1), corner 3 offset from 0 by (0, 1) and
        // from 2 by (-2, 0).
        let mut sk = SketchProfile {
            points: vec![
                pt(0, 0.0, 0.0, true),
                pt(1, 2.0, 0.0, false),
                pt(2, 2.0, 1.0, false),
                pt(3, 0.0, 1.0, false),
            ],
            lines: vec![[0, 1], [1, 2], [2, 3], [3, 0]],
            circles: vec![],
            arcs: vec![],
            ellipses: vec![],
            splines: vec![],
            constraints: vec![
                AdvancedConstraint::Horizontal { a: 0, b: 1 },
                AdvancedConstraint::DistanceX { a: 0, b: 1, value_m: 2.0 },
                AdvancedConstraint::Vertical { a: 1, b: 2 },
                AdvancedConstraint::DistanceY { a: 1, b: 2, value_m: 1.0 },
                AdvancedConstraint::Vertical { a: 0, b: 3 },
                AdvancedConstraint::DistanceY { a: 0, b: 3, value_m: 1.0 },
            ],
        };
        let rep = sk.solve(200, 1e-9).expect("rectangle solves");
        assert!(rep.converged, "{rep:?}");
        assert_eq!(rep.free_dofs, 0, "{rep:?}");
        assert_eq!(rep.status, "fully-constrained");
        assert!(rep.fully_constrained);
        let prof = sk.validate_profile().expect("closed rectangle");
        assert!(prof.closed);
        assert_eq!(prof.loops.len(), 1);
        assert_eq!(prof.loops[0].kind, "outer");
        assert!((prof.loops[0].signed_area_m2 - 2.0).abs() < 1e-9, "{prof:?}");
    }

    #[test]
    fn tangent_circle_gets_its_radius_and_touches_the_line() {
        let mut sk = SketchProfile {
            points: vec![
                pt(0, 0.0, 0.0, true),
                pt(1, 4.0, 0.0, true),
                pt(2, 2.0, 3.0, false), // circle centre, free
            ],
            lines: vec![[0, 1]],
            circles: vec![SketchCircle { center: 2, radius_m: 0.4 }],
            arcs: vec![],
            ellipses: vec![],
            splines: vec![],
            constraints: vec![
                AdvancedConstraint::TangentLineCircle { line: [0, 1], circle: 0 },
                AdvancedConstraint::DistanceX { a: 0, b: 2, value_m: 2.0 },
                AdvancedConstraint::DistanceY { a: 0, b: 2, value_m: 1.0 },
                AdvancedConstraint::Diameter { circle: 0, value_m: 2.0 },
            ],
        };
        let rep = sk.solve(200, 1e-9).expect("tangent solves");
        assert!(rep.converged, "{rep:?}");
        assert!((sk.circles[0].radius_m - 1.0).abs() < 1e-9, "{:?}", sk.circles);
        assert!((sk.points[2].y - 1.0).abs() < 1e-9);
    }

    #[test]
    fn symmetric_midpoint_and_point_on_line_hold() {
        let mut sk = SketchProfile {
            points: vec![
                pt(0, 0.0, 0.0, true),
                pt(1, 2.0, 0.0, true),
                pt(2, -1.0, 0.0, true),
                pt(3, 3.5, 1.2, false),
                pt(4, 0.4, 0.6, false),
            ],
            lines: vec![],
            circles: vec![],
            arcs: vec![],
            ellipses: vec![],
            splines: vec![],
            constraints: vec![
                AdvancedConstraint::Symmetric { a: 2, b: 3, axis: [0, 1] },
                AdvancedConstraint::Midpoint { point: 4, a: 2, b: 3 },
                AdvancedConstraint::PointOnLine { point: 4, line: [0, 1] },
            ],
        };
        // Point 3 is the mirror of point 2 (-1, 0) across the x-axis, so it
        // lands at (-1, 0); point 4 is its midpoint on the axis.
        let rep = sk.solve(200, 1e-9).expect("symmetric solve");
        assert!(rep.converged, "{rep:?}");
        assert!((sk.points[4].x + 1.0).abs() < 1e-9, "midpoint x = {}", sk.points[4].x);
        assert!(sk.points[4].y.abs() < 1e-9);
        assert!((sk.points[3].x + 1.0).abs() < 1e-9, "mirror x = {}", sk.points[3].x);
        assert!(sk.points[3].y.abs() < 1e-9, "mirror y = {}", sk.points[3].y);
    }

    #[test]
    fn angle_parallel_and_collinear_constraints_agree() {
        let mut sk = SketchProfile {
            points: vec![
                pt(0, 0.0, 0.0, true),
                pt(1, 1.0, 0.0, true),
                pt(2, 0.0, 0.0, true),
                pt(3, 2.0, 0.3, false),
                pt(4, 1.0, 0.1, false),
                pt(5, 2.0, 0.1, false),
            ],
            lines: vec![],
            circles: vec![],
            arcs: vec![],
            ellipses: vec![],
            splines: vec![],
            constraints: vec![
                AdvancedConstraint::Angle {
                    line_a: [0, 1],
                    line_b: [2, 3],
                    value_deg: 90.0,
                },
                AdvancedConstraint::Distance { a: 2, b: 3, value_m: 2.0 },
                AdvancedConstraint::Collinear { a: 0, b: 4, c: 5 },
            ],
        };
        let rep = sk.solve(200, 1e-9).expect("angle solves");
        assert!(rep.converged, "{rep:?}");
        assert!((sk.points[3].x - 0.0).abs() < 1e-7, "x = {}", sk.points[3].x);
        assert!((sk.points[3].y - 2.0).abs() < 1e-6, "y = {}", sk.points[3].y);
        // Collinear points 0, 4, 5.
        let cross = sk.points[4].x * sk.points[5].y - sk.points[4].y * sk.points[5].x;
        assert!(cross.abs() < 1e-8, "cross = {cross}");
    }

    #[test]
    fn under_and_over_constrained_statuses_are_reported() {
        // Two free points with one distance: 3 DOF remain.
        let mut under = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, false), pt(1, 2.3, 0.2, false)],
            constraints: vec![AdvancedConstraint::Distance {
                a: 0,
                b: 1,
                value_m: 2.0,
            }],
            ..Default::default()
        };
        let rep = under.solve(100, 1e-10).expect("under-constrained solves");
        assert!(rep.converged);
        assert_eq!(rep.free_dofs, 3, "{rep:?}");
        assert_eq!(rep.status, "under-constrained");
        assert!(!rep.fully_constrained);

        // Fully fixed pair + the same distance again is redundant, not
        // inconsistent: it converges and reports the duplicate row.
        let mut over = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, true), pt(1, 2.0, 0.0, true)],
            constraints: vec![
                AdvancedConstraint::Distance { a: 0, b: 1, value_m: 2.0 },
                AdvancedConstraint::Distance { a: 0, b: 1, value_m: 2.0 },
            ],
            ..Default::default()
        };
        let rep = over.solve(10, 1e-9).expect("redundant still solves");
        assert!(rep.converged);
        assert!(rep.over_constrained, "{rep:?}");
        assert_eq!(rep.redundant_equations, 2, "{rep:?}");
        assert_eq!(rep.status, "over-constrained");
    }

    #[test]
    fn conflicting_constraints_report_inconsistent_not_success() {
        let mut sk = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, true), pt(1, 2.0, 0.0, true)],
            constraints: vec![AdvancedConstraint::Distance {
                a: 0,
                b: 1,
                value_m: 3.0,
            }],
            ..Default::default()
        };
        let rep = sk.solve(5, 1e-9).expect("fixed-point conflict is a report");
        assert!(!rep.converged, "{rep:?}");
        assert_eq!(rep.status, "inconsistent");
        assert!(rep.free_dofs == 0);
    }

    #[test]
    fn circle_constraints_cover_concentric_equal_and_negative_radius() {
        let mut sk = SketchProfile {
            points: vec![
                pt(0, 0.0, 0.0, true),
                pt(1, 0.4, -0.3, false),
            ],
            circles: vec![
                SketchCircle { center: 0, radius_m: 1.0 },
                SketchCircle { center: 1, radius_m: 0.6 },
            ],
            constraints: vec![
                AdvancedConstraint::Concentric { circle_a: 0, circle_b: 1 },
                AdvancedConstraint::EqualRadius { circle_a: 0, circle_b: 1 },
            ],
            ..Default::default()
        };
        let rep = sk.solve(100, 1e-9).expect("concentric solves");
        assert!(rep.converged);
        assert!((sk.points[1].x).abs() < 1e-9 && (sk.points[1].y).abs() < 1e-9);
        assert!((sk.circles[0].radius_m - 0.8).abs() < 1e-9, "{:?}", sk.circles);
        assert!((sk.circles[1].radius_m - 0.8).abs() < 1e-9, "{:?}", sk.circles);

        let mut bad = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, true)],
            circles: vec![SketchCircle { center: 0, radius_m: 0.5 }],
            constraints: vec![AdvancedConstraint::Radius {
                circle: 0,
                value_m: -1.0,
            }],
            ..Default::default()
        };
        assert!(matches!(bad.solve(10, 1e-9), Err(AdvSketchError::BadValue { .. })));
    }

    #[test]
    fn profile_validation_classifies_holes_and_refuses_open_chains() {
        // Outer square 4 x 4 (CCW) and an inner square 2 x 2 (CCW as written,
        // still classified by nesting depth, not winding).
        let sk = SketchProfile {
            points: vec![
                pt(0, 0.0, 0.0, true),
                pt(1, 4.0, 0.0, true),
                pt(2, 4.0, 4.0, true),
                pt(3, 0.0, 4.0, true),
                pt(4, 1.0, 1.0, true),
                pt(5, 3.0, 1.0, true),
                pt(6, 3.0, 3.0, true),
                pt(7, 1.0, 3.0, true),
            ],
            lines: vec![
                [0, 1],
                [1, 2],
                [2, 3],
                [3, 0],
                [4, 5],
                [5, 6],
                [6, 7],
                [7, 4],
            ],
            ..Default::default()
        };
        let rep = sk.validate_profile().expect("two loops");
        assert!(rep.closed);
        assert_eq!(rep.loops.len(), 2);
        assert_eq!(rep.outer_loops, 1);
        assert_eq!(rep.hole_loops, 1);
        let outer = rep.loops.iter().find(|l| l.kind == "outer").unwrap();
        let hole = rep.loops.iter().find(|l| l.kind == "hole").unwrap();
        assert_eq!(outer.nesting_depth, 0);
        assert_eq!(hole.nesting_depth, 1);
        assert!((outer.signed_area_m2.abs() - 16.0).abs() < 1e-9);
        assert!((hole.signed_area_m2.abs() - 4.0).abs() < 1e-9);

        // Remove one edge: the two dangling corners have degree 1.
        let mut open = sk.clone();
        open.lines.pop();
        let err = open.validate_profile().expect_err("open profile must refuse");
        assert!(matches!(err, AdvSketchError::OpenProfile(_, 1)), "{err}");
    }

    #[test]
    fn entities_validate_and_round_trip_as_json() {
        let sk = SketchProfile {
            points: vec![
                pt(0, 0.0, 0.0, true),
                pt(1, 1.0, 0.0, false),
                pt(2, 1.0, 1.0, false),
                pt(3, 0.0, 1.0, false),
            ],
            lines: vec![[0, 1], [1, 2]],
            circles: vec![SketchCircle { center: 0, radius_m: 2.0 }],
            arcs: vec![SketchArc { center: 0, start: 1, end: 3 }],
            ellipses: vec![SketchEllipse { center: 0, rx_m: 2.0, ry_m: 1.0 }],
            splines: vec![SketchSpline { control_points: vec![0, 1, 2], closed: false }],
            constraints: vec![AdvancedConstraint::Radius { circle: 0, value_m: 2.0 }],
        };
        sk.validate().expect("valid entities");
        let json = serde_json::to_string(&sk).expect("serialize");
        let back: SketchProfile = serde_json::from_str(&json).expect("deserialize");
        assert_eq!(back, sk);

        let mut bad_spline = sk.clone();
        bad_spline.splines[0].control_points = vec![0, 1];
        assert!(matches!(bad_spline.validate(), Err(AdvSketchError::BadSpline(2))));

        let mut bad_ellipse = sk.clone();
        bad_ellipse.ellipses[0].rx_m = -1.0;
        assert!(matches!(bad_ellipse.validate(), Err(AdvSketchError::BadValue { .. })));

        // Unknown field in JSON is refused, not ignored.
        let bad_json = json.replace("\"closed\":false", "\"closed\":false,\"mystery\":1");
        assert!(serde_json::from_str::<SketchProfile>(&bad_json).is_err());
    }

    #[test]
    fn all_twenty_constraint_kinds_are_named() {
        let constraints = vec![
            AdvancedConstraint::Coincident { a: 0, b: 1 },
            AdvancedConstraint::Horizontal { a: 0, b: 1 },
            AdvancedConstraint::Vertical { a: 0, b: 1 },
            AdvancedConstraint::Parallel { line_a: [0, 1], line_b: [0, 1] },
            AdvancedConstraint::Perpendicular { line_a: [0, 1], line_b: [0, 1] },
            AdvancedConstraint::Collinear { a: 0, b: 1, c: 2 },
            AdvancedConstraint::TangentLineCircle { line: [0, 1], circle: 0 },
            AdvancedConstraint::Concentric { circle_a: 0, circle_b: 1 },
            AdvancedConstraint::EqualRadius { circle_a: 0, circle_b: 1 },
            AdvancedConstraint::EqualLength { line_a: [0, 1], line_b: [0, 1] },
            AdvancedConstraint::Symmetric { a: 0, b: 1, axis: [0, 1] },
            AdvancedConstraint::Midpoint { point: 0, a: 1, b: 2 },
            AdvancedConstraint::PointOnLine { point: 0, line: [1, 2] },
            AdvancedConstraint::DistanceX { a: 0, b: 1, value_m: 1.0 },
            AdvancedConstraint::DistanceY { a: 0, b: 1, value_m: 1.0 },
            AdvancedConstraint::Distance { a: 0, b: 1, value_m: 1.0 },
            AdvancedConstraint::Radius { circle: 0, value_m: 1.0 },
            AdvancedConstraint::Diameter { circle: 0, value_m: 1.0 },
            AdvancedConstraint::Angle { line_a: [0, 1], line_b: [0, 1], value_deg: 45.0 },
            AdvancedConstraint::Fixed { point: 0, x_m: 0.0, y_m: 0.0 },
        ];
        let sk = SketchProfile { constraints, ..Default::default() };
        let kinds = sk.constraint_kinds();
        assert_eq!(kinds.len(), 20, "{kinds:?}");
    }

    #[test]
    fn missing_references_and_bad_tolerance_are_refused_by_name() {
        let mut sk = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, true)],
            constraints: vec![AdvancedConstraint::Coincident { a: 0, b: 7 }],
            ..Default::default()
        };
        assert!(matches!(
            sk.solve(10, 1e-9),
            Err(AdvSketchError::UnknownPoint(7))
        ));
        let mut bad = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, true)],
            constraints: vec![AdvancedConstraint::Radius { circle: 3, value_m: 1.0 }],
            ..Default::default()
        };
        assert!(matches!(
            bad.solve(10, 1e-9),
            Err(AdvSketchError::UnknownCircle { index: 3, .. })
        ));
        let mut tol = SketchProfile { points: vec![pt(0, 0.0, 0.0, true)], ..Default::default() };
        assert!(matches!(
            tol.solve(10, 0.0),
            Err(AdvSketchError::BadTolerance(_))
        ));
    }
}
