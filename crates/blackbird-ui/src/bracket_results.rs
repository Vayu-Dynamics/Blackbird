// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Structural results view for the exact bracket workflow.
//!
//! This module is a view over real solver output only. It reads a saved
//! `CadDocument` plus the `results.json` produced by
//! `blackbird_structures::run_structural_workflow`, validates that the two
//! agree, and paints the computed field on the boundary of the actual Tet4
//! Gmsh mesh. Missing configuration, a missing results file, a stale or
//! inconsistent record and a failed solve are all named errors or an explicit
//! empty state; no field value, colour or factor of safety is invented.
//!
//! Principal stresses are taken from the real computed stress tensor of each
//! element (`voigt_stress_pa`) through `principal_stresses_pa` and checked
//! against the solver's stored principal values.
//!
//! The factor-of-safety field (plan 12H §11.1) is derived, not invented:
//! the saved failure report assesses every element under the von Mises yield
//! criterion against the material record's `strength.yield_pa` allowable
//! (the results-file loader pins exactly that), so element FoS is
//! `yield / von_mises`. `from_parts` re-checks the failure rows (ids,
//! criterion, allowable, utilisation, stored safety factor) before deriving
//! anything, and refuses by name if they do not support the field. Display
//! values are capped at [`FOS_DISPLAY_CAP`]; a zero-stress element has
//! infinite FoS and is shown at the cap, labelled as capped — never as a
//! finite measured value, and never NaN/inf in the legend.

use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::time::Duration;

use blackbird_cad::document::CadDocument;
use blackbird_cad::document_kernel::AnalysisRecord;
use blackbird_cad::kernel::{discover_external_kernel, GeometryKernel};
use blackbird_core::cancel::CancelToken;
use blackbird_structures::failure::{principal_stresses_pa, FailureCriterion};
use blackbird_structures::workflow::{
    build_bracket_document, run_structural_workflow, WorkflowResults,
};
use blackbird_structures::ElementKind;
use egui::epaint::TextShape;
use egui::{Color32, CornerRadius, Pos2, Rect, Sense, Stroke, StrokeKind, Vec2};

use crate::design::Tokens;
use crate::mesh_field::{map_scalar, ColorMap};

/// Schema written by the results view when it reports a readout (not a file).
pub const BRACKET_VIEW_SCHEMA: &str = "bb-bracket-results-view/1";

/// Display cap for the factor-of-safety field. FoS is unbounded above
/// (zero von Mises stress means infinite FoS), so the contour/legend cap
/// display values here and label capped elements as `>= cap`; the uncapped
/// value stays available in the probe and the stored minimum. The cap is a
/// display bound only — it never feeds a safety verdict.
pub const FOS_DISPLAY_CAP: f64 = 10.0;

/// Named failures of the bracket results view. Every message starts with a
/// stable code so a caller or a test can identify the cause.
#[derive(Debug, Clone, PartialEq)]
pub enum BracketViewError {
    DocumentIo { path: String, message: String },
    DocumentInvalid { path: String, message: String },
    NoEngineering { path: String },
    NoPart { path: String },
    NoAnalysis { path: String },
    ResultsPathMissing { path: String },
    ResultsIo { path: String, message: String },
    ResultsInvalid { path: String, reason: String },
    KernelUnavailable,
    SolveFailed { message: String },
    SaveFailed { path: String, message: String },
}

impl std::fmt::Display for BracketViewError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::DocumentIo { path, message } => {
                write!(f, "bracket_view_document_io: cannot read document '{path}': {message}")
            }
            Self::DocumentInvalid { path, message } => {
                write!(f, "bracket_view_document_invalid: document '{path}' is not usable: {message}")
            }
            Self::NoEngineering { path } => write!(
                f,
                "bracket_view_no_engineering: document '{path}' has no engineering model (material, mesh, supports, loads)"
            ),
            Self::NoPart { path } => {
                write!(f, "bracket_view_no_part: document '{path}' has no part to analyse")
            }
            Self::NoAnalysis { path } => write!(
                f,
                "bracket_view_no_analysis: document '{path}' has no stored structural analysis; run the analysis first"
            ),
            Self::ResultsPathMissing { path } => write!(
                f,
                "bracket_view_no_results_path: analysis record in '{path}' has no results file path"
            ),
            Self::ResultsIo { path, message } => {
                write!(f, "bracket_view_results_io: cannot read results '{path}': {message}")
            }
            Self::ResultsInvalid { path, reason } => {
                write!(f, "bracket_view_results_invalid: results '{path}' are not usable: {reason}")
            }
            Self::KernelUnavailable => write!(
                f,
                "bracket_view_kernel_unavailable: no exact geometry kernel found (FreeCAD or Python with cadquery-ocp)"
            ),
            Self::SolveFailed { message } => {
                write!(f, "bracket_view_solve_failed: structural workflow failed: {message}")
            }
            Self::SaveFailed { path, message } => {
                write!(f, "bracket_view_save_failed: cannot save updated document '{path}': {message}")
            }
        }
    }
}

impl std::error::Error for BracketViewError {}

/// One computed scalar field on the real mesh.
#[derive(Debug, Clone)]
pub struct BracketField {
    pub kind: FieldKind,
    /// Smallest value in the field, in SI units (m for displacement, Pa for
    /// stress, unitless for factor of safety).
    pub min_si: f64,
    /// Largest value in the field, in SI units. For factor of safety this is
    /// the display-capped maximum (see [`FOS_DISPLAY_CAP`]).
    pub max_si: f64,
    /// One value per Tet4 element in `BracketDisplayData::elements` order.
    /// For stress fields this is the element value itself. For displacement
    /// it is the mean of the magnitudes at the element's four nodes; the
    /// legend and min/max come from the nodal magnitude field. For factor
    /// of safety it is `min(yield / von_mises, FOS_DISPLAY_CAP)`, with a
    /// zero-stress element at the cap.
    pub element_values: Vec<f64>,
}

impl BracketField {
    pub fn min_display(&self) -> f64 {
        self.kind.to_display(self.min_si)
    }

    pub fn max_display(&self) -> f64 {
        self.kind.to_display(self.max_si)
    }

    pub fn mid_display(&self) -> f64 {
        0.5 * (self.min_display() + self.max_display())
    }
}

/// Fields the results view can show.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FieldKind {
    DisplacementMagnitude,
    VonMises,
    MaxPrincipal,
    MinPrincipal,
    /// Element factor of safety against yield, `yield / von_mises`,
    /// display-capped at [`FOS_DISPLAY_CAP`]. Low is critical.
    FactorOfSafety,
    /// Element Frobenius Jacobian condition number (`>= 3.0`, ideal = `3.0`).
    /// Higher values highlight distorted/skewed elements (hot on Turbo ramp).
    MeshQuality,
}

impl FieldKind {
    pub const ALL: [FieldKind; 6] = [
        Self::DisplacementMagnitude,
        Self::VonMises,
        Self::MaxPrincipal,
        Self::MinPrincipal,
        Self::FactorOfSafety,
        Self::MeshQuality,
    ];

    pub fn index(self) -> usize {
        match self {
            Self::DisplacementMagnitude => 0,
            Self::VonMises => 1,
            Self::MaxPrincipal => 2,
            Self::MinPrincipal => 3,
            Self::FactorOfSafety => 4,
            Self::MeshQuality => 5,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::DisplacementMagnitude => "Displacement |u|",
            Self::VonMises => "von Mises stress",
            Self::MaxPrincipal => "Max principal stress",
            Self::MinPrincipal => "Min principal stress",
            Self::FactorOfSafety => "Factor of safety (yield / von Mises)",
            Self::MeshQuality => "Mesh quality (Jacobian cond, ideal 3.0)",
        }
    }

    pub fn short_label(self) -> &'static str {
        match self {
            Self::DisplacementMagnitude => "Displacement",
            Self::VonMises => "von Mises",
            Self::MaxPrincipal => "Max principal",
            Self::MinPrincipal => "Min principal",
            Self::FactorOfSafety => "Factor of safety",
            Self::MeshQuality => "Mesh quality",
        }
    }

    pub fn unit(self) -> &'static str {
        match self {
            Self::DisplacementMagnitude => "mm",
            Self::VonMises | Self::MaxPrincipal | Self::MinPrincipal => "MPa",
            Self::FactorOfSafety | Self::MeshQuality => "unitless",
        }
    }

    /// Converts a value from SI (m or Pa; FoS is already unitless) to the
    /// display unit of this field.
    pub fn to_display(self, si: f64) -> f64 {
        match self {
            Self::DisplacementMagnitude => si * 1.0e3,
            Self::VonMises | Self::MaxPrincipal | Self::MinPrincipal => si * 1.0e-6,
            Self::FactorOfSafety | Self::MeshQuality => si,
        }
    }

    /// Converts a value from the display unit back to SI.
    pub fn from_display(self, display: f64) -> f64 {
        match self {
            Self::DisplacementMagnitude => display * 1.0e-3,
            Self::VonMises | Self::MaxPrincipal | Self::MinPrincipal => display * 1.0e6,
            Self::FactorOfSafety | Self::MeshQuality => display,
        }
    }

    /// Colour-map parameter in `0..=1` for `value` within `[min, max]`
    /// (Turbo: 0 is the low/cool end, 1 the high/hot end). Factor of
    /// safety is inverted — low FoS is critical and must render hot —
    /// every other field maps low to cool as before. A degenerate or
    /// non-finite range maps to the middle, never NaN.
    pub fn colour_t(self, value: f64, min: f64, max: f64) -> f32 {
        let range = max - min;
        if !value.is_finite() || !range.is_finite() || range <= 0.0 {
            return 0.5;
        }
        let t = ((value - min) / range).clamp(0.0, 1.0);
        let t = if self == Self::FactorOfSafety {
            1.0 - t
        } else {
            t
        };
        t as f32
    }
}

/// One boundary triangle of the volume mesh, with the element that owns it.
#[derive(Debug, Clone, Copy)]
pub struct SurfaceTriangle {
    pub element_index: usize,
    pub nodes: [usize; 3],
}

/// Value the UI displays for the selected field and stored record.
#[derive(Debug, Clone, PartialEq)]
pub struct DisplayedReadout {
    pub schema: &'static str,
    pub field: FieldKind,
    pub field_label: &'static str,
    pub unit: &'static str,
    pub legend_min_display: f64,
    pub legend_max_display: f64,
    pub legend_mid_display: f64,
    pub legend_min_si: f64,
    pub legend_max_si: f64,
    pub max_displacement_m: f64,
    pub max_von_mises_pa: f64,
    pub max_principal_pa: f64,
    pub min_principal_pa: f64,
    pub principal_max_abs_pa: f64,
    pub min_safety_factor: Option<f64>,
    /// Yield strength the FoS field was derived from (`strength.yield_pa`
    /// allowable in the saved failure report).
    pub yield_strength_pa: Option<f64>,
    /// Elements whose true FoS is at/above [`FOS_DISPLAY_CAP`] (including
    /// zero-stress elements with infinite FoS), shown at the cap.
    pub fos_capped_elements: usize,
    pub material: String,
    pub node_count: usize,
    pub element_count: usize,
    pub solver: String,
    pub run_id: String,
}

/// Probe of one mesh node (plan 12H §11.3). Mesh node indices are not CAD
/// topology ids; the UI labels them as mesh nodes.
#[derive(Debug, Clone, PartialEq)]
pub struct NodeProbe {
    pub node_index: usize,
    pub coordinates_m: [f64; 3],
    pub displacement_m: [f64; 3],
    pub displacement_magnitude_m: f64,
    pub run_id: String,
}

/// Probe of one Tet4 mesh element (plan 12H §11.3). `field_value_si` is the
/// element value of the selected field: the solver element stress for stress
/// fields, and for displacement the mean of the four nodal magnitudes (the
/// same documented projection the contour uses — not a nodal value).
#[derive(Debug, Clone, PartialEq)]
pub struct ElementProbe {
    pub element_index: usize,
    /// Solver/mesh element id (not a CAD topology id).
    pub element_id: usize,
    pub element_kind: &'static str,
    pub node_indices: [usize; 4],
    pub centroid_m: [f64; 3],
    pub field: FieldKind,
    pub field_label: &'static str,
    pub unit: &'static str,
    pub field_value_si: f64,
    pub field_value_display: f64,
    pub von_mises_pa: f64,
    pub max_principal_pa: f64,
    pub min_principal_pa: f64,
    /// Uncapped element factor of safety `yield / von_mises`; `None` when
    /// the element has zero von Mises stress (FoS is infinite) or no yield
    /// strength backs the data. Never a capped display value.
    pub safety_factor: Option<f64>,
    pub run_id: String,
}

/// A click probe: the picked surface element plus its screen-nearest node.
#[derive(Debug, Clone, PartialEq)]
pub struct ResultProbe {
    pub element: ElementProbe,
    pub nearest_node: NodeProbe,
}

/// One projected boundary triangle for screen-space picking: owning element
/// index, its three mesh node indices, screen points, and view depth
/// (larger is nearer the camera, matching the painter's-algorithm sort).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProjectedTriangle {
    pub element_index: usize,
    pub nodes: [usize; 3],
    pub points: [[f32; 2]; 3],
    pub depth: f32,
}

/// Picks the front-most projected triangle containing `point`; if none
/// contains it, the nearest triangle centroid within `fallback_radius_px`
/// (0 disables the fallback). Non-finite input never picks. Returns the
/// triangle index into `triangles`.
pub fn pick_projected_triangle(
    point: [f32; 2],
    triangles: &[ProjectedTriangle],
    fallback_radius_px: f32,
) -> Option<usize> {
    if !point.iter().all(|v| v.is_finite()) {
        return None;
    }
    let mut best: Option<(usize, f32)> = None;
    for (i, tri) in triangles.iter().enumerate() {
        if !tri.depth.is_finite() || tri.points.iter().flatten().any(|v| !v.is_finite()) {
            continue;
        }
        if point_in_triangle(point, tri.points)
            && best.is_none_or(|(_, depth)| tri.depth > depth)
        {
            best = Some((i, tri.depth));
        }
    }
    if let Some((i, _)) = best {
        return Some(i);
    }
    if !(fallback_radius_px.is_finite() && fallback_radius_px > 0.0) {
        return None;
    }
    let mut nearest: Option<(usize, f32)> = None;
    for (i, tri) in triangles.iter().enumerate() {
        if tri.points.iter().flatten().any(|v| !v.is_finite()) {
            continue;
        }
        let cx = (tri.points[0][0] + tri.points[1][0] + tri.points[2][0]) / 3.0;
        let cy = (tri.points[0][1] + tri.points[1][1] + tri.points[2][1]) / 3.0;
        let d2 = (cx - point[0]).powi(2) + (cy - point[1]).powi(2);
        if d2 <= fallback_radius_px * fallback_radius_px
            && nearest.is_none_or(|(_, best_d2)| d2 < best_d2)
        {
            nearest = Some((i, d2));
        }
    }
    nearest.map(|(i, _)| i)
}

fn point_in_triangle(point: [f32; 2], tri: [[f32; 2]; 3]) -> bool {
    let sign = |a: [f32; 2], b: [f32; 2], c: [f32; 2]| {
        (a[0] - c[0]) * (b[1] - c[1]) - (b[0] - c[0]) * (a[1] - c[1])
    };
    let d1 = sign(point, tri[0], tri[1]);
    let d2 = sign(point, tri[1], tri[2]);
    let d3 = sign(point, tri[2], tri[0]);
    let has_neg = d1 < 0.0 || d2 < 0.0 || d3 < 0.0;
    let has_pos = d1 > 0.0 || d2 > 0.0 || d3 > 0.0;
    !(has_neg && has_pos)
}

/// Validated display data built from a saved workflow run.
#[derive(Debug, Clone)]
pub struct BracketDisplayData {
    pub document_name: String,
    pub material: String,
    /// Minimum factor of safety from the stored `AnalysisRecord`, checked
    /// against the failure report and the derived FoS field in `from_parts`.
    pub safety_factor: Option<f64>,
    /// Yield strength (Pa) from the failure report's `strength.yield_pa`
    /// allowable; backs the per-element FoS field. `None` only for
    /// hand-built data, which `validate` then refuses.
    pub yield_strength_pa: Option<f64>,
    /// Elements shown at [`FOS_DISPLAY_CAP`] because their true FoS is
    /// at/above the cap or infinite (zero von Mises stress).
    pub fos_capped_elements: usize,
    pub solver: String,
    pub run_id: String,
    pub results_hash: String,
    pub mesh_size_m: f64,
    pub record: AnalysisRecord,
    pub nodes_m: Vec<[f64; 3]>,
    pub nodal_displacements_m: Vec<[f64; 3]>,
    pub nodal_displacement_magnitudes_m: Vec<f64>,
    pub elements: Vec<[usize; 4]>,
    pub element_ids: Vec<usize>,
    pub surface_triangles: Vec<SurfaceTriangle>,
    fields: [BracketField; 6],
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub bbox_diagonal_m: f64,
    pub auto_deformation_scale: f64,
    pub max_displacement_m: f64,
    pub max_von_mises_pa: f64,
    pub max_principal_pa: f64,
    pub min_principal_pa: f64,
}

/// Display value of one element's factor of safety: `yield / von_mises`
/// capped at [`FOS_DISPLAY_CAP`]. Zero von Mises stress means infinite FoS
/// and displays at the cap. Callers validate `yield_pa` finite/positive and
/// `von_mises_pa` finite/non-negative first; anything else also lands on
/// the cap rather than producing NaN/inf for the legend.
pub fn fos_display_value(yield_pa: f64, von_mises_pa: f64) -> f64 {
    if !(yield_pa.is_finite() && yield_pa > 0.0) || von_mises_pa.is_nan() || von_mises_pa <= 0.0 {
        return FOS_DISPLAY_CAP;
    }
    (yield_pa / von_mises_pa).min(FOS_DISPLAY_CAP)
}

fn rel_close(a: f64, b: f64, rel: f64, abs: f64) -> bool {
    let scale = a.abs().max(b.abs());
    let tol = rel * scale + abs;
    (a - b).abs() <= tol
}

impl BracketDisplayData {
    pub fn field(&self, kind: FieldKind) -> &BracketField {
        &self.fields[kind.index()]
    }

    /// Node position after applying deformation with `scale` (m of display per
    /// m of displacement, i.e. the exaggeration factor). The displacement
    /// vector is the solver's real nodal displacement.
    pub fn deformed_node(&self, index: usize, scale: f64) -> [f64; 3] {
        let p = self.nodes_m[index];
        let u = self.nodal_displacements_m[index];
        [
            p[0] + scale * u[0],
            p[1] + scale * u[1],
            p[2] + scale * u[2],
        ]
    }

    /// Node probe by mesh node index; `None` out of range or non-finite.
    pub fn node_probe(&self, node_index: usize) -> Option<NodeProbe> {
        let coordinates_m = *self.nodes_m.get(node_index)?;
        let displacement_m = *self.nodal_displacements_m.get(node_index)?;
        let displacement_magnitude_m = *self.nodal_displacement_magnitudes_m.get(node_index)?;
        if coordinates_m.iter().chain(&displacement_m).any(|v| !v.is_finite())
            || !displacement_magnitude_m.is_finite()
        {
            return None;
        }
        Some(NodeProbe {
            node_index,
            coordinates_m,
            displacement_m,
            displacement_magnitude_m,
            run_id: self.run_id.clone(),
        })
    }

    /// Element probe by element index for `field`; `None` out of range,
    /// inconsistent, or non-finite. Stress values come from the validated
    /// element fields, never from nodal averaging.
    pub fn element_probe(&self, element_index: usize, field: FieldKind) -> Option<ElementProbe> {
        let node_indices = *self.elements.get(element_index)?;
        let element_id = *self.element_ids.get(element_index)?;
        let field_value_si = *self.field(field).element_values.get(element_index)?;
        let von_mises_pa = *self
            .field(FieldKind::VonMises)
            .element_values
            .get(element_index)?;
        let max_principal_pa = *self
            .field(FieldKind::MaxPrincipal)
            .element_values
            .get(element_index)?;
        let min_principal_pa = *self
            .field(FieldKind::MinPrincipal)
            .element_values
            .get(element_index)?;
        let mut centroid_m = [0.0; 3];
        for &n in &node_indices {
            let p = self.nodes_m.get(n)?;
            if p.iter().any(|v| !v.is_finite()) {
                return None;
            }
            for k in 0..3 {
                centroid_m[k] += p[k] / 4.0;
            }
        }
        if [field_value_si, von_mises_pa, max_principal_pa, min_principal_pa]
            .iter()
            .any(|v| !v.is_finite())
        {
            return None;
        }
        let safety_factor = match self.yield_strength_pa {
            Some(yield_pa) if yield_pa.is_finite() && yield_pa > 0.0 && von_mises_pa > 0.0 => {
                Some(yield_pa / von_mises_pa)
            }
            _ => None,
        };
        Some(ElementProbe {
            element_index,
            element_id,
            element_kind: "Tet4",
            node_indices,
            centroid_m,
            field,
            field_label: field.label(),
            unit: field.unit(),
            field_value_si,
            field_value_display: field.to_display(field_value_si),
            von_mises_pa,
            max_principal_pa,
            min_principal_pa,
            safety_factor,
            run_id: self.run_id.clone(),
        })
    }

    /// Nearest mesh node to a model-space point, within `max_distance_m`
    /// (finite, non-negative). Returns the probe and the distance in metres.
    pub fn nearest_node_probe(
        &self,
        point_m: [f64; 3],
        max_distance_m: f64,
    ) -> Option<(NodeProbe, f64)> {
        if point_m.iter().any(|v| !v.is_finite())
            || !max_distance_m.is_finite()
            || max_distance_m < 0.0
        {
            return None;
        }
        let mut best: Option<(usize, f64)> = None;
        for (i, p) in self.nodes_m.iter().enumerate() {
            if p.iter().any(|v| !v.is_finite()) {
                continue;
            }
            let d = ((p[0] - point_m[0]).powi(2)
                + (p[1] - point_m[1]).powi(2)
                + (p[2] - point_m[2]).powi(2))
            .sqrt();
            if d <= max_distance_m && best.is_none_or(|(_, bd)| d < bd) {
                best = Some((i, d));
            }
        }
        let (index, distance) = best?;
        Some((self.node_probe(index)?, distance))
    }

    /// Field-correctness invariants of the display data itself (plan 12H
    /// §11.2), independent of where it came from: array lengths agree with
    /// the mesh, every value is finite, element/surface indices are in
    /// range, each field's min/max match its element values (displacement
    /// min/max match the nodal magnitudes its element means derive from),
    /// nodal magnitudes match the displacement vectors, headline values
    /// match the fields, and the FoS field matches `yield / von_mises`
    /// capped at [`FOS_DISPLAY_CAP`]. `from_parts` runs this on the data it
    /// built; hand-built or tampered data is refused by name instead of
    /// drawing a plausible-looking but incorrect contour.
    pub fn validate(&self) -> Result<(), String> {
        let bad = |reason: String| format!("bracket_display_data_invalid: {reason}");
        let n_nodes = self.nodes_m.len();
        let n_elements = self.elements.len();
        if n_nodes == 0 || n_elements == 0 {
            return Err(bad(format!(
                "mesh is empty (nodes={n_nodes}, elements={n_elements})"
            )));
        }
        if self.nodal_displacements_m.len() != n_nodes {
            return Err(bad(format!(
                "nodal displacement count {} does not match node count {n_nodes}",
                self.nodal_displacements_m.len()
            )));
        }
        if self.nodal_displacement_magnitudes_m.len() != n_nodes {
            return Err(bad(format!(
                "nodal displacement magnitude count {} does not match node count {n_nodes}",
                self.nodal_displacement_magnitudes_m.len()
            )));
        }
        if self.element_ids.len() != n_elements {
            return Err(bad(format!(
                "element id count {} does not match element count {n_elements}",
                self.element_ids.len()
            )));
        }
        for (i, node) in self.nodes_m.iter().enumerate() {
            if node.iter().any(|v| !v.is_finite()) {
                return Err(bad(format!("node {i} has a non-finite coordinate: {node:?}")));
            }
            let u = self.nodal_displacements_m[i];
            if u.iter().any(|v| !v.is_finite()) {
                return Err(bad(format!("node {i} has a non-finite displacement: {u:?}")));
            }
            let mag = self.nodal_displacement_magnitudes_m[i];
            let expected = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
            if !mag.is_finite() || !rel_close(mag, expected, 1.0e-9, 1.0e-15) {
                return Err(bad(format!(
                    "node {i} displacement magnitude {mag:e} m does not match its displacement vector ({expected:e} m)"
                )));
            }
        }
        for (i, element) in self.elements.iter().enumerate() {
            for &n in element {
                if n >= n_nodes {
                    return Err(bad(format!(
                        "element {i} references node {n} outside 0..{n_nodes}"
                    )));
                }
            }
        }
        for (i, tri) in self.surface_triangles.iter().enumerate() {
            if tri.element_index >= n_elements {
                return Err(bad(format!(
                    "surface triangle {i} references element {} outside 0..{n_elements}",
                    tri.element_index
                )));
            }
            for &n in &tri.nodes {
                if n >= n_nodes {
                    return Err(bad(format!(
                        "surface triangle {i} references node {n} outside 0..{n_nodes}"
                    )));
                }
            }
        }
        if self.surface_triangles.is_empty() {
            return Err(bad("volume mesh has no boundary triangles".to_string()));
        }
        for kind in FieldKind::ALL {
            let field = self.field(kind);
            if field.kind != kind {
                return Err(bad(format!(
                    "field slot {} holds {:?}, not {kind:?}",
                    kind.index(),
                    field.kind
                )));
            }
            if field.element_values.len() != n_elements {
                return Err(bad(format!(
                    "field '{}' has {} element values for {n_elements} elements",
                    kind.label(),
                    field.element_values.len()
                )));
            }
            if !field.min_si.is_finite() || !field.max_si.is_finite() || field.min_si > field.max_si
            {
                return Err(bad(format!(
                    "field '{}' has invalid min/max {} .. {}",
                    kind.label(),
                    field.min_si,
                    field.max_si
                )));
            }
            for (i, &v) in field.element_values.iter().enumerate() {
                if !v.is_finite() {
                    return Err(bad(format!(
                        "field '{}' element {i} value is non-finite ({v})",
                        kind.label()
                    )));
                }
            }
            // Min/max must be the extremes of the values they legend.
            // Displacement is the one documented exception: its legend
            // extremes are nodal, its element values are nodal means, so
            // check the nodal extremes and that every mean lies inside.
            let (lo, hi) = if kind == FieldKind::DisplacementMagnitude {
                self.nodal_displacement_magnitudes_m
                    .iter()
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &v| {
                        (lo.min(v), hi.max(v))
                    })
            } else {
                field
                    .element_values
                    .iter()
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &v| {
                        (lo.min(v), hi.max(v))
                    })
            };
            if !rel_close(field.min_si, lo, 1.0e-12, 1.0e-15)
                || !rel_close(field.max_si, hi, 1.0e-12, 1.0e-15)
            {
                return Err(bad(format!(
                    "field '{}' legend min/max {} .. {} do not match its values {} .. {}",
                    kind.label(),
                    field.min_si,
                    field.max_si,
                    lo,
                    hi
                )));
            }
            if kind == FieldKind::DisplacementMagnitude {
                for (i, &v) in field.element_values.iter().enumerate() {
                    if v < field.min_si || v > field.max_si {
                        return Err(bad(format!(
                            "field '{}' element {i} mean {v:e} m lies outside the nodal range {} .. {} m",
                            kind.label(),
                            field.min_si,
                            field.max_si
                        )));
                    }
                }
            }
        }
        // Headlines must be the fields they summarise.
        let disp = self.field(FieldKind::DisplacementMagnitude);
        if !rel_close(self.max_displacement_m, disp.max_si, 1.0e-12, 1.0e-15) {
            return Err(bad(format!(
                "max displacement {:e} m does not match the displacement field max {:e} m",
                self.max_displacement_m, disp.max_si
            )));
        }
        let vm = self.field(FieldKind::VonMises);
        if !rel_close(self.max_von_mises_pa, vm.max_si, 1.0e-12, 1.0e-9) {
            return Err(bad(format!(
                "max von Mises {:e} Pa does not match the von Mises field max {:e} Pa",
                self.max_von_mises_pa, vm.max_si
            )));
        }
        if vm.element_values.iter().any(|&v| v < 0.0) {
            return Err(bad("von Mises field has a negative element value".to_string()));
        }
        let p1 = self.field(FieldKind::MaxPrincipal);
        let p3 = self.field(FieldKind::MinPrincipal);
        if !rel_close(self.max_principal_pa, p1.max_si, 1.0e-12, 1.0e-9)
            || !rel_close(self.min_principal_pa, p3.min_si, 1.0e-12, 1.0e-9)
        {
            return Err(bad(format!(
                "principal headlines {} .. {} Pa do not match the principal fields {} .. {} Pa",
                self.min_principal_pa, self.max_principal_pa, p3.min_si, p1.max_si
            )));
        }
        // The FoS field must be backed by a yield strength and match it.
        let yield_pa = match self.yield_strength_pa {
            Some(y) if y.is_finite() && y > 0.0 => y,
            other => {
                return Err(bad(format!(
                    "factor-of-safety field is not backed by a finite positive yield strength (got {other:?}); refusing to display an underived FoS field"
                )))
            }
        };
        let fos = self.field(FieldKind::FactorOfSafety);
        let mut capped = 0_usize;
        for (i, (&value, &vm_pa)) in fos
            .element_values
            .iter()
            .zip(vm.element_values.iter())
            .enumerate()
        {
            let expected = fos_display_value(yield_pa, vm_pa);
            if !rel_close(value, expected, 1.0e-12, 1.0e-15) {
                return Err(bad(format!(
                    "factor-of-safety element {i} value {value} does not match yield/von_mises capped at {FOS_DISPLAY_CAP} ({expected})"
                )));
            }
            if vm_pa <= 0.0 || yield_pa / vm_pa >= FOS_DISPLAY_CAP {
                capped += 1;
            }
        }
        if capped != self.fos_capped_elements {
            return Err(bad(format!(
                "fos_capped_elements is {} but {capped} elements are at/above the display cap",
                self.fos_capped_elements
            )));
        }
        if let Some(sf) = self.safety_factor {
            if !sf.is_finite() || sf <= 0.0 {
                return Err(bad(format!("invalid minimum factor of safety {sf}")));
            }
            // The stored minimum is the uncapped field minimum whenever any
            // element is below the cap; if every element is capped the
            // stored minimum is at/above the cap.
            if fos.min_si < FOS_DISPLAY_CAP
                && !rel_close(sf, fos.min_si, 1.0e-9, 1.0e-12)
            {
                return Err(bad(format!(
                    "minimum factor of safety {sf} does not match the FoS field minimum {}",
                    fos.min_si
                )));
            }
            if fos.min_si >= FOS_DISPLAY_CAP && sf < FOS_DISPLAY_CAP {
                return Err(bad(format!(
                    "minimum factor of safety {sf} is below the display cap but every FoS element displays at the cap"
                )));
            }
        }
        if self.bbox_min.iter().chain(&self.bbox_max).any(|v| !v.is_finite())
            || (0..3).any(|k| self.bbox_min[k] > self.bbox_max[k])
        {
            return Err(bad(format!(
                "bounding box {:?} .. {:?} is invalid",
                self.bbox_min, self.bbox_max
            )));
        }
        let diag = (0..3)
            .map(|k| (self.bbox_max[k] - self.bbox_min[k]).powi(2))
            .sum::<f64>()
            .sqrt();
        if !self.bbox_diagonal_m.is_finite()
            || self.bbox_diagonal_m <= 0.0
            || !rel_close(self.bbox_diagonal_m, diag, 1.0e-9, 1.0e-15)
        {
            return Err(bad(format!(
                "bounding-box diagonal {} m does not match the bounding box ({diag} m)",
                self.bbox_diagonal_m
            )));
        }
        if !self.auto_deformation_scale.is_finite() || self.auto_deformation_scale < 0.0 {
            return Err(bad(format!(
                "auto deformation scale {} is invalid",
                self.auto_deformation_scale
            )));
        }
        Ok(())
    }

    /// Builds validated display data. Every length, id, finite check and
    /// stored headline must match the results file and the analysis record;
    /// any mismatch is a named `bracket_view_results_invalid` error.
    pub fn from_parts(
        document_path: &Path,
        document_name: &str,
        results_path: &Path,
        results: &WorkflowResults,
        record: &AnalysisRecord,
    ) -> Result<Self, BracketViewError> {
        let rpath = results_path.display().to_string();
        let bad = |reason: String| BracketViewError::ResultsInvalid {
            path: rpath.clone(),
            reason,
        };
        if results.schema_version != blackbird_structures::WORKFLOW_RESULTS_SCHEMA {
            return Err(bad(format!(
                "unsupported schema '{}' (expected '{}')",
                results.schema_version,
                blackbird_structures::WORKFLOW_RESULTS_SCHEMA
            )));
        }
        let mesh = &results.scene.mesh;
        let n_nodes = mesh.nodes.len();
        let n_elements = mesh.elements.len();
        if n_nodes == 0 || n_elements == 0 {
            return Err(bad(format!(
                "mesh is empty (nodes={n_nodes}, elements={n_elements})"
            )));
        }
        if record.node_count != n_nodes || record.element_count != n_elements {
            return Err(bad(format!(
                "analysis record has {} nodes / {} elements but the results mesh has {n_nodes} / {n_elements}",
                record.node_count, record.element_count
            )));
        }
        if record.material != results.scene.material {
            return Err(bad(format!(
                "analysis record material '{}' does not match results material '{}'",
                record.material, results.scene.material
            )));
        }
        if record.results_hash != results.run.receipt.results_hash {
            return Err(bad(format!(
                "analysis record results hash '{}' does not match results receipt '{}'",
                record.results_hash, results.run.receipt.results_hash
            )));
        }
        let nodal = &results.run.results.nodal_displacements_m;
        if nodal.len() != n_nodes {
            return Err(bad(format!(
                "nodal displacement count {} does not match node count {n_nodes}",
                nodal.len()
            )));
        }
        let stresses = &results.run.results.element_stresses;
        if stresses.len() != n_elements {
            return Err(bad(format!(
                "element stress count {} does not match element count {n_elements}",
                stresses.len()
            )));
        }

        // Nodes and displacement vectors: finite, real values.
        let mut bbox_min = [f64::INFINITY; 3];
        let mut bbox_max = [f64::NEG_INFINITY; 3];
        let mut nodal_mags = Vec::with_capacity(n_nodes);
        let mut max_disp = 0.0_f64;
        for (i, node) in mesh.nodes.iter().enumerate() {
            if node.iter().any(|v| !v.is_finite()) {
                return Err(bad(format!("node {i} has a non-finite coordinate: {node:?}")));
            }
            for k in 0..3 {
                bbox_min[k] = bbox_min[k].min(node[k]);
                bbox_max[k] = bbox_max[k].max(node[k]);
            }
            let u = nodal[i];
            if u.iter().any(|v| !v.is_finite()) {
                return Err(bad(format!("node {i} has a non-finite displacement: {u:?}")));
            }
            let mag = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
            nodal_mags.push(mag);
            if mag > max_disp {
                max_disp = mag;
            }
        }
        if !rel_close(max_disp, results.run.results.max_displacement_m, 1.0e-9, 1.0e-12) {
            return Err(bad(format!(
                "computed max displacement {max_disp:e} m does not match solver headline {:e} m",
                results.run.results.max_displacement_m
            )));
        }
        if !rel_close(max_disp, record.max_displacement_m, 1.0e-9, 1.0e-12) {
            return Err(bad(format!(
                "computed max displacement {max_disp:e} m does not match analysis record {:e} m",
                record.max_displacement_m
            )));
        }

        // Elements: Tet4 with four valid node indices, matching stress entry.
        let mut elements = Vec::with_capacity(n_elements);
        let mut element_ids = Vec::with_capacity(n_elements);
        for (i, element) in mesh.elements.iter().enumerate() {
            if element.kind != ElementKind::Tet4 || element.nodes.len() != 4 {
                return Err(bad(format!(
                    "element {i} is {:?} with {} nodes; the exact volume mesh must be Tet4",
                    element.kind,
                    element.nodes.len()
                )));
            }
            for &n in &element.nodes {
                if n >= n_nodes {
                    return Err(bad(format!(
                        "element {i} references node {n} outside 0..{n_nodes}"
                    )));
                }
            }
            if stresses[i].element_id != element.id {
                return Err(bad(format!(
                    "element stress entry {i} is for element {} but mesh element is {}",
                    stresses[i].element_id, element.id
                )));
            }
            elements.push([
                element.nodes[0],
                element.nodes[1],
                element.nodes[2],
                element.nodes[3],
            ]);
            element_ids.push(element.id);
        }

        // Stress values, with principal stresses derived from the real solver
        // stress tensor and checked against the solver's stored principal values.
        let mut vm_values = Vec::with_capacity(n_elements);
        let mut max_principal_values = Vec::with_capacity(n_elements);
        let mut min_principal_values = Vec::with_capacity(n_elements);
        let mut max_vm = 0.0_f64;
        let mut max_principal = f64::NEG_INFINITY;
        let mut min_principal = f64::INFINITY;
        for (i, stress) in stresses.iter().enumerate() {
            let vm = stress.von_mises_pa;
            if !vm.is_finite() || vm < 0.0 {
                return Err(bad(format!(
                    "element {i} has invalid von Mises stress {vm} Pa"
                )));
            }
            if stress.voigt_stress_pa.iter().any(|v| !v.is_finite()) {
                return Err(bad(format!(
                    "element {i} has a non-finite stress tensor {:?}",
                    stress.voigt_stress_pa
                )));
            }
            let derived = principal_stresses_pa(stress.voigt_stress_pa);
            if derived.iter().any(|v| !v.is_finite()) {
                return Err(bad(format!(
                    "element {i} principal stresses are non-finite: {derived:?}"
                )));
            }
            let stored = stress.principal_stresses_pa;
            for k in 0..3 {
                if !stored[k].is_finite() {
                    return Err(bad(format!(
                        "element {i} stored principal stress {k} is non-finite"
                    )));
                }
                let scale = derived[k].abs().max(stored[k].abs()).max(1.0);
                if (derived[k] - stored[k]).abs() > 1.0e-5 * scale {
                    return Err(bad(format!(
                        "element {i} stored principal[{k}]={} Pa differs from tensor-derived {} Pa",
                        stored[k], derived[k]
                    )));
                }
            }
            vm_values.push(vm);
            max_principal_values.push(derived[0]);
            min_principal_values.push(derived[2]);
            max_vm = max_vm.max(vm);
            max_principal = max_principal.max(derived[0]);
            min_principal = min_principal.min(derived[2]);
        }
        if !rel_close(max_vm, results.run.results.max_von_mises_pa, 1.0e-9, 1.0e-6) {
            return Err(bad(format!(
                "computed max von Mises {max_vm:e} Pa does not match solver headline {:e} Pa",
                results.run.results.max_von_mises_pa
            )));
        }
        if !rel_close(max_vm, record.max_von_mises_pa, 1.0e-9, 1.0e-6) {
            return Err(bad(format!(
                "computed max von Mises {max_vm:e} Pa does not match analysis record {:e} Pa",
                record.max_von_mises_pa
            )));
        }
        if !max_vm.is_finite() || max_vm <= 0.0 {
            return Err(bad(format!(
                "solver returned no positive von Mises stress (max {max_vm:e} Pa); nothing to display"
            )));
        }

        // Factor of safety: the per-element field is derived from the saved
        // failure report, which assesses every element under the von Mises
        // yield criterion against the material's `strength.yield_pa`
        // allowable (the results loader pins exactly that; re-checked here
        // because `from_parts` can be handed unloaded data). Every row must
        // agree with the mesh element, the von Mises field and the stored
        // safety factor before any FoS value is derived.
        if results.failure.criterion != FailureCriterion::VonMisesYield {
            return Err(bad(format!(
                "failure criterion '{}' is not 'von_mises_yield'; no factor-of-safety field can be derived from it",
                results.failure.criterion.as_str()
            )));
        }
        if results.failure.elements.len() != n_elements {
            return Err(bad(format!(
                "failure assessment count {} does not match element count {n_elements}; no per-element factor of safety is available",
                results.failure.elements.len()
            )));
        }
        let mut yield_strength_pa: Option<f64> = None;
        for (i, assessment) in results.failure.elements.iter().enumerate() {
            if assessment.element_id != element_ids[i] {
                return Err(bad(format!(
                    "failure assessment {i} is for element {} but mesh element is {}",
                    assessment.element_id, element_ids[i]
                )));
            }
            if assessment.criterion != FailureCriterion::VonMisesYield {
                return Err(bad(format!(
                    "failure assessment {i} criterion '{}' is not 'von_mises_yield'",
                    assessment.criterion.as_str()
                )));
            }
            if assessment.allowables.len() != 1 {
                return Err(bad(format!(
                    "failure assessment {i} has {} allowables, not the single strength.yield_pa allowable",
                    assessment.allowables.len()
                )));
            }
            let allowable = &assessment.allowables[0];
            if allowable.property != "strength.yield_pa" {
                return Err(bad(format!(
                    "failure allowable property for element {i} is '{}', not 'strength.yield_pa'; yield strength is unavailable",
                    allowable.property
                )));
            }
            if allowable.material != results.scene.material {
                return Err(bad(format!(
                    "failure allowable material for element {i} is '{}', not the results material '{}'",
                    allowable.material, results.scene.material
                )));
            }
            if !allowable.value_pa.is_finite() || allowable.value_pa <= 0.0 {
                return Err(bad(format!(
                    "failure allowable yield strength for element {i} is {} Pa, not finite and positive",
                    allowable.value_pa
                )));
            }
            match yield_strength_pa {
                Some(y) if y != allowable.value_pa => {
                    return Err(bad(format!(
                        "failure allowable yield strength for element {i} is {} Pa, not the {y} Pa recorded for the other elements",
                        allowable.value_pa
                    )));
                }
                _ => yield_strength_pa = Some(allowable.value_pa),
            }
            if !rel_close(
                assessment.governing_stress_pa,
                vm_values[i],
                1.0e-9,
                1.0e-6,
            ) {
                return Err(bad(format!(
                    "failure governing stress for element {i} is {:e} Pa, not its von Mises stress {:e} Pa",
                    assessment.governing_stress_pa, vm_values[i]
                )));
            }
            let expected_utilisation = vm_values[i] / allowable.value_pa;
            if !assessment.utilisation.is_finite()
                || !rel_close(assessment.utilisation, expected_utilisation, 1.0e-9, 1.0e-15)
            {
                return Err(bad(format!(
                    "failure utilisation for element {i} is {}, not von_mises/yield ({expected_utilisation})",
                    assessment.utilisation
                )));
            }
            match assessment.safety_factor {
                Some(sf) => {
                    if vm_values[i] <= 0.0
                        || !sf.is_finite()
                        || !rel_close(sf, allowable.value_pa / vm_values[i], 1.0e-9, 1.0e-15)
                    {
                        return Err(bad(format!(
                            "failure safety factor for element {i} is {sf}, not yield/von_mises"
                        )));
                    }
                }
                None => {
                    if vm_values[i] > 0.0 {
                        return Err(bad(format!(
                            "failure safety factor for element {i} is missing although its von Mises stress is {:e} Pa",
                            vm_values[i]
                        )));
                    }
                }
            }
        }
        let yield_strength_pa = yield_strength_pa.ok_or_else(|| {
            bad("no yield strength allowable in the failure report; factor-of-safety field unavailable".to_string())
        })?;
        // Headline factor of safety: shown from the stored analysis record
        // and checked against the failure assessment saved with the same run.
        match (record.min_safety_factor_yield, results.failure.min_safety_factor) {
            (Some(a), Some(b)) => {
                if !a.is_finite() || a <= 0.0 || !b.is_finite() || b <= 0.0 {
                    return Err(bad(format!(
                        "invalid factor of safety (record {a}, failure {b})"
                    )));
                }
                if !rel_close(a, b, 1.0e-6, 1.0e-9) {
                    return Err(bad(format!(
                        "analysis record factor of safety {a} does not match failure assessment {b}"
                    )));
                }
            }
            (None, None) => {}
            (a, b) => {
                return Err(bad(format!(
                    "factor of safety presence differs (record {a:?}, failure {b:?})"
                )));
            }
        }

        // Displacement element values: mean of the real nodal magnitudes.
        let mut disp_element_values = Vec::with_capacity(n_elements);
        let mut disp_min = f64::INFINITY;
        let mut disp_max = f64::NEG_INFINITY;
        for &m in &nodal_mags {
            disp_min = disp_min.min(m);
            disp_max = disp_max.max(m);
        }
        for nodes in &elements {
            let mean = nodes.iter().map(|&n| nodal_mags[n]).sum::<f64>() / 4.0;
            disp_element_values.push(mean);
        }

        let stress_range = |values: &[f64]| -> (f64, f64) {
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            for &v in values {
                lo = lo.min(v);
                hi = hi.max(v);
            }
            (lo, hi)
        };
        let (vm_min, vm_max) = stress_range(&vm_values);
        let (p1_min, p1_max) = stress_range(&max_principal_values);
        let (p3_min, p3_max) = stress_range(&min_principal_values);
        // FoS element values: yield / von_mises, display-capped; a
        // zero-stress element (infinite FoS) displays at the cap and is
        // counted so the legend/probe can label it capped.
        let fos_values: Vec<f64> = vm_values
            .iter()
            .map(|&vm| fos_display_value(yield_strength_pa, vm))
            .collect();
        let fos_capped_elements = vm_values
            .iter()
            .filter(|&&vm| vm <= 0.0 || yield_strength_pa / vm >= FOS_DISPLAY_CAP)
            .count();
        let (fos_min, fos_max) = stress_range(&fos_values);
        let quality_values: Vec<f64> = elements
            .iter()
            .map(|nodes| {
                let pts = [
                    mesh.nodes[nodes[0]],
                    mesh.nodes[nodes[1]],
                    mesh.nodes[nodes[2]],
                    mesh.nodes[nodes[3]],
                ];
                blackbird_structures::element::tet4_jacobian_condition(pts).unwrap_or(f64::NAN)
            })
            .collect();
        let (qual_min, qual_max) = {
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            for &v in &quality_values {
                if v.is_finite() {
                    lo = lo.min(v);
                    hi = hi.max(v);
                }
            }
            if lo.is_finite() && hi.is_finite() {
                (lo, hi)
            } else {
                (0.0, 0.0)
            }
        };

        let fields = [
            BracketField {
                kind: FieldKind::DisplacementMagnitude,
                min_si: disp_min,
                max_si: disp_max,
                element_values: disp_element_values,
            },
            BracketField {
                kind: FieldKind::VonMises,
                min_si: vm_min,
                max_si: vm_max,
                element_values: vm_values,
            },
            BracketField {
                kind: FieldKind::MaxPrincipal,
                min_si: p1_min,
                max_si: p1_max,
                element_values: max_principal_values,
            },
            BracketField {
                kind: FieldKind::MinPrincipal,
                min_si: p3_min,
                max_si: p3_max,
                element_values: min_principal_values,
            },
            BracketField {
                kind: FieldKind::FactorOfSafety,
                min_si: fos_min,
                max_si: fos_max,
                element_values: fos_values,
            },
            BracketField {
                kind: FieldKind::MeshQuality,
                min_si: qual_min,
                max_si: qual_max,
                element_values: quality_values,
            },
        ];

        let surface_triangles = extract_surface_triangles(&elements);
        if surface_triangles.is_empty() {
            return Err(bad("volume mesh has no boundary triangles".to_string()));
        }

        let diag_vec = [
            bbox_max[0] - bbox_min[0],
            bbox_max[1] - bbox_min[1],
            bbox_max[2] - bbox_min[2],
        ];
        let diagonal = (diag_vec[0] * diag_vec[0]
            + diag_vec[1] * diag_vec[1]
            + diag_vec[2] * diag_vec[2])
            .sqrt();
        if !diagonal.is_finite() || diagonal <= 0.0 {
            return Err(bad("mesh bounding box is degenerate".to_string()));
        }
        // Auto deformation: the largest displacement moves 8 % of the bbox diagonal.
        // max_disp is the maximum of finite non-negative magnitudes and a
        // positive max_vm guarantees a non-zero solve; this only guards a
        // theoretical zero that from_parts would otherwise reject.
        let auto_scale = 0.08 * diagonal / max_disp.max(f64::MIN_POSITIVE);

        let _ = document_path;
        let data = Self {
            document_name: document_name.to_string(),
            material: record.material.clone(),
            safety_factor: record.min_safety_factor_yield,
            yield_strength_pa: Some(yield_strength_pa),
            fos_capped_elements,
            solver: record.solver.clone(),
            run_id: record.run_id.clone(),
            results_hash: record.results_hash.clone(),
            mesh_size_m: record.mesh_size_m,
            record: record.clone(),
            nodes_m: mesh.nodes.clone(),
            nodal_displacements_m: nodal.clone(),
            nodal_displacement_magnitudes_m: nodal_mags,
            elements,
            element_ids,
            surface_triangles,
            fields,
            bbox_min,
            bbox_max,
            bbox_diagonal_m: diagonal,
            auto_deformation_scale: auto_scale,
            max_displacement_m: max_disp,
            max_von_mises_pa: max_vm,
            max_principal_pa: max_principal,
            min_principal_pa: min_principal,
        };
        // §11.2: the built display data must satisfy its own invariants
        // before anything is drawn from it.
        data.validate().map_err(bad)?;
        Ok(data)
    }

    pub fn readout(&self, field: FieldKind) -> DisplayedReadout {
        let f = self.field(field);
        DisplayedReadout {
            schema: BRACKET_VIEW_SCHEMA,
            field,
            field_label: field.label(),
            unit: field.unit(),
            legend_min_display: f.min_display(),
            legend_max_display: f.max_display(),
            legend_mid_display: f.mid_display(),
            legend_min_si: f.min_si,
            legend_max_si: f.max_si,
            max_displacement_m: self.max_displacement_m,
            max_von_mises_pa: self.max_von_mises_pa,
            max_principal_pa: self.max_principal_pa,
            min_principal_pa: self.min_principal_pa,
            principal_max_abs_pa: self.max_principal_pa.abs().max(self.min_principal_pa.abs()),
            min_safety_factor: self.safety_factor,
            yield_strength_pa: self.yield_strength_pa,
            fos_capped_elements: self.fos_capped_elements,
            material: self.material.clone(),
            node_count: self.nodes_m.len(),
            element_count: self.elements.len(),
            solver: self.solver.clone(),
            run_id: self.run_id.clone(),
        }
    }
}

/// Boundary faces of the Tet4 volume: a triangular face shared by two
/// elements is interior and is left out. Real mesh connectivity only.
fn extract_surface_triangles(elements: &[[usize; 4]]) -> Vec<SurfaceTriangle> {
    use std::collections::BTreeMap;
    const TET_FACES: [[usize; 3]; 4] = [[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]];
    let mut faces: BTreeMap<[usize; 3], (usize, usize, [usize; 3])> = BTreeMap::new();
    for (ei, elem) in elements.iter().enumerate() {
        for f in TET_FACES {
            let tri = [elem[f[0]], elem[f[1]], elem[f[2]]];
            let mut key = tri;
            key.sort_unstable();
            let entry = faces.entry(key).or_insert((0, ei, tri));
            entry.0 += 1;
        }
    }
    faces
        .into_values()
        .filter(|(count, _, _)| *count == 1)
        .map(|(_, element_index, nodes)| SurfaceTriangle {
            element_index,
            nodes,
        })
        .collect()
}

fn format_number(value: f64) -> String {
    let a = value.abs();
    if a == 0.0 {
        "0.0000".to_string()
    } else if a < 1.0e-3 || a >= 1.0e5 {
        format!("{value:.4e}")
    } else {
        format!("{value:.4}")
    }
}

/// Formats a display-unit value with its field unit (for example `3.5854 MPa`;
/// factor of safety is unitless and prints as the bare number).
pub fn format_quantity(kind: FieldKind, display_value: f64) -> String {
    if matches!(kind, FieldKind::FactorOfSafety | FieldKind::MeshQuality) {
        format_number(display_value)
    } else {
        format!("{} {}", format_number(display_value), kind.unit())
    }
}

/// Real mesh-quality readout derived directly from `StructMesh::quality_report()`
/// (no synthetic or interpolated values).
#[derive(Debug, Clone, PartialEq)]
pub struct MeshQualityOverlaySummary {
    pub element_count: usize,
    pub inverted_count: usize,
    pub degenerate_count: usize,
    pub min_scaled_jacobian: Option<f64>,
    pub max_condition_number: Option<f64>,
    pub worst_element_id: Option<usize>,
    pub scaled_jacobian_histogram: [usize; 5],
    pub aspect_ratio_histogram: [usize; 5],
}

impl MeshQualityOverlaySummary {
    pub fn format_banner(&self) -> String {
        let sj = self
            .min_scaled_jacobian
            .map(|v| format!("{v:.3}"))
            .unwrap_or_else(|| "n/a".into());
        let cond = self
            .max_condition_number
            .map(|v| format!("{v:.2}"))
            .unwrap_or_else(|| "n/a".into());
        format!(
            "Quality: {} elems | inv {} deg {} | min SJ {sj} | max cond {cond} | worst {:?}",
            self.element_count,
            self.inverted_count,
            self.degenerate_count,
            self.worst_element_id
        )
    }
}

/// Builds a [`MeshQualityOverlaySummary`] straight from the solved scene mesh.
pub fn compute_mesh_quality_overlay(
    mesh: &blackbird_structures::StructMesh,
) -> MeshQualityOverlaySummary {
    let q = mesh.quality_report();
    let min_scaled_jacobian = [
        q.hex8_scaled_jacobian_min,
        q.tet10_scaled_jacobian_min,
        q.quad4_scaled_jacobian_min,
    ]
    .into_iter()
    .flatten()
    .reduce(f64::min);
    let worst_element_id = q
        .worst_condition_element_id
        .or(q.worst_tet10_scaled_jacobian_element_id)
        .or(q.worst_hex8_scaled_jacobian_element_id)
        .or(q.worst_tet_id);
    MeshQualityOverlaySummary {
        element_count: q.element_count,
        inverted_count: q.inverted_count,
        degenerate_count: q.degenerate_count,
        min_scaled_jacobian,
        max_condition_number: q.jacobian_condition_max,
        worst_element_id,
        scaled_jacobian_histogram: q.scaled_jacobian_histogram,
        aspect_ratio_histogram: q.aspect_ratio_histogram,
    }
}

/// Formats a side-by-side comparison diff between two real `WorkflowResults`
/// files using the shared `postprocess::compare_results_summary` helper.
pub fn format_results_compare_summary(
    baseline: &WorkflowResults,
    candidate: &WorkflowResults,
) -> String {
    let diff = blackbird_structures::postprocess::compare_results_summary(
        &baseline.run.receipt.run_id,
        &baseline.run.results,
        &candidate.run.receipt.run_id,
        &candidate.run.results,
    );
    serde_json::to_string_pretty(&diff).unwrap_or_else(|e| format!("comparison error: {e}"))
}

/// Candidate locations for a stored `results_path`, in order.
///
/// The stored path is written relative to the launch cwd / repo root
/// (e.g. `target/structural/l_bracket/jobs/1/results.json`), while the
/// document itself lives in a subdir (e.g.
/// `examples/structural/l_bracket/saved_bracket.bbdoc.json`), so joining
/// the stored path onto the document directory alone mangles it. Try, in
/// order: as-is relative to cwd, beside the document, then relative to
/// each ancestor of the document directory (document inside the repo,
/// launched from elsewhere). Callers still gate restore on
/// run_id + results_hash, so a wrong candidate cannot fake CURRENT.
pub(crate) fn results_path_candidates(doc_path: &Path, results_path: &str) -> Vec<PathBuf> {
    let p = PathBuf::from(results_path);
    if p.is_absolute() {
        return vec![p];
    }
    let mut candidates = vec![p.clone()];
    if let Some(doc_dir) = doc_path.parent().filter(|d| !d.as_os_str().is_empty()) {
        for ancestor in doc_dir.ancestors() {
            let candidate = ancestor.join(&p);
            if !candidates.contains(&candidate) {
                candidates.push(candidate);
            }
        }
    }
    candidates
}

fn resolve_results_path(doc_path: &Path, results_path: &str) -> PathBuf {
    let candidates = results_path_candidates(doc_path, results_path);
    candidates
        .iter()
        .find(|candidate| candidate.is_file())
        .cloned()
        .unwrap_or_else(|| candidates.into_iter().next().unwrap_or_default())
}

fn read_document(path: &Path) -> Result<CadDocument, BracketViewError> {
    let path_text = path.display().to_string();
    let text = std::fs::read_to_string(path).map_err(|e| BracketViewError::DocumentIo {
        path: path_text.clone(),
        message: e.to_string(),
    })?;
    CadDocument::load_json(&text).map_err(|e| BracketViewError::DocumentInvalid {
        path: path_text,
        message: e.to_string(),
    })
}

fn load_display_data(path: &Path) -> Result<BracketDisplayData, BracketViewError> {
    let path_text = path.display().to_string();
    let doc = read_document(path)?;
    let eng = doc
        .engineering
        .as_ref()
        .ok_or_else(|| BracketViewError::NoEngineering {
            path: path_text.clone(),
        })?;
    let record = eng
        .last_analysis
        .as_ref()
        .ok_or_else(|| BracketViewError::NoAnalysis {
            path: path_text.clone(),
        })?;
    let results_path_text = record
        .results_path
        .as_ref()
        .ok_or_else(|| BracketViewError::ResultsPathMissing {
            path: path_text.clone(),
        })?;
    let results_path = resolve_results_path(path, results_path_text);
    let results = WorkflowResults::load(&results_path).map_err(|e| match e {
        blackbird_structures::WorkflowError::Io { source, .. } => {
            BracketViewError::ResultsIo {
                path: results_path.display().to_string(),
                message: source.to_string(),
            }
        }
        other => BracketViewError::ResultsInvalid {
            path: results_path.display().to_string(),
            reason: other.to_string(),
        },
    })?;
    BracketDisplayData::from_parts(path, &doc.name, &results_path, &results, record)
}

fn write_text_atomic(path: &Path, text: &str) -> Result<(), BracketViewError> {
    let path_text = path.display().to_string();
    if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
        std::fs::create_dir_all(parent).map_err(|e| BracketViewError::SaveFailed {
            path: path_text.clone(),
            message: e.to_string(),
        })?;
    }
    let tmp = path.with_extension("json.tmp");
    std::fs::write(&tmp, text).map_err(|e| BracketViewError::SaveFailed {
        path: path_text.clone(),
        message: format!("writing temporary file: {e}"),
    })?;
    if let Err(e) = std::fs::rename(&tmp, path) {
        let _ = std::fs::remove_file(&tmp);
        return Err(BracketViewError::SaveFailed {
            path: path_text,
            message: e.to_string(),
        });
    }
    Ok(())
}

fn pick_part(doc: &CadDocument, path: &Path) -> Result<String, BracketViewError> {
    doc.active_part
        .clone()
        .or_else(|| doc.parts.first().map(|p| p.id.clone()))
        .ok_or_else(|| BracketViewError::NoPart {
            path: path.display().to_string(),
        })
}

/// Runs the verified workflow on a saved document and returns the validated
/// display data. The document file is replaced only after the whole workflow,
/// the results load and the display validation succeeded.
fn refresh_job(
    path: &Path,
    kernel: &dyn GeometryKernel,
    materials_dir: Option<&Path>,
    cancel: &CancelToken,
) -> Result<BracketDisplayData, BracketViewError> {
    let path_text = path.display().to_string();
    let mut doc = read_document(path)?;
    if doc.engineering.is_none() {
        return Err(BracketViewError::NoEngineering { path: path_text });
    }
    let part = pick_part(&doc, path)?;
    let stem = path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("document");
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    // Reuse the folder the stored results already live in (the build path
    // writes `<project>/workflow/results.json`, for example), so a refresh
    // updates those files instead of creating a second results folder.
    let existing_parent = doc
        .engineering
        .as_ref()
        .and_then(|e| e.last_analysis.as_ref())
        .and_then(|r| r.results_path.as_deref())
        .map(|p| resolve_results_path(path, p))
        .and_then(|p| p.parent().map(Path::to_path_buf))
        .filter(|p| !p.as_os_str().is_empty());
    let out_dir = existing_parent.unwrap_or_else(|| parent.join(format!("{stem}_workflow")));
    let report = run_structural_workflow(&mut doc, &part, kernel, &out_dir, materials_dir, cancel)
        .map_err(|e| BracketViewError::SolveFailed {
            message: e.to_string(),
        })?;
    let results = WorkflowResults::load(&report.results_path).map_err(|e| {
        BracketViewError::ResultsInvalid {
            path: report.results_path.display().to_string(),
            reason: e.to_string(),
        }
    })?;
    let eng = doc
        .engineering
        .as_ref()
        .ok_or_else(|| BracketViewError::NoEngineering {
            path: path.display().to_string(),
        })?;
    let record = eng
        .last_analysis
        .as_ref()
        .ok_or_else(|| BracketViewError::NoAnalysis {
            path: path.display().to_string(),
        })?;
    let data = BracketDisplayData::from_parts(path, &doc.name, &report.results_path, &results, record)?;
    let json = doc.save_json().map_err(|e| BracketViewError::SaveFailed {
        path: path.display().to_string(),
        message: e.to_string(),
    })?;
    write_text_atomic(path, &json)?;
    Ok(data)
}

/// Builds the standard bracket document in `dir` and runs the verified
/// workflow. On success `dir/bracket.json` is the saved model with its
/// analysis record.
fn build_job(
    dir: &Path,
    kernel: &dyn GeometryKernel,
    materials_dir: Option<&Path>,
    cancel: &CancelToken,
) -> Result<(PathBuf, BracketDisplayData), BracketViewError> {
    std::fs::create_dir_all(dir).map_err(|e| BracketViewError::SaveFailed {
        path: dir.display().to_string(),
        message: e.to_string(),
    })?;
    let model = build_bracket_document(kernel, &dir.join("cad"), cancel).map_err(|e| {
        BracketViewError::SolveFailed {
            message: e.to_string(),
        }
    })?;
    let mut doc = model.document;
    let part = model.part_id;
    let out_dir = dir.join("workflow");
    let report = run_structural_workflow(&mut doc, &part, kernel, &out_dir, materials_dir, cancel)
        .map_err(|e| BracketViewError::SolveFailed {
            message: e.to_string(),
        })?;
    let results = WorkflowResults::load(&report.results_path).map_err(|e| {
        BracketViewError::ResultsInvalid {
            path: report.results_path.display().to_string(),
            reason: e.to_string(),
        }
    })?;
    let eng = doc
        .engineering
        .as_ref()
        .ok_or_else(|| BracketViewError::NoEngineering {
            path: dir.display().to_string(),
        })?;
    let record = eng
        .last_analysis
        .as_ref()
        .ok_or_else(|| BracketViewError::NoAnalysis {
            path: dir.display().to_string(),
        })?;
    let doc_path = dir.join("bracket.json");
    let data =
        BracketDisplayData::from_parts(&doc_path, &doc.name, &report.results_path, &results, record)?;
    let json = doc.save_json().map_err(|e| BracketViewError::SaveFailed {
        path: doc_path.display().to_string(),
        message: e.to_string(),
    })?;
    write_text_atomic(&doc_path, &json)?;
    Ok((doc_path, data))
}

type WorkerResult = Result<(Option<PathBuf>, BracketDisplayData), BracketViewError>;

/// Identity of the data a cached buffer was derived from (plan 12H §11.4):
/// the run and its results hash, plus mesh sizes so a same-named reload
/// with a different mesh cannot hit a stale buffer.
#[derive(Debug, Clone, PartialEq, Eq)]
struct DataIdentity {
    run_id: String,
    results_hash: String,
    node_count: usize,
    element_count: usize,
}

impl DataIdentity {
    fn of(data: &BracketDisplayData) -> Self {
        Self {
            run_id: data.run_id.clone(),
            results_hash: data.results_hash.clone(),
            node_count: data.nodes_m.len(),
            element_count: data.elements.len(),
        }
    }
}

/// Cache of deformed node positions `x + scale * u`, recomputed only when
/// the data identity or the effective scale (by bit pattern, so `0.0` vs
/// `-0.0` and NaN payloads cannot alias) changes.
#[derive(Debug, Default)]
struct DeformedCache {
    key: Option<(DataIdentity, u64)>,
    positions: Vec<[f64; 3]>,
    recomputes: usize,
}

impl DeformedCache {
    fn positions(&mut self, data: &BracketDisplayData, scale: f64) -> &[[f64; 3]] {
        let key = (DataIdentity::of(data), scale.to_bits());
        if self.key.as_ref() != Some(&key) {
            self.positions = (0..data.nodes_m.len())
                .map(|i| data.deformed_node(i, scale))
                .collect();
            self.key = Some(key);
            self.recomputes += 1;
        }
        &self.positions
    }

    fn clear(&mut self) {
        self.key = None;
        self.positions.clear();
    }
}

/// View parameters a projection depends on, by bit pattern.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ViewKey {
    yaw_bits: u32,
    pitch_bits: u32,
    px_per_m_bits: u32,
    center_x_bits: u32,
    center_y_bits: u32,
}

/// Cache of projected node positions (screen point + view depth, larger
/// depth nearer the camera) for the deformed surface and the undeformed
/// wireframe. The deformed slot also keys on the deformation scale; the
/// undeformed slot does not, so changing exaggeration alone does not
/// reproject the wireframe.
#[derive(Debug)]
struct ProjectedSlot {
    identity: DataIdentity,
    /// Deformation scale bits; `None` for the undeformed wireframe.
    scale_bits: Option<u64>,
    view: ViewKey,
    projected: Vec<(Pos2, f32)>,
}

#[derive(Debug, Default)]
struct ProjectedCache {
    deformed: Option<ProjectedSlot>,
    undeformed: Option<ProjectedSlot>,
    recomputes: usize,
}

impl ProjectedCache {
    fn deformed(
        &mut self,
        data: &BracketDisplayData,
        scale: f64,
        view: ViewKey,
        deformed: &[[f64; 3]],
        project: impl Fn([f64; 3]) -> (Pos2, f32),
    ) {
        let identity = DataIdentity::of(data);
        let hit = matches!(
            &self.deformed,
            Some(slot) if slot.identity == identity
                && slot.scale_bits == Some(scale.to_bits())
                && slot.view == view
        );
        if !hit {
            let projected = deformed.iter().map(|&p| project(p)).collect();
            self.deformed = Some(ProjectedSlot {
                identity,
                scale_bits: Some(scale.to_bits()),
                view,
                projected,
            });
            self.recomputes += 1;
        }
    }

    fn deformed_slice(&self) -> &[(Pos2, f32)] {
        self.deformed.as_ref().map_or(&[], |slot| &slot.projected)
    }

    fn undeformed(
        &mut self,
        data: &BracketDisplayData,
        view: ViewKey,
        project: impl Fn([f64; 3]) -> (Pos2, f32),
    ) {
        let identity = DataIdentity::of(data);
        let hit = matches!(
            &self.undeformed,
            Some(slot) if slot.identity == identity && slot.view == view
        );
        if !hit {
            let projected = data.nodes_m.iter().map(|&p| project(p)).collect();
            self.undeformed = Some(ProjectedSlot {
                identity,
                scale_bits: None,
                view,
                projected,
            });
            self.recomputes += 1;
        }
    }

    fn undeformed_slice(&self) -> &[(Pos2, f32)] {
        self.undeformed.as_ref().map_or(&[], |slot| &slot.projected)
    }

    fn clear(&mut self) {
        self.deformed = None;
        self.undeformed = None;
    }
}

/// One shaded boundary triangle ready to paint: mean view depth (larger
/// is nearer the camera), screen points, shaded fill colour, and the
/// projected triangle click probing picks from.
#[derive(Debug, Clone, Copy)]
struct ShadedTriangle {
    depth: f32,
    points: [Pos2; 3],
    fill: Color32,
    projected: ProjectedTriangle,
}

/// Inputs the shaded boundary-triangle list is built from. The deformed
/// positions and their projection come from the caches above, so they
/// already match `data`, `scale` and `view`.
struct ShadedTriangleInputs<'a> {
    data: &'a BracketDisplayData,
    field: FieldKind,
    scale: f64,
    view: ViewKey,
    deformed: &'a [[f64; 3]],
    deformed_proj: &'a [(Pos2, f32)],
}

/// Cache of the shaded, depth-sorted boundary-triangle list (plan 12H
/// §11.4), recomputed only when the data identity, the effective
/// deformation scale (by bit pattern), the view, or the selected field
/// (the fill colour depends on it) changes. `projected` mirrors the
/// sorted triangles' projected form so click probing reuses it instead
/// of rebuilding a `Vec` per click. The viewer only calls `ensure`
/// while the mesh surface is shown, so hiding it builds nothing and
/// showing it again either hits this list (same key) or recomputes —
/// never a stale empty list cached while hidden.
#[derive(Debug, Default)]
struct ShadedTriangleCache {
    key: Option<(DataIdentity, u64, ViewKey, FieldKind)>,
    triangles: Vec<ShadedTriangle>,
    projected: Vec<ProjectedTriangle>,
    recomputes: usize,
}

impl ShadedTriangleCache {
    fn ensure(&mut self, inputs: ShadedTriangleInputs<'_>) {
        let key = (
            DataIdentity::of(inputs.data),
            inputs.scale.to_bits(),
            inputs.view,
            inputs.field,
        );
        if self.key.as_ref() == Some(&key) {
            return;
        }
        self.triangles = build_shaded_triangles(&inputs);
        // Painter's algorithm: far triangles first.
        self.triangles.sort_by(|a, b| a.depth.total_cmp(&b.depth));
        self.projected = self.triangles.iter().map(|t| t.projected).collect();
        self.key = Some(key);
        self.recomputes += 1;
    }

    fn triangles_slice(&self) -> &[ShadedTriangle] {
        &self.triangles
    }

    fn projected_slice(&self) -> &[ProjectedTriangle] {
        &self.projected
    }

    fn clear(&mut self) {
        self.key = None;
        self.triangles.clear();
        self.projected.clear();
    }
}

/// Builds the shaded boundary triangles for the selected field, in
/// surface-triangle order; the cache depth-sorts them. Shading is the
/// diffuse term of the deformed triangle's view-space normal against a
/// fixed light, applied to the field's Turbo colour.
fn build_shaded_triangles(inputs: &ShadedTriangleInputs<'_>) -> Vec<ShadedTriangle> {
    let data = inputs.data;
    let active = data.field(inputs.field);
    // Same centre the projection uses, so normals and points agree.
    let center = [
        0.5 * (data.bbox_min[0] + data.bbox_max[0]),
        0.5 * (data.bbox_min[1] + data.bbox_max[1]),
        0.5 * (data.bbox_min[2] + data.bbox_max[2]),
    ];
    let yaw = f32::from_bits(inputs.view.yaw_bits);
    let pitch = f32::from_bits(inputs.view.pitch_bits);
    let cy = yaw.cos();
    let sy = yaw.sin();
    let cp = pitch.cos();
    let sp = pitch.sin();
    let deformed = inputs.deformed;
    let deformed_proj = inputs.deformed_proj;
    let mut tris: Vec<ShadedTriangle> = Vec::with_capacity(data.surface_triangles.len());
    let light = glam::Vec3::new(0.35, 0.75, 0.55).normalize();
    for tri in &data.surface_triangles {
        let n = tri.nodes;
        let a3 = glam::Vec3::new(
            (deformed[n[0]][0] - center[0]) as f32,
            (deformed[n[0]][1] - center[1]) as f32,
            (deformed[n[0]][2] - center[2]) as f32,
        );
        let b3 = glam::Vec3::new(
            (deformed[n[1]][0] - center[0]) as f32,
            (deformed[n[1]][1] - center[1]) as f32,
            (deformed[n[1]][2] - center[2]) as f32,
        );
        let c3 = glam::Vec3::new(
            (deformed[n[2]][0] - center[0]) as f32,
            (deformed[n[2]][1] - center[1]) as f32,
            (deformed[n[2]][2] - center[2]) as f32,
        );
        let e1 = b3 - a3;
        let e2 = c3 - a3;
        let mut nrm = e1.cross(e2);
        if nrm.length_squared() > 0.0 {
            nrm = nrm.normalize();
        }
        // Camera view normal (same rotation as the projection).
        let nx1 = nrm.x * cy + nrm.z * sy;
        let nz1 = -nrm.x * sy + nrm.z * cy;
        let ny2 = nrm.y * cp - nz1 * sp;
        let nz2 = nrm.y * sp + nz1 * cp;
        let view_n = glam::Vec3::new(nx1, ny2, nz2);
        let diffuse = view_n.dot(light).abs().clamp(0.0, 1.0);

        let value = active.element_values[tri.element_index];
        // FoS inverts inside colour_t: low FoS (critical) renders hot.
        let t = inputs.field.colour_t(value, active.min_si, active.max_si);
        let mut rgba = map_scalar(t, &ColorMap::Turbo);
        let shade = 0.42 + 0.58 * diffuse;
        rgba[0] = (rgba[0] * shade).clamp(0.0, 1.0);
        rgba[1] = (rgba[1] * shade).clamp(0.0, 1.0);
        rgba[2] = (rgba[2] * shade).clamp(0.0, 1.0);
        let fill = Color32::from_rgb(
            (rgba[0] * 255.0) as u8,
            (rgba[1] * 255.0) as u8,
            (rgba[2] * 255.0) as u8,
        );
        let d = (deformed_proj[n[0]].1 + deformed_proj[n[1]].1 + deformed_proj[n[2]].1) / 3.0;
        let pts = [
            deformed_proj[n[0]].0,
            deformed_proj[n[1]].0,
            deformed_proj[n[2]].0,
        ];
        tris.push(ShadedTriangle {
            depth: d,
            points: pts,
            fill,
            projected: ProjectedTriangle {
                element_index: tri.element_index,
                nodes: n,
                points: [
                    [pts[0].x, pts[0].y],
                    [pts[1].x, pts[1].y],
                    [pts[2].x, pts[2].y],
                ],
                depth: d,
            },
        });
    }
    tris
}

/// Application state for the bracket structural results window.
pub struct BracketResultsState {
    /// Window visible flag.
    pub open: bool,
    /// Saved engineering document path (text field and current target).
    pub document_path: String,
    /// Folder containing `materials/`; relative paths resolve from the process CWD.
    pub materials_dir: String,
    /// Where "Build bracket" writes the project.
    pub project_dir: String,
    /// Human-readable state line.
    pub status: String,
    /// Named error from the last open/run attempt, if any.
    pub error: Option<String>,
    data: Option<BracketDisplayData>,
    pub selected_field: FieldKind,
    /// Auto exaggeration: map max displacement to 8 % of the bbox diagonal.
    pub auto_deformation: bool,
    /// Multiplier on the auto deformation scale.
    pub exaggeration: f32,
    /// Show the deformed mesh surface (the coloured contour). Independent
    /// of the undeformed wireframe overlay; hiding the surface also
    /// disables click probing of it.
    pub show_mesh: bool,
    /// Overlay the undeformed mesh wireframe.
    pub show_undeformed: bool,
    /// Last click probe (mesh element + nearest mesh node), if any.
    pub probe: Option<ResultProbe>,
    pub yaw: f32,
    pub pitch: f32,
    pub zoom: f32,
    /// §11.4 derived-buffer caches; taken out during `ui` so the data
    /// borrow and the cache borrow do not fight.
    deformed_cache: DeformedCache,
    projected_cache: ProjectedCache,
    shaded_cache: ShadedTriangleCache,
    pending: Option<Receiver<WorkerResult>>,
    running: bool,
    pub job_label: String,
    /// Optional path to a second `results.json` for interactive side-by-side comparison.
    pub compare_path: String,
    pub compare_output: Option<String>,
}

impl Default for BracketResultsState {
    fn default() -> Self {
        Self::new()
    }
}

impl BracketResultsState {
    pub fn new() -> Self {
        Self {
            open: false,
            document_path: String::new(),
            materials_dir: "materials".to_string(),
            project_dir: "bracket_project".to_string(),
            status: "No structural results loaded.".to_string(),
            error: None,
            data: None,
            selected_field: FieldKind::DisplacementMagnitude,
            auto_deformation: true,
            exaggeration: 1.0,
            show_mesh: true,
            show_undeformed: false,
            probe: None,
            yaw: 0.62,
            pitch: 0.42,
            zoom: 1.0,
            deformed_cache: DeformedCache::default(),
            projected_cache: ProjectedCache::default(),
            shaded_cache: ShadedTriangleCache::default(),
            pending: None,
            running: false,
            job_label: String::new(),
            compare_path: String::new(),
            compare_output: None,
        }
    }

    pub fn is_running(&self) -> bool {
        self.running
    }

    pub fn data(&self) -> Option<&BracketDisplayData> {
        self.data.as_ref()
    }

    pub fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }

    pub fn active_field(&self) -> Option<&BracketField> {
        self.data
            .as_ref()
            .map(|d| d.field(self.selected_field))
    }

    /// Readout of exactly what the view shows for the selected field.
    pub fn displayed(&self) -> Option<DisplayedReadout> {
        self.data
            .as_ref()
            .map(|d| d.readout(self.selected_field))
    }

    /// Effective deformation scale in m per m of displacement.
    pub fn effective_deformation_scale(&self) -> f64 {
        match &self.data {
            Some(d) if self.auto_deformation => {
                d.auto_deformation_scale * self.exaggeration.max(0.0) as f64
            }
            _ => 1.0,
        }
    }

    fn apply_success(&mut self, document_path: Option<PathBuf>, data: BracketDisplayData) {
        if let Some(path) = &document_path {
            self.document_path = path.display().to_string();
        }
        self.status = format!(
            "Loaded run {} ({}): {} nodes, {} elements, material {}, FoS {}",
            data.run_id,
            data.solver,
            data.nodes_m.len(),
            data.elements.len(),
            data.material,
            data.safety_factor
                .map(|f| format!("{f:.3}"))
                .unwrap_or_else(|| "not available".to_string())
        );
        self.data = Some(data);
        self.probe = None;
        self.error = None;
        self.deformed_cache.clear();
        self.projected_cache.clear();
        self.shaded_cache.clear();
    }

    fn apply_failure(&mut self, message: String) {
        self.error = Some(message.clone());
        self.status = "Last operation failed; previous results were kept.".to_string();
    }

    /// Opens a saved engineering document and loads its stored results.
    ///
    /// On failure the view holds no data and exposes the named error; it never
    /// keeps another model's contour on screen.
    pub fn open_saved_model(&mut self, path: &Path) -> Result<(), BracketViewError> {
        self.document_path = path.display().to_string();
        match load_display_data(path) {
            Ok(data) => {
                self.apply_success(Some(path.to_path_buf()), data);
                Ok(())
            }
            Err(e) => {
                let msg = e.to_string();
                self.data = None;
                self.deformed_cache.clear();
                self.projected_cache.clear();
                self.shaded_cache.clear();
                self.error = Some(msg.clone());
                self.status = "No structural results loaded.".to_string();
                Err(e)
            }
        }
    }

    /// Refreshes the structural analysis of the current saved document through
    /// the real OCCT -> Gmsh -> solver workflow. If the kernel is `None` the
    /// external kernel is discovered. On failure the previous valid results
    /// and the document file stay untouched.
    pub fn run_analysis_blocking(
        &mut self,
        kernel: Option<&dyn GeometryKernel>,
        materials_dir: Option<&Path>,
        cancel: &CancelToken,
    ) -> Result<(), BracketViewError> {
        let path = PathBuf::from(self.document_path.trim());
        if self.document_path.trim().is_empty() {
            let e = BracketViewError::NoAnalysis {
                path: "<no document open>".to_string(),
            };
            self.apply_failure(e.to_string());
            return Err(e);
        }
        let discovered;
        let kernel_ref: &dyn GeometryKernel = match kernel {
            Some(k) => k,
            None => {
                discovered = discover_external_kernel().ok_or(BracketViewError::KernelUnavailable)?;
                &discovered
            }
        };
        match refresh_job(&path, kernel_ref, materials_dir, cancel) {
            Ok(data) => {
                self.apply_success(Some(path), data);
                Ok(())
            }
            Err(e) => {
                self.apply_failure(e.to_string());
                Err(e)
            }
        }
    }

    /// Builds the standard bracket document in `dir` and runs the verified
    /// workflow. On failure the previous valid results stay displayed.
    pub fn build_bracket_blocking(
        &mut self,
        dir: &Path,
        kernel: Option<&dyn GeometryKernel>,
        materials_dir: Option<&Path>,
        cancel: &CancelToken,
    ) -> Result<(), BracketViewError> {
        let discovered;
        let kernel_ref: &dyn GeometryKernel = match kernel {
            Some(k) => k,
            None => {
                discovered = discover_external_kernel().ok_or(BracketViewError::KernelUnavailable)?;
                &discovered
            }
        };
        match build_job(dir, kernel_ref, materials_dir, cancel) {
            Ok((path, data)) => {
                self.project_dir = dir.display().to_string();
                self.apply_success(Some(path), data);
                Ok(())
            }
            Err(e) => {
                self.apply_failure(e.to_string());
                Err(e)
            }
        }
    }

    /// Starts a background refresh of the current document. Poll with
    /// [`Self::poll_worker`] from the frame loop.
    pub fn start_refresh(&mut self, materials_dir: Option<PathBuf>) {
        if self.running {
            self.status = format!("{} already running; wait for it to finish.", self.job_label);
            return;
        }
        let path = PathBuf::from(self.document_path.trim());
        if self.document_path.trim().is_empty() {
            let e = BracketViewError::NoAnalysis {
                path: "<no document open>".to_string(),
            };
            self.apply_failure(e.to_string());
            return;
        }
        self.job_label = "Analysis".to_string();
        self.spawn_worker(move || {
            let cancel = CancelToken::never();
            let kernel = discover_external_kernel().ok_or(BracketViewError::KernelUnavailable)?;
            let data = refresh_job(&path, &kernel, materials_dir.as_deref(), &cancel)?;
            Ok((Some(path), data))
        });
    }

    /// Starts a background build of the standard bracket model and its
    /// structural analysis in `dir`.
    pub fn start_build(&mut self, dir: PathBuf, materials_dir: Option<PathBuf>) {
        if self.running {
            self.status = format!("{} already running; wait for it to finish.", self.job_label);
            return;
        }
        self.project_dir = dir.display().to_string();
        self.job_label = "Bracket build".to_string();
        self.spawn_worker(move || {
            let cancel = CancelToken::never();
            let kernel = discover_external_kernel().ok_or(BracketViewError::KernelUnavailable)?;
            let (path, data) = build_job(&dir, &kernel, materials_dir.as_deref(), &cancel)?;
            Ok((Some(path), data))
        });
    }

    fn spawn_worker<F>(&mut self, job: F)
    where
        F: FnOnce() -> WorkerResult + Send + 'static,
    {
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            let result = job();
            let _ = tx.send(result);
        });
        self.pending = Some(rx);
        self.running = true;
        self.error = None;
        self.status = format!("{} running through OCCT -> Gmsh -> solver...", self.job_label);
    }

    /// Polls the background worker, if any. Called from the frame loop.
    pub fn poll_worker(&mut self) {
        let Some(rx) = &self.pending else {
            return;
        };
        match rx.try_recv() {
            Ok(Ok((path, data))) => {
                self.pending = None;
                self.running = false;
                self.apply_success(path, data);
            }
            Ok(Err(e)) => {
                self.pending = None;
                self.running = false;
                self.apply_failure(e.to_string());
            }
            Err(TryRecvError::Empty) => {}
            Err(TryRecvError::Disconnected) => {
                self.pending = None;
                self.running = false;
                self.apply_failure(
                    "bracket_view_worker_disconnected: the analysis worker stopped without a result"
                        .to_string(),
                );
            }
        }
    }

    /// Shows the floating results window. The caller owns the `open` flag.
    pub fn show_window(&mut self, ctx: &egui::Context) {
        // Poll even while the window is closed so a finished job is never
        // stranded in the channel. While a job runs, keep the frame loop alive:
        // egui repaints on input only, and without this an empty-state build
        // would not show its result until the next mouse move.
        self.poll_worker();
        if self.running {
            ctx.request_repaint_after(Duration::from_millis(100));
        }
        if !self.open {
            return;
        }
        let mut open = self.open;
        egui::Window::new("Structural Results - Bracket")
            .id(egui::Id::unique("bracket_structural_results_window"))
            .open(&mut open)
            .default_size(Vec2::new(1180.0, 760.0))
            .default_pos(Pos2::new(60.0, 60.0))
            .resizable(true)
            .show(ctx, |ui| self.ui(ui));
        self.open = open;
    }

    /// Draws the results view into `ui`. This is the single display path used
    /// by the application window and by the automated rendering test.
    pub fn ui(&mut self, ui: &mut egui::Ui) {
        let tokens = Tokens::DARK;
        self.poll_worker();
        if self.running {
            ui.ctx().request_repaint_after(Duration::from_millis(100));
        }
        ui.set_min_width(960.0);
        ui.set_min_height(640.0);

        let mut open_path = false;
        let mut run_refresh = false;
        let mut build_bracket = false;

        ui.horizontal_wrapped(|ui| {
            ui.label("Document:");
            ui.add(
                egui::TextEdit::singleline(&mut self.document_path)
                    .desired_width(460.0)
                    .hint_text("saved bracket document (.json)"),
            )
            .on_hover_text("Saved CadDocument JSON with an engineering model and analysis record");
            if ui
                .add_enabled(!self.running, egui::Button::new("Open Model"))
                .on_hover_text("Load the saved model and its stored results.json")
                .clicked()
            {
                open_path = true;
            }
            ui.separator();
            ui.label("Materials:");
            ui.add(
                egui::TextEdit::singleline(&mut self.materials_dir)
                    .desired_width(130.0),
            )
            .on_hover_text("Folder with the materials library (default: materials)");
        });

        ui.horizontal_wrapped(|ui| {
            ui.label("Project folder:");
            ui.add(
                egui::TextEdit::singleline(&mut self.project_dir).desired_width(240.0),
            )
            .on_hover_text("Folder where Build Bracket saves bracket.json and its workflow results");
            if ui
                .add_enabled(!self.running, egui::Button::new("Build Bracket"))
                .on_hover_text("Build the 80x40x10 mm bracket and run the real workflow")
                .clicked()
            {
                build_bracket = true;
            }
            if ui
                .add_enabled(!self.running, egui::Button::new("Run / Refresh Analysis"))
                .on_hover_text(
                    "Re-run OCCT -> Gmsh -> solver on the open document; a failed solve keeps the previous results",
                )
                .clicked()
            {
                run_refresh = true;
            }
            if self.running {
                ui.spinner();
                ui.label(egui::RichText::new(&self.job_label).color(tokens.warning));
            }
        });

        let materials_dir = if self.materials_dir.trim().is_empty() {
            None
        } else {
            Some(PathBuf::from(self.materials_dir.trim()))
        };
        if open_path {
            let path = PathBuf::from(self.document_path.trim());
            if path.as_os_str().is_empty() {
                self.error = Some(
                    "bracket_view_no_analysis: enter the path of a saved bracket document"
                        .to_string(),
                );
            } else if let Err(e) = self.open_saved_model(&path) {
                let _ = e;
            }
        }
        if build_bracket {
            let dir = PathBuf::from(if self.project_dir.trim().is_empty() {
                "bracket_project"
            } else {
                self.project_dir.trim()
            });
            self.start_build(dir, materials_dir.clone());
        }
        if run_refresh {
            self.start_refresh(materials_dir);
        }

        ui.add_space(4.0);
        if let Some(err) = &self.error {
            egui::Frame::new()
                .fill(Color32::from_rgb(48, 16, 20))
                .stroke(Stroke::new(1.0, tokens.error))
                .corner_radius(CornerRadius::same(4))
                .inner_margin(egui::Margin::symmetric(8, 5))
                .show(ui, |ui| {
                    ui.label(
                        egui::RichText::new(err)
                            .monospace()
                            .size(11.0)
                            .color(tokens.error),
                    );
                });
            ui.add_space(4.0);
        }
        ui.label(
            egui::RichText::new(&self.status)
                .small()
                .color(tokens.text_secondary),
        );
        ui.separator();

        if self.data.is_none() {
            self.draw_empty_state(ui, &tokens);
            return;
        }

        let mut choose_field = self.selected_field;
        let mut auto_deformation = self.auto_deformation;
        let mut exaggeration = self.exaggeration;
        let mut show_mesh = self.show_mesh;
        let mut show_undeformed = self.show_undeformed;
        // §11.4 caches live outside the `data` borrow for this frame.
        let mut deformed_cache = std::mem::take(&mut self.deformed_cache);
        let mut projected_cache = std::mem::take(&mut self.projected_cache);
        let mut shaded_cache = std::mem::take(&mut self.shaded_cache);
        let mut probe = self.probe.clone();
        let mut yaw = self.yaw;
        let mut pitch = self.pitch;
        let mut zoom = self.zoom;

        let data = self.data.as_ref().expect("checked above");
        let readout = data.readout(choose_field);

        // Summary cards: real material and factor of safety from the stored record.
        egui::Frame::new()
            .fill(tokens.bg_panel)
            .stroke(Stroke::new(1.0, tokens.border))
            .corner_radius(CornerRadius::same(4))
            .inner_margin(egui::Margin::symmetric(8, 5))
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(
                        egui::RichText::new(format!("MATERIAL  {}", data.material))
                            .monospace()
                            .size(11.5)
                            .color(tokens.text_primary),
                    );
                    ui.separator();
                    let fos = match data.safety_factor {
                        Some(f) => format!("FACTOR OF SAFETY  {f:.3}"),
                        None => "FACTOR OF SAFETY  not available in analysis record".to_string(),
                    };
                    ui.label(
                        egui::RichText::new(fos)
                            .monospace()
                            .size(11.5)
                            .color(if data.safety_factor.is_some() {
                                tokens.success
                            } else {
                                tokens.warning
                            }),
                    );
                    ui.separator();
                    ui.label(
                        egui::RichText::new(format!(
                            "SOLVER  {}  RUN  {}  MESH  {} nodes / {} Tet4  h={:.1} mm",
                            data.solver,
                            data.run_id,
                            data.nodes_m.len(),
                            data.elements.len(),
                            data.mesh_size_m * 1.0e3
                        ))
                        .monospace()
                        .size(11.0)
                        .color(tokens.text_secondary),
                    );
                });
                let disp_kind = FieldKind::DisplacementMagnitude;
                let vm_kind = FieldKind::VonMises;
                let p_kind = FieldKind::MaxPrincipal;
                ui.label(
                    egui::RichText::new(format!(
                        "max |u| = {}   max von Mises = {}   principal range = {} .. {}",
                        format_quantity(disp_kind, disp_kind.to_display(data.max_displacement_m)),
                        format_quantity(vm_kind, vm_kind.to_display(data.max_von_mises_pa)),
                        format_quantity(p_kind, p_kind.to_display(data.min_principal_pa)),
                        format_quantity(p_kind, p_kind.to_display(data.max_principal_pa)),
                    ))
                    .monospace()
                    .size(11.0)
                    .color(tokens.text_secondary),
                );
            });

        ui.add_space(4.0);
        ui.horizontal_wrapped(|ui| {
            ui.label(
                egui::RichText::new("FIELD")
                    .size(10.5)
                    .strong()
                    .color(tokens.text_muted),
            );
            for kind in FieldKind::ALL {
                let selected = choose_field == kind;
                let text = egui::RichText::new(kind.short_label())
                    .monospace()
                    .size(11.0)
                    .color(if selected {
                        tokens.text_on_accent
                    } else {
                        tokens.text_primary
                    });
                let button = egui::Button::new(text)
                    .fill(if selected { tokens.accent } else { tokens.bg_raised })
                    .stroke(Stroke::new(1.0, tokens.border))
                    .corner_radius(CornerRadius::same(3));
                if ui.add(button).clicked() {
                    choose_field = kind;
                }
            }
            ui.separator();
            ui.checkbox(&mut auto_deformation, "Auto exaggeration");
            if auto_deformation {
                ui.add(
                    egui::DragValue::new(&mut exaggeration)
                        .speed(0.05)
                        .range(0.0..=3.0),
                )
                .on_hover_text("Multiplier on the automatic deformation scale");
            }
            ui.checkbox(&mut show_mesh, "Show mesh (deformed surface)")
                .on_hover_text("Coloured deformed boundary surface; hiding it also disables click probing");
            ui.checkbox(&mut show_undeformed, "Undeformed wireframe")
                .on_hover_text("Original (undeformed) mesh edges, independent of the deformed surface");
        });

        let effective_scale = if auto_deformation {
            data.auto_deformation_scale * exaggeration.max(0.0) as f64
        } else {
            1.0
        };
        let display_mode = match (show_mesh, show_undeformed) {
            (true, true) => "deformed surface + undeformed wireframe overlay",
            (true, false) => "deformed surface",
            (false, true) => "undeformed wireframe only (deformed surface hidden)",
            (false, false) => "mesh hidden (surface and wireframe off)",
        };
        let fos_note = if choose_field == FieldKind::FactorOfSafety {
            format!(
                "   | yield {} MPa, low FoS is critical (hot), {} element(s) at/above display cap {} (incl. zero-stress)",
                readout
                    .yield_strength_pa
                    .map(|y| format!("{:.1}", y * 1.0e-6))
                    .unwrap_or_else(|| "unavailable".to_string()),
                readout.fos_capped_elements,
                format_number(FOS_DISPLAY_CAP)
            )
        } else if choose_field == FieldKind::MeshQuality {
            "   | Frobenius Jacobian condition (ideal 3.0; hot = distorted)".to_string()
        } else {
            String::new()
        };
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("Compare results.json:").small().color(tokens.text_muted));
            ui.add(
                egui::TextEdit::singleline(&mut self.compare_path)
                    .desired_width(220.0)
                    .hint_text("path/to/other/results.json"),
            );
            if ui.button("Compare").clicked() {
                let base_p = PathBuf::from(self.document_path.trim());
                let cand_p = PathBuf::from(self.compare_path.trim());
                match (
                    self.data.as_ref().and_then(|d| d.record.results_path.as_deref()),
                    cand_p.is_file(),
                ) {
                    (Some(bp), true) => {
                        let resolved = resolve_results_path(&base_p, bp);
                        match (WorkflowResults::load(&resolved), WorkflowResults::load(&cand_p)) {
                            (Ok(a), Ok(b)) => {
                                self.compare_output = Some(format_results_compare_summary(&a, &b));
                            }
                            (Err(e), _) | (_, Err(e)) => {
                                self.compare_output = Some(format!("compare error: {e}"));
                            }
                        }
                    }
                    (_, false) => {
                        self.compare_output = Some(format!(
                            "compare error: '{}' not found",
                            cand_p.display()
                        ));
                    }
                    (None, _) => {
                        self.compare_output =
                            Some("compare error: active document has no results_path".to_string());
                    }
                }
            }
            if self.compare_output.is_some() && ui.button("Clear").clicked() {
                self.compare_output = None;
            }
        });
        if let Some(cmp) = &self.compare_output {
            ui.collapsing("Comparison diff", |ui| {
                ui.label(
                    egui::RichText::new(cmp)
                        .monospace()
                        .size(10.5)
                        .color(tokens.text_secondary),
                );
            });
        }
        ui.label(
            egui::RichText::new(format!(
                "Field: {}   min {}   max {}{}   | display: {}   | deformation {} (real nodal |u|, 1 unit = {:.3} mm of display)",
                readout.field_label,
                format_quantity(choose_field, readout.legend_min_display),
                format_quantity(choose_field, readout.legend_max_display),
                fos_note,
                display_mode,
                if auto_deformation {
                    format!("auto x{effective_scale:.3e}")
                } else {
                    "true 1:1".to_string()
                },
                effective_scale * 1.0e3
            ))
            .monospace()
            .size(11.0)
            .color(tokens.text_secondary),
        );

        // Real mesh on the real screen: boundary triangles projected with an
        // orbit camera, coloured by the selected computed field.
        let avail = ui.available_size();
        let view_size = Vec2::new(avail.x.max(480.0), avail.y.max(260.0));
        let (response, painter) = ui.allocate_painter(view_size, Sense::click_and_drag());
        let rect = response.rect;
        painter.rect_filled(rect, CornerRadius::same(4), Color32::from_rgb(8, 11, 16));
        painter.rect_stroke(
            rect,
            CornerRadius::same(4),
            Stroke::new(1.0, tokens.border),
            StrokeKind::Inside,
        );

        if response.dragged() {
            let delta = response.drag_delta();
            yaw += delta.x * 0.01;
            pitch = (pitch + delta.y * 0.01).clamp(-1.45, 1.45);
        }
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.0 {
                zoom = (zoom * (scroll * 0.0015).exp()).clamp(0.25, 6.0);
            }
        }

        let active = data.field(choose_field);
        let center = [
            0.5 * (data.bbox_min[0] + data.bbox_max[0]),
            0.5 * (data.bbox_min[1] + data.bbox_max[1]),
            0.5 * (data.bbox_min[2] + data.bbox_max[2]),
        ];
        let view_center = Pos2::new(
            rect.left() + (rect.width() - 120.0) * 0.5,
            rect.center().y,
        );
        // from_parts rejects a degenerate bounding box, so the diagonal is
        // finite and positive here; the floor only keeps the viewport scale
        // finite if a future caller builds data by hand.
        let base_px = (rect.height().min(rect.width() - 120.0) * 0.44)
            / (0.5 * data.bbox_diagonal_m).max(1.0e-12) as f32; // floor: validated positive bbox diagonal
        let px_per_m = base_px * zoom.max(0.05);
        let cy = yaw.cos();
        let sy = yaw.sin();
        let cp = pitch.cos();
        let sp = pitch.sin();
        let project = |p: [f64; 3]| -> (Pos2, f32) {
            let x = (p[0] - center[0]) as f32;
            let y = (p[1] - center[1]) as f32;
            let z = (p[2] - center[2]) as f32;
            let x1 = x * cy + z * sy;
            let z1 = -x * sy + z * cy;
            let y2 = y * cp - z1 * sp;
            let z2 = y * sp + z1 * cp;
            (
                Pos2::new(view_center.x + x1 * px_per_m, view_center.y - y2 * px_per_m),
                z2,
            )
        };

        // §11.4: deformed positions and both projections are cached and
        // recomputed only when data identity, scale or view changes.
        let view_key = ViewKey {
            yaw_bits: yaw.to_bits(),
            pitch_bits: pitch.to_bits(),
            px_per_m_bits: px_per_m.to_bits(),
            center_x_bits: view_center.x.to_bits(),
            center_y_bits: view_center.y.to_bits(),
        };
        // Copy the (small) deformed slice reference out of the cache
        // borrow by filling projections first, then re-borrowing both.
        {
            let deformed = deformed_cache.positions(data, effective_scale);
            projected_cache.deformed(data, effective_scale, view_key, deformed, project);
        }
        if show_undeformed {
            projected_cache.undeformed(data, view_key, project);
        }
        let deformed: &[[f64; 3]] = deformed_cache.positions(data, effective_scale);
        let deformed_proj: &[(Pos2, f32)] = projected_cache.deformed_slice();
        let undeformed_proj: &[(Pos2, f32)] = projected_cache.undeformed_slice();

        // §11.4: the shaded, depth-sorted boundary triangles are cached
        // and rebuilt only when data identity, scale, view or field
        // changes. Hidden surface: no triangle build, paint or
        // click-probe, and nothing is cached while hidden, so showing it
        // again serves the same-key list or recomputes — never a stale
        // empty list. The undeformed wireframe below stays independent.
        if show_mesh {
            shaded_cache.ensure(ShadedTriangleInputs {
                data,
                field: choose_field,
                scale: effective_scale,
                view: view_key,
                deformed,
                deformed_proj,
            });
        }
        let tris: &[ShadedTriangle] = if show_mesh {
            shaded_cache.triangles_slice()
        } else {
            &[]
        };
        let edge = Color32::from_rgba_unmultiplied(6, 8, 12, 120);
        for tri in tris {
            painter.add(egui::Shape::convex_polygon(
                tri.points.to_vec(),
                tri.fill,
                Stroke::new(0.35, edge),
            ));
        }
        if show_undeformed {
            let wire = Color32::from_rgba_unmultiplied(213, 220, 230, 70);
            for tri in &data.surface_triangles {
                let n = tri.nodes;
                for (i, j) in [(n[0], n[1]), (n[1], n[2]), (n[2], n[0])] {
                    painter.line_segment(
                        [undeformed_proj[i].0, undeformed_proj[j].0],
                        Stroke::new(0.7, wire),
                    );
                }
            }
        }

        // Click (not drag) probes the front-most boundary element under the
        // pointer; mesh ids are labelled as mesh ids, not CAD topology ids.
        if show_mesh && response.clicked() {
            if let Some(pos) = response.interact_pointer_pos() {
                // Reuse the cached projected triangles (same depth-sorted
                // order as painted); no per-click rebuild.
                let projected = shaded_cache.projected_slice();
                probe = pick_projected_triangle([pos.x, pos.y], projected, 24.0)
                    .and_then(|i| {
                        let picked = projected[i];
                        let element = data.element_probe(picked.element_index, choose_field)?;
                        let nearest = picked
                            .nodes
                            .iter()
                            .min_by(|&&a, &&b| {
                                let da = deformed_proj[a].0.distance_sq(pos);
                                let db = deformed_proj[b].0.distance_sq(pos);
                                da.total_cmp(&db)
                            })
                            .copied()?;
                        Some(ResultProbe {
                            element,
                            nearest_node: data.node_probe(nearest)?,
                        })
                    });
            }
        }
        // Refresh the field value if the user switched fields since clicking.
        if let Some(pr) = &probe {
            if pr.element.field != choose_field {
                let refreshed = data
                    .element_probe(pr.element.element_index, choose_field)
                    .map(|element| ResultProbe {
                        element,
                        nearest_node: pr.nearest_node.clone(),
                    });
                if refreshed.is_some() {
                    probe = refreshed;
                }
            }
        }
        if let Some(pr) = &probe {
            let node_pos = deformed_proj[pr.nearest_node.node_index].0;
            let marker = Color32::from_rgb(255, 210, 63);
            painter.circle_stroke(node_pos, 7.0, Stroke::new(2.0, marker));
            painter.line_segment(
                [node_pos - Vec2::new(11.0, 0.0), node_pos + Vec2::new(11.0, 0.0)],
                Stroke::new(1.5, marker),
            );
            painter.line_segment(
                [node_pos - Vec2::new(0.0, 11.0), node_pos + Vec2::new(0.0, 11.0)],
                Stroke::new(1.5, marker),
            );
            for tri in data
                .surface_triangles
                .iter()
                .filter(|t| t.element_index == pr.element.element_index)
            {
                let n = tri.nodes;
                for (i, j) in [(n[0], n[1]), (n[1], n[2]), (n[2], n[0])] {
                    painter.line_segment(
                        [deformed_proj[i].0, deformed_proj[j].0],
                        Stroke::new(1.8, marker),
                    );
                }
            }
        }

        // Colour legend with real min/max from the computed field.
        let legend_x = rect.right() - 104.0;
        let bar_w = 16.0;
        let bar_top = rect.top() + 62.0;
        let bar_bottom = rect.bottom() - 40.0;
        let bar_h = (bar_bottom - bar_top).max(60.0);
        let steps = 48;
        for k in 0..steps {
            let t0 = k as f32 / steps as f32;
            let t1 = (k + 1) as f32 / steps as f32;
            // Fraction up the bar -> field value -> colour, so the FoS
            // legend inverts with the contour (critical minimum at the
            // bottom renders hot); other fields are unchanged.
            let frac = 0.5 * (t0 + t1) as f64;
            let value = active.min_si + frac * (active.max_si - active.min_si);
            let rgba = map_scalar(
                choose_field.colour_t(value, active.min_si, active.max_si),
                &ColorMap::Turbo,
            );
            let color = Color32::from_rgb(
                (rgba[0] * 255.0) as u8,
                (rgba[1] * 255.0) as u8,
                (rgba[2] * 255.0) as u8,
            );
            let y0 = bar_top + (1.0 - t1) * bar_h;
            let y1 = bar_top + (1.0 - t0) * bar_h;
            painter.rect_filled(
                Rect::from_min_max(
                    Pos2::new(legend_x, y0),
                    Pos2::new(legend_x + bar_w, y1 + 0.5),
                ),
                CornerRadius::ZERO,
                color,
            );
        }
        painter.rect_stroke(
            Rect::from_min_max(
                Pos2::new(legend_x, bar_top),
                Pos2::new(legend_x + bar_w, bar_bottom),
            ),
            CornerRadius::same(2),
            Stroke::new(1.0, tokens.border_strong),
            StrokeKind::Outside,
        );
        let text_color = tokens.text_primary;
        let unit_color = tokens.text_muted;
        let label_font = egui::FontId::monospace(10.5);
        let head_font = egui::FontId::monospace(10.0);
        painter.text(
            Pos2::new(legend_x + bar_w * 0.5, rect.top() + 10.0),
            egui::Align2::CENTER_TOP,
            choose_field.short_label(),
            head_font.clone(),
            text_color,
        );
        painter.text(
            Pos2::new(legend_x + bar_w * 0.5, rect.top() + 26.0),
            egui::Align2::CENTER_TOP,
            format!("[{}]", choose_field.unit()),
            head_font,
            unit_color,
        );
        painter.text(
            Pos2::new(legend_x + bar_w + 6.0, bar_top),
            egui::Align2::LEFT_CENTER,
            if choose_field == FieldKind::FactorOfSafety && readout.fos_capped_elements > 0 {
                format!(">={}", format_number(readout.legend_max_display))
            } else {
                format_number(readout.legend_max_display)
            },
            label_font.clone(),
            text_color,
        );
        painter.text(
            Pos2::new(legend_x + bar_w + 6.0, bar_top + 0.5 * bar_h),
            egui::Align2::LEFT_CENTER,
            format_number(readout.legend_mid_display),
            label_font.clone(),
            text_color,
        );
        painter.text(
            Pos2::new(legend_x + bar_w + 6.0, bar_bottom),
            egui::Align2::LEFT_CENTER,
            format_number(readout.legend_min_display),
            label_font,
            text_color,
        );
        painter.text(
            Pos2::new(rect.left() + 10.0, rect.bottom() - 10.0),
            egui::Align2::LEFT_BOTTOM,
            format!(
                "{} boundary triangles - drag to orbit, wheel to zoom, click to probe mesh element/node - min/max from computed field",
                data.surface_triangles.len()
            ),
            egui::FontId::monospace(10.0),
            tokens.text_muted,
        );

        let mut clear_probe = false;
        if let Some(pr) = &probe {
            let e = &pr.element;
            let n = &pr.nearest_node;
            // Uncapped FoS, with the display cap / infinite case named.
            let fos_text = match e.safety_factor {
                Some(sf) if sf >= FOS_DISPLAY_CAP => {
                    format!("FoS {} (shown capped at {})", format_number(sf), format_number(FOS_DISPLAY_CAP))
                }
                Some(sf) => format!("FoS {}", format_number(sf)),
                None if e.von_mises_pa <= 0.0 => {
                    format!("FoS infinite (zero von Mises stress, shown capped at {})", format_number(FOS_DISPLAY_CAP))
                }
                None => "FoS not available (no yield strength)".to_string(),
            };
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    egui::RichText::new(format!(
                        "PROBE mesh element {} ({} #{}, nodes {:?}) centroid [{:.2}, {:.2}, {:.2}] mm: {} = {} | von Mises {} | principal {} .. {} | {} | nearest mesh node {} at [{:.2}, {:.2}, {:.2}] mm, u = [{:.4}, {:.4}, {:.4}] mm, |u| = {} | run {}",
                        e.element_index,
                        e.element_kind,
                        e.element_id,
                        e.node_indices,
                        e.centroid_m[0] * 1.0e3,
                        e.centroid_m[1] * 1.0e3,
                        e.centroid_m[2] * 1.0e3,
                        e.field_label,
                        format_quantity(e.field, e.field_value_display),
                        format_quantity(FieldKind::VonMises, FieldKind::VonMises.to_display(e.von_mises_pa)),
                        format_quantity(FieldKind::MinPrincipal, FieldKind::MinPrincipal.to_display(e.min_principal_pa)),
                        format_quantity(FieldKind::MaxPrincipal, FieldKind::MaxPrincipal.to_display(e.max_principal_pa)),
                        fos_text,
                        n.node_index,
                        n.coordinates_m[0] * 1.0e3,
                        n.coordinates_m[1] * 1.0e3,
                        n.coordinates_m[2] * 1.0e3,
                        n.displacement_m[0] * 1.0e3,
                        n.displacement_m[1] * 1.0e3,
                        n.displacement_m[2] * 1.0e3,
                        format_quantity(FieldKind::DisplacementMagnitude, FieldKind::DisplacementMagnitude.to_display(n.displacement_magnitude_m)),
                        e.run_id,
                    ))
                    .monospace()
                    .size(11.0)
                    .color(tokens.text_primary),
                );
                if ui.button("Clear probe").clicked() {
                    clear_probe = true;
                }
            });
        }

        if clear_probe {
            probe = None;
        }

        // Commit local UI state only after all reads of `data` ended.
        self.selected_field = choose_field;
        self.auto_deformation = auto_deformation;
        self.exaggeration = exaggeration;
        self.show_mesh = show_mesh;
        self.show_undeformed = show_undeformed;
        self.deformed_cache = deformed_cache;
        self.projected_cache = projected_cache;
        self.shaded_cache = shaded_cache;
        self.probe = probe;
        self.yaw = yaw;
        self.pitch = pitch;
        self.zoom = zoom;

    }

    fn draw_empty_state(&self, ui: &mut egui::Ui, tokens: &Tokens) {
        let height = ui.available_height().max(240.0);
        let (_, painter) = ui.allocate_painter(Vec2::new(ui.available_width(), height), Sense::hover());
        let rect = painter.clip_rect();
        painter.rect_filled(rect, CornerRadius::same(4), Color32::from_rgb(8, 11, 16));
        painter.rect_stroke(
            rect,
            CornerRadius::same(4),
            Stroke::new(1.0, tokens.border),
            StrokeKind::Inside,
        );
        let title = if self.error.is_some() {
            "No structural results - see the named error above"
        } else {
            "No structural results loaded"
        };
        painter.text(
            rect.center() - Vec2::new(0.0, 28.0),
            egui::Align2::CENTER_CENTER,
            title,
            egui::FontId::proportional(15.0),
            tokens.text_primary,
        );
        let detail = if let Some(err) = &self.error {
            err.as_str()
        } else {
            "Open a saved bracket document with a stored analysis, or use Build Bracket to create one and run the real OCCT -> Gmsh -> solver workflow."
        };
        let galley = painter.layout(
            detail.to_string(),
            egui::FontId::monospace(11.0),
            tokens.text_muted,
            520.0,
        );
        let pos = Pos2::new(
            rect.center().x - galley.size().x * 0.5,
            rect.center().y - 4.0,
        );
        painter.add(TextShape::new(pos, galley, tokens.text_muted));
        // Nothing else is painted: no mesh, no legend, no numbers.
    }
}

/// Checks whether any painted shape carries text that matches `needle`.
/// Used by the automated rendering test to detect egui ID-clash overlays.
pub fn painted_text_contains(shapes: &[egui::epaint::ClippedShape], needle: &str) -> bool {
    fn shape_has(shape: &egui::Shape, needle: &str) -> bool {
        match shape {
            egui::Shape::Text(text) => text.galley.text().contains(needle),
            egui::Shape::Vec(items) => items.iter().any(|s| shape_has(s, needle)),
            _ => false,
        }
    }
    shapes.iter().any(|cs| shape_has(&cs.shape, needle))
}

/// Returns all painted text lines (for tests and diagnostics).
pub fn painted_text(shapes: &[egui::epaint::ClippedShape]) -> Vec<String> {
    fn collect(shape: &egui::Shape, out: &mut Vec<String>) {
        match shape {
            egui::Shape::Text(text) => out.push(text.galley.text().to_string()),
            egui::Shape::Vec(items) => {
                for item in items {
                    collect(item, out);
                }
            }
            _ => {}
        }
    }
    let mut out = Vec::new();
    for cs in shapes {
        collect(&cs.shape, &mut out);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn field_units_round_trip() {
        for kind in FieldKind::ALL {
            let si = 3.5e6;
            assert!((kind.from_display(kind.to_display(si)) - si).abs() <= 1.0e-6 * si);
        }
        assert_eq!(FieldKind::DisplacementMagnitude.unit(), "mm");
        assert_eq!(FieldKind::VonMises.unit(), "MPa");
        assert_eq!(FieldKind::ALL.len(), 6);
        assert_eq!(FieldKind::FactorOfSafety.unit(), "unitless");
        assert_eq!(FieldKind::MeshQuality.unit(), "unitless");
    }

    #[test]
    fn empty_state_is_named_error_not_zeros() {
        let mut state = BracketResultsState::new();
        let missing = std::env::temp_dir().join("blackbird_bracket_view_missing_document.json");
        let _ = std::fs::remove_file(&missing);
        let err = state.open_saved_model(&missing).unwrap_err();
        assert!(err.to_string().contains("bracket_view_document_io"));
        assert!(state.data().is_none());
        assert!(state.displayed().is_none());
        assert!(state.error().unwrap().contains("bracket_view_document_io"));
    }

    #[test]
    fn document_without_analysis_reports_named_error() {
        let dir = std::env::temp_dir().join(format!("bb_ui_no_analysis_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let doc = CadDocument::new("no-analysis");
        let path = dir.join("empty.json");
        std::fs::write(&path, doc.save_json().unwrap()).unwrap();
        let mut state = BracketResultsState::new();
        let err = state.open_saved_model(&path).unwrap_err();
        assert!(err.to_string().contains("bracket_view_no_engineering"), "{err}");
        assert!(state.data().is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn deformer_uses_real_nodal_displacement() {
        let d = BracketDisplayData {
            document_name: "d".into(),
            material: "m".into(),
            safety_factor: Some(2.0),
            yield_strength_pa: Some(2.0e6),
            fos_capped_elements: 0,
            solver: "linear_static".into(),
            run_id: "run".into(),
            results_hash: "h".into(),
            mesh_size_m: 0.004,
            record: AnalysisRecord {
                run_id: "run".into(),
                solver: "linear_static".into(),
                material: "m".into(),
                mesh_size_m: 0.004,
                node_count: 1,
                element_count: 1,
                max_displacement_m: 3.0e-6,
                max_von_mises_pa: 1.0e6,
                min_safety_factor_yield: Some(2.0),
                reaction_sum_n: [0.0; 3],
                applied_load_sum_n: [0.0; 3],
                results_hash: "h".into(),
                results_path: None,
                binding: None,
            },
            nodes_m: vec![[0.0, 0.0, 0.0]],
            nodal_displacements_m: vec![[3.0e-6, 0.0, 0.0]],
            nodal_displacement_magnitudes_m: vec![3.0e-6],
            elements: vec![[0, 0, 0, 0]],
            element_ids: vec![0],
            surface_triangles: vec![],
            fields: [
                BracketField { kind: FieldKind::DisplacementMagnitude, min_si: 3.0e-6, max_si: 3.0e-6, element_values: vec![3.0e-6] },
                BracketField { kind: FieldKind::VonMises, min_si: 1.0e6, max_si: 1.0e6, element_values: vec![1.0e6] },
                BracketField { kind: FieldKind::MaxPrincipal, min_si: 2.0e6, max_si: 2.0e6, element_values: vec![2.0e6] },
                BracketField { kind: FieldKind::MinPrincipal, min_si: -1.0e6, max_si: -1.0e6, element_values: vec![-1.0e6] },
                BracketField { kind: FieldKind::FactorOfSafety, min_si: 2.0, max_si: 2.0, element_values: vec![2.0] },
                BracketField { kind: FieldKind::MeshQuality, min_si: 3.0, max_si: 3.0, element_values: vec![3.0] },
            ],
            bbox_min: [0.0; 3],
            bbox_max: [0.01; 3],
            bbox_diagonal_m: 0.01 * 3.0_f64.sqrt(),
            auto_deformation_scale: 100.0,
            max_displacement_m: 3.0e-6,
            max_von_mises_pa: 1.0e6,
            max_principal_pa: 2.0e6,
            min_principal_pa: -1.0e6,
        };
        let p = d.deformed_node(0, 100.0);
        assert!((p[0] - 3.0e-4).abs() < 1.0e-15);
        let r = d.readout(FieldKind::MaxPrincipal);
        assert_eq!(r.legend_max_display, 2.0);
    }

    fn probe_fixture() -> BracketDisplayData {
        let mut d = BracketDisplayData {
            document_name: "d".into(),
            material: "m".into(),
            safety_factor: Some(2.0),
            yield_strength_pa: Some(2.0e6),
            fos_capped_elements: 0,
            solver: "linear_static".into(),
            run_id: "run-7".into(),
            results_hash: "h".into(),
            mesh_size_m: 0.004,
            record: AnalysisRecord {
                run_id: "run-7".into(),
                solver: "linear_static".into(),
                material: "m".into(),
                mesh_size_m: 0.004,
                node_count: 4,
                element_count: 1,
                max_displacement_m: 5.0e-6,
                max_von_mises_pa: 1.0e6,
                min_safety_factor_yield: Some(2.0),
                reaction_sum_n: [0.0; 3],
                applied_load_sum_n: [0.0; 3],
                results_hash: "h".into(),
                results_path: None,
                binding: None,
            },
            nodes_m: vec![
                [0.0, 0.0, 0.0],
                [0.01, 0.0, 0.0],
                [0.0, 0.01, 0.0],
                [0.0, 0.0, 0.01],
            ],
            nodal_displacements_m: vec![
                [0.0; 3],
                [3.0e-6, 4.0e-6, 0.0],
                [0.0; 3],
                [0.0; 3],
            ],
            nodal_displacement_magnitudes_m: vec![0.0, 5.0e-6, 0.0, 0.0],
            elements: vec![[0, 1, 2, 3]],
            element_ids: vec![42],
            surface_triangles: vec![],
            fields: [
                BracketField { kind: FieldKind::DisplacementMagnitude, min_si: 0.0, max_si: 5.0e-6, element_values: vec![1.25e-6] },
                BracketField { kind: FieldKind::VonMises, min_si: 1.0e6, max_si: 1.0e6, element_values: vec![1.0e6] },
                BracketField { kind: FieldKind::MaxPrincipal, min_si: 2.0e6, max_si: 2.0e6, element_values: vec![2.0e6] },
                BracketField { kind: FieldKind::MinPrincipal, min_si: -1.0e6, max_si: -1.0e6, element_values: vec![-1.0e6] },
                BracketField { kind: FieldKind::FactorOfSafety, min_si: 2.0, max_si: 2.0, element_values: vec![2.0] },
                BracketField { kind: FieldKind::MeshQuality, min_si: 3.0, max_si: 3.0, element_values: vec![3.0] },
            ],
            bbox_min: [0.0; 3],
            bbox_max: [0.01; 3],
            bbox_diagonal_m: 0.01 * 3.0_f64.sqrt(),
            auto_deformation_scale: 100.0,
            max_displacement_m: 5.0e-6,
            max_von_mises_pa: 1.0e6,
            max_principal_pa: 2.0e6,
            min_principal_pa: -1.0e6,
        };
        d.surface_triangles.push(SurfaceTriangle { element_index: 0, nodes: [0, 1, 2] });
        d
    }

    #[test]
    fn probes_report_mesh_ids_values_and_run() {
        let d = probe_fixture();
        let node = d.node_probe(1).unwrap();
        assert_eq!(node.node_index, 1);
        assert_eq!(node.displacement_magnitude_m, 5.0e-6);
        assert_eq!(node.run_id, "run-7");
        assert!(d.node_probe(4).is_none());

        let el = d.element_probe(0, FieldKind::VonMises).unwrap();
        assert_eq!(el.element_id, 42);
        assert_eq!(el.element_kind, "Tet4");
        assert_eq!(el.node_indices, [0, 1, 2, 3]);
        assert_eq!(el.field_value_display, 1.0); // MPa
        assert_eq!(el.unit, "MPa");
        assert!((el.centroid_m[0] - 0.0025).abs() < 1.0e-15);
        assert!(d.element_probe(1, FieldKind::VonMises).is_none());

        let (near, dist) = d.nearest_node_probe([0.009, 0.0, 0.0], 0.01).unwrap();
        assert_eq!(near.node_index, 1);
        assert!((dist - 0.001).abs() < 1.0e-15);
        assert!(d.nearest_node_probe([0.009, 0.0, 0.0], 0.0005).is_none());
        assert!(d.nearest_node_probe([f64::NAN, 0.0, 0.0], 1.0).is_none());
        assert!(d.nearest_node_probe([0.0; 3], -1.0).is_none());
    }

    #[test]
    fn pick_prefers_front_most_containing_triangle() {
        let back = ProjectedTriangle {
            element_index: 0,
            nodes: [0, 1, 2],
            points: [[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]],
            depth: -1.0,
        };
        let front = ProjectedTriangle {
            element_index: 1,
            nodes: [3, 4, 5],
            points: [[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]],
            depth: 2.0,
        };
        let tris = [back, front];
        assert_eq!(pick_projected_triangle([10.0, 10.0], &tris, 24.0), Some(1));
        // Outside both, within fallback of centroid (~33,33): nearest wins.
        assert_eq!(pick_projected_triangle([60.0, 60.0], &tris, 60.0), Some(0));
        assert_eq!(pick_projected_triangle([60.0, 60.0], &tris, 0.0), None);
        assert_eq!(pick_projected_triangle([500.0, 500.0], &tris, 24.0), None);
        assert_eq!(pick_projected_triangle([f32::NAN, 0.0], &tris, 24.0), None);
        assert_eq!(pick_projected_triangle([10.0, 10.0], &[], 24.0), None);
    }

    #[test]
    fn fos_field_derivation_cap_and_colour_direction() {
        // yield / von_mises, capped; zero stress is infinite -> cap, never inf.
        assert_eq!(fos_display_value(200.0e6, 100.0e6), 2.0);
        assert_eq!(fos_display_value(200.0e6, 1.0e6), FOS_DISPLAY_CAP);
        assert_eq!(fos_display_value(200.0e6, 0.0), FOS_DISPLAY_CAP);
        assert!(fos_display_value(200.0e6, 0.0).is_finite());
        // Low FoS is critical and renders hot (t=1); high FoS cool (t=0).
        let fos = FieldKind::FactorOfSafety;
        assert_eq!(fos.colour_t(1.0, 1.0, 10.0), 1.0);
        assert_eq!(fos.colour_t(10.0, 1.0, 10.0), 0.0);
        assert_eq!(fos.colour_t(5.5, 1.0, 10.0), 0.5);
        // Other fields keep low=cool, high=hot; degenerate range is mid.
        assert_eq!(FieldKind::VonMises.colour_t(1.0, 1.0, 10.0), 0.0);
        assert_eq!(FieldKind::VonMises.colour_t(10.0, 1.0, 10.0), 1.0);
        assert_eq!(fos.colour_t(2.0, 2.0, 2.0), 0.5);
        assert_eq!(fos.colour_t(f64::NAN, 1.0, 10.0), 0.5);
        assert_eq!(format_quantity(fos, 2.5), "2.5000");

        // Probe: capped display value, uncapped safety factor.
        let d = probe_fixture();
        let el = d.element_probe(0, FieldKind::FactorOfSafety).unwrap();
        assert_eq!(el.field_value_display, 2.0);
        assert_eq!(el.unit, "unitless");
        assert_eq!(el.safety_factor, Some(2.0));
        let readout = d.readout(FieldKind::FactorOfSafety);
        assert_eq!(readout.legend_min_display, 2.0);
        assert_eq!(readout.yield_strength_pa, Some(2.0e6));
        assert_eq!(readout.fos_capped_elements, 0);

        // Zero-stress element: infinite FoS shown at the cap, labelled by
        // the capped count; probe safety factor is None, not a number.
        let mut zero = probe_fixture();
        zero.fields[FieldKind::VonMises.index()].element_values = vec![0.0];
        zero.fields[FieldKind::VonMises.index()].min_si = 0.0;
        zero.fields[FieldKind::VonMises.index()].max_si = 0.0;
        zero.max_von_mises_pa = 0.0;
        zero.fields[FieldKind::FactorOfSafety.index()].element_values = vec![FOS_DISPLAY_CAP];
        zero.fields[FieldKind::FactorOfSafety.index()].min_si = FOS_DISPLAY_CAP;
        zero.fields[FieldKind::FactorOfSafety.index()].max_si = FOS_DISPLAY_CAP;
        zero.fos_capped_elements = 1;
        zero.safety_factor = None;
        zero.validate().unwrap();
        let el = zero.element_probe(0, FieldKind::FactorOfSafety).unwrap();
        assert_eq!(el.field_value_display, FOS_DISPLAY_CAP);
        assert_eq!(el.safety_factor, None);
    }

    #[test]
    fn validate_refuses_tampered_display_data_by_name() {
        let d = probe_fixture();
        d.validate().unwrap();

        let mut t = d.clone();
        t.fields[FieldKind::VonMises.index()].element_values.pop();
        assert!(t.validate().unwrap_err().contains("element values"), "field length");

        let mut t = d.clone();
        t.nodal_displacements_m.pop();
        assert!(t.validate().unwrap_err().contains("nodal displacement count"));

        let mut t = d.clone();
        t.nodal_displacement_magnitudes_m.pop();
        assert!(t.validate().unwrap_err().contains("magnitude count"));

        let mut t = d.clone();
        t.nodes_m[0][0] = f64::NAN;
        assert!(t.validate().unwrap_err().contains("non-finite coordinate"));

        let mut t = d.clone();
        t.nodal_displacements_m[1][0] = f64::INFINITY;
        assert!(t.validate().unwrap_err().contains("non-finite displacement"));

        let mut t = d.clone();
        t.elements[0][3] = 99;
        assert!(t.validate().unwrap_err().contains("references node 99"));

        let mut t = d.clone();
        t.fields[FieldKind::VonMises.index()].min_si = 0.0;
        assert!(t.validate().unwrap_err().contains("legend min/max"));

        let mut t = d.clone();
        t.fields[FieldKind::VonMises.index()].element_values[0] = f64::NAN;
        assert!(t.validate().unwrap_err().contains("non-finite"));

        let mut t = d.clone();
        t.surface_triangles[0].element_index = 7;
        assert!(t.validate().unwrap_err().contains("surface triangle 0"));

        // FoS value inconsistent with yield/von_mises (min/max kept
        // consistent so the FoS check itself is what refuses).
        let mut t = d.clone();
        let fos = &mut t.fields[FieldKind::FactorOfSafety.index()];
        fos.element_values = vec![3.0];
        fos.min_si = 3.0;
        fos.max_si = 3.0;
        t.safety_factor = Some(3.0);
        assert!(t.validate().unwrap_err().contains("does not match yield/von_mises"));

        let mut t = d.clone();
        t.yield_strength_pa = None;
        assert!(t.validate().unwrap_err().contains("not backed by"));

        let mut t = d.clone();
        t.fos_capped_elements = 1;
        assert!(t.validate().unwrap_err().contains("fos_capped_elements"));
    }

    #[test]
    fn caches_recompute_only_when_their_key_changes() {
        let d = probe_fixture();
        let mut cache = DeformedCache::default();
        assert_eq!(cache.positions(&d, 100.0).len(), 4);
        let _ = cache.positions(&d, 100.0);
        assert_eq!(cache.recomputes, 1, "same identity+scale is a hit");
        let _ = cache.positions(&d, 200.0);
        assert_eq!(cache.recomputes, 2, "scale change recomputes");
        let _ = cache.positions(&d, 200.0);
        assert_eq!(cache.recomputes, 2);
        let mut other = d.clone();
        other.run_id = "run-8".into();
        let _ = cache.positions(&other, 200.0);
        assert_eq!(cache.recomputes, 3, "data identity change recomputes");
        // Cached values are the real deformed positions.
        assert_eq!(cache.positions(&d, 100.0)[1], d.deformed_node(1, 100.0));

        let view = ViewKey {
            yaw_bits: 0.62_f32.to_bits(),
            pitch_bits: 0.42_f32.to_bits(),
            px_per_m_bits: 1000.0_f32.to_bits(),
            center_x_bits: 400.0_f32.to_bits(),
            center_y_bits: 300.0_f32.to_bits(),
        };
        let project = |p: [f64; 3]| (Pos2::new(p[0] as f32, p[1] as f32), p[2] as f32);
        let deformed: Vec<[f64; 3]> = (0..4).map(|i| d.deformed_node(i, 100.0)).collect();
        let mut proj = ProjectedCache::default();
        proj.deformed(&d, 100.0, view, &deformed, project);
        proj.deformed(&d, 100.0, view, &deformed, project);
        assert_eq!(proj.recomputes, 1, "same view+scale is a hit");
        assert_eq!(proj.deformed_slice().len(), 4);
        proj.undeformed(&d, view, project);
        proj.undeformed(&d, view, project);
        assert_eq!(proj.recomputes, 2);
        // Scale change reprojects the deformed surface only.
        proj.deformed(&d, 200.0, view, &deformed, project);
        assert_eq!(proj.recomputes, 3);
        proj.undeformed(&d, view, project);
        assert_eq!(proj.recomputes, 3, "wireframe ignores exaggeration");
        // View change reprojects both.
        let view2 = ViewKey { yaw_bits: 0.63_f32.to_bits(), ..view };
        proj.deformed(&d, 200.0, view2, &deformed, project);
        proj.undeformed(&d, view2, project);
        assert_eq!(proj.recomputes, 5);

        // Mesh surface is shown by default (current visuals preserved).
        assert!(BracketResultsState::new().show_mesh);
        assert!(!BracketResultsState::new().show_undeformed);
    }

    #[test]
    fn shaded_triangle_cache_recomputes_only_when_its_key_changes() {
        let mut d = probe_fixture();
        // Three boundary triangles on the fixture's one element. With the
        // projected depths below their mean depths are 3, 0, 2 in input
        // order, so the cached painter order must sort them 0, 2, 3.
        d.surface_triangles = vec![
            SurfaceTriangle {
                element_index: 0,
                nodes: [0, 1, 2],
            },
            SurfaceTriangle {
                element_index: 0,
                nodes: [0, 1, 3],
            },
            SurfaceTriangle {
                element_index: 0,
                nodes: [1, 2, 3],
            },
        ];
        // von Mises value at the top of its range, so switching to it
        // recolours the surface (displacement sits at t = 0.25).
        d.fields[FieldKind::VonMises.index()].min_si = 0.0;
        let deformed: Vec<[f64; 3]> = d.nodes_m.clone();
        let projected = [
            (Pos2::new(0.0, 0.0), 0.0),
            (Pos2::new(10.0, 0.0), 3.0),
            (Pos2::new(0.0, 10.0), 6.0),
            (Pos2::new(10.0, 10.0), -3.0),
        ];
        let view = ViewKey {
            yaw_bits: 0.62_f32.to_bits(),
            pitch_bits: 0.42_f32.to_bits(),
            px_per_m_bits: 1000.0_f32.to_bits(),
            center_x_bits: 400.0_f32.to_bits(),
            center_y_bits: 300.0_f32.to_bits(),
        };
        fn inputs<'a>(
            data: &'a BracketDisplayData,
            field: FieldKind,
            scale: f64,
            view: ViewKey,
            deformed: &'a [[f64; 3]],
            deformed_proj: &'a [(Pos2, f32)],
        ) -> ShadedTriangleInputs<'a> {
            ShadedTriangleInputs {
                data,
                field,
                scale,
                view,
                deformed,
                deformed_proj,
            }
        }

        let mut cache = ShadedTriangleCache::default();
        // Not populated until the viewer first shows the mesh surface.
        assert!(cache.triangles_slice().is_empty());
        assert!(cache.projected_slice().is_empty());

        let disp = FieldKind::DisplacementMagnitude;
        cache.ensure(inputs(&d, disp, 100.0, view, &deformed, &projected));
        assert_eq!(cache.recomputes, 1);
        let depths: Vec<f32> = cache.triangles_slice().iter().map(|t| t.depth).collect();
        assert_eq!(depths, vec![0.0, 2.0, 3.0], "far (small depth) first");
        // The projected mirror click probing reuses is in the same order.
        let picked_depths: Vec<f32> = cache.projected_slice().iter().map(|t| t.depth).collect();
        assert_eq!(picked_depths, depths);
        assert_eq!(cache.projected_slice()[0].nodes, [0, 1, 3]);
        let disp_fill = cache.triangles_slice()[0].fill;

        cache.ensure(inputs(&d, disp, 100.0, view, &deformed, &projected));
        assert_eq!(cache.recomputes, 1, "same key is a hit");

        let vm = FieldKind::VonMises;
        cache.ensure(inputs(&d, vm, 100.0, view, &deformed, &projected));
        assert_eq!(cache.recomputes, 2, "field change recomputes");
        assert_ne!(
            cache.triangles_slice()[0].fill,
            disp_fill,
            "field change recolours"
        );
        cache.ensure(inputs(&d, vm, 100.0, view, &deformed, &projected));
        assert_eq!(cache.recomputes, 2);

        let view2 = ViewKey {
            yaw_bits: 0.63_f32.to_bits(),
            ..view
        };
        cache.ensure(inputs(&d, vm, 100.0, view2, &deformed, &projected));
        assert_eq!(cache.recomputes, 3, "view change recomputes");

        cache.ensure(inputs(&d, vm, 200.0, view2, &deformed, &projected));
        assert_eq!(cache.recomputes, 4, "scale change recomputes");

        let mut other = d.clone();
        other.run_id = "run-8".into();
        cache.ensure(inputs(&other, vm, 200.0, view2, &deformed, &projected));
        assert_eq!(cache.recomputes, 5, "data identity change recomputes");

        cache.clear();
        assert!(cache.triangles_slice().is_empty());
        assert!(cache.projected_slice().is_empty());
        cache.ensure(inputs(&other, vm, 200.0, view2, &deformed, &projected));
        assert_eq!(cache.recomputes, 6, "clear forces a recompute");
        assert_eq!(cache.triangles_slice().len(), 3);
    }

    #[test]
    fn mesh_quality_overlay_reports_real_histogram_and_banner() {
        let mesh = blackbird_structures::StructMesh {
            nodes: vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
            elements: vec![blackbird_structures::ElementRecord {
                id: 3,
                kind: ElementKind::Tet4,
                nodes: vec![0, 1, 2, 3],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let summary = compute_mesh_quality_overlay(&mesh);
        assert_eq!(summary.element_count, 1);
        assert_eq!(summary.inverted_count, 0);
        assert!(summary.max_condition_number.unwrap() >= 3.0 - 1e-12);
        assert_eq!(summary.worst_element_id, Some(3));
        assert!(summary.format_banner().contains("max cond 3.00"));
    }}
