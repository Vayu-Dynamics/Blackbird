// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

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

use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::time::Duration;

use blackbird_cad::document::CadDocument;
use blackbird_cad::document_kernel::AnalysisRecord;
use blackbird_cad::kernel::{discover_external_kernel, GeometryKernel};
use blackbird_core::cancel::CancelToken;
use blackbird_structures::failure::principal_stresses_pa;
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
    /// Smallest value in the field, in SI units (m for displacement, Pa for stress).
    pub min_si: f64,
    /// Largest value in the field, in SI units.
    pub max_si: f64,
    /// One value per Tet4 element in `BracketDisplayData::elements` order.
    /// For stress fields this is the element value itself. For displacement
    /// it is the mean of the magnitudes at the element's four nodes; the
    /// legend and min/max come from the nodal magnitude field.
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
}

impl FieldKind {
    pub const ALL: [FieldKind; 4] = [
        Self::DisplacementMagnitude,
        Self::VonMises,
        Self::MaxPrincipal,
        Self::MinPrincipal,
    ];

    pub fn index(self) -> usize {
        match self {
            Self::DisplacementMagnitude => 0,
            Self::VonMises => 1,
            Self::MaxPrincipal => 2,
            Self::MinPrincipal => 3,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::DisplacementMagnitude => "Displacement |u|",
            Self::VonMises => "von Mises stress",
            Self::MaxPrincipal => "Max principal stress",
            Self::MinPrincipal => "Min principal stress",
        }
    }

    pub fn short_label(self) -> &'static str {
        match self {
            Self::DisplacementMagnitude => "Displacement",
            Self::VonMises => "von Mises",
            Self::MaxPrincipal => "Max principal",
            Self::MinPrincipal => "Min principal",
        }
    }

    pub fn unit(self) -> &'static str {
        match self {
            Self::DisplacementMagnitude => "mm",
            Self::VonMises | Self::MaxPrincipal | Self::MinPrincipal => "MPa",
        }
    }

    /// Converts a value from SI (m or Pa) to the display unit of this field.
    pub fn to_display(self, si: f64) -> f64 {
        match self {
            Self::DisplacementMagnitude => si * 1.0e3,
            Self::VonMises | Self::MaxPrincipal | Self::MinPrincipal => si * 1.0e-6,
        }
    }

    /// Converts a value from the display unit back to SI.
    pub fn from_display(self, display: f64) -> f64 {
        match self {
            Self::DisplacementMagnitude => display * 1.0e-3,
            Self::VonMises | Self::MaxPrincipal | Self::MinPrincipal => display * 1.0e6,
        }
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
    pub material: String,
    pub node_count: usize,
    pub element_count: usize,
    pub solver: String,
    pub run_id: String,
}

/// Validated display data built from a saved workflow run.
#[derive(Debug, Clone)]
pub struct BracketDisplayData {
    pub document_name: String,
    pub material: String,
    /// Factor of safety from the stored `AnalysisRecord` (not recomputed here).
    pub safety_factor: Option<f64>,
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
    fields: [BracketField; 4],
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub bbox_diagonal_m: f64,
    pub auto_deformation_scale: f64,
    pub max_displacement_m: f64,
    pub max_von_mises_pa: f64,
    pub max_principal_pa: f64,
    pub min_principal_pa: f64,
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

        // Factor of safety: shown from the stored analysis record and checked
        // against the failure assessment saved with the same run.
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
        Ok(Self {
            document_name: document_name.to_string(),
            material: record.material.clone(),
            safety_factor: record.min_safety_factor_yield,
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
        })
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

/// Formats a display-unit value with its field unit (for example `3.5854 MPa`).
pub fn format_quantity(kind: FieldKind, display_value: f64) -> String {
    format!("{} {}", format_number(display_value), kind.unit())
}

fn resolve_results_path(doc_path: &Path, results_path: &str) -> PathBuf {
    let p = PathBuf::from(results_path);
    if p.is_absolute() {
        p
    } else {
        doc_path
            .parent()
            .filter(|parent| !parent.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."))
            .join(p)
    }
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
    /// Overlay the undeformed mesh wireframe.
    pub show_undeformed: bool,
    pub yaw: f32,
    pub pitch: f32,
    pub zoom: f32,
    pending: Option<Receiver<WorkerResult>>,
    running: bool,
    job_label: String,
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
            show_undeformed: false,
            yaw: 0.62,
            pitch: 0.42,
            zoom: 1.0,
            pending: None,
            running: false,
            job_label: String::new(),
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
        self.error = None;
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
        let mut show_undeformed = self.show_undeformed;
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
            ui.checkbox(&mut show_undeformed, "Undeformed wireframe");
        });

        let effective_scale = if auto_deformation {
            data.auto_deformation_scale * exaggeration.max(0.0) as f64
        } else {
            1.0
        };
        ui.label(
            egui::RichText::new(format!(
                "Field: {}   min {}   max {}   | deformation {} (real nodal |u|, 1 unit = {:.3} mm of display)",
                readout.field_label,
                format_quantity(choose_field, readout.legend_min_display),
                format_quantity(choose_field, readout.legend_max_display),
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
        let range = active.max_si - active.min_si;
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

        let deformed: Vec<[f64; 3]> = (0..data.nodes_m.len())
            .map(|i| data.deformed_node(i, effective_scale))
            .collect();
        let undeformed_proj: Vec<Pos2> = data.nodes_m.iter().map(|&p| project(p).0).collect();
        let deformed_proj: Vec<Pos2> = deformed.iter().map(|&p| project(p).0).collect();

        // Painter's algorithm: far triangles first.
        let mut tris: Vec<(f32, [Pos2; 3], Color32)> = Vec::with_capacity(data.surface_triangles.len());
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
            let t = if range > 0.0 {
                ((value - active.min_si) / range).clamp(0.0, 1.0) as f32
            } else {
                0.5
            };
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
            let d = {
                let p0 = project(deformed[n[0]]).1;
                let p1 = project(deformed[n[1]]).1;
                let p2 = project(deformed[n[2]]).1;
                (p0 + p1 + p2) / 3.0
            };
            tris.push((
                d,
                [deformed_proj[n[0]], deformed_proj[n[1]], deformed_proj[n[2]]],
                fill,
            ));
        }
        tris.sort_by(|a, b| a.0.total_cmp(&b.0));
        let edge = Color32::from_rgba_unmultiplied(6, 8, 12, 120);
        for (_, pts, fill) in &tris {
            painter.add(egui::Shape::convex_polygon(
                pts.to_vec(),
                *fill,
                Stroke::new(0.35, edge),
            ));
        }
        if show_undeformed {
            let wire = Color32::from_rgba_unmultiplied(213, 220, 230, 70);
            for tri in &data.surface_triangles {
                let n = tri.nodes;
                for (i, j) in [(n[0], n[1]), (n[1], n[2]), (n[2], n[0])] {
                    painter.line_segment(
                        [undeformed_proj[i], undeformed_proj[j]],
                        Stroke::new(0.7, wire),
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
            let rgba = map_scalar(0.5 * (t0 + t1), &ColorMap::Turbo);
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
            format_number(readout.legend_max_display),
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
                "{} boundary triangles - drag to orbit, wheel to zoom - min/max from computed field",
                data.surface_triangles.len()
            ),
            egui::FontId::monospace(10.0),
            tokens.text_muted,
        );

        // Commit local UI state only after all reads of `data` ended.
        self.selected_field = choose_field;
        self.auto_deformation = auto_deformation;
        self.exaggeration = exaggeration;
        self.show_undeformed = show_undeformed;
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
        assert_eq!(FieldKind::ALL.len(), 4);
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
            },
            nodes_m: vec![[0.0, 0.0, 0.0]],
            nodal_displacements_m: vec![[3.0e-6, 0.0, 0.0]],
            nodal_displacement_magnitudes_m: vec![3.0e-6],
            elements: vec![[0, 0, 0, 0]],
            element_ids: vec![0],
            surface_triangles: vec![],
            fields: [
                BracketField { kind: FieldKind::DisplacementMagnitude, min_si: 0.0, max_si: 3.0e-6, element_values: vec![3.0e-6] },
                BracketField { kind: FieldKind::VonMises, min_si: 0.0, max_si: 1.0e6, element_values: vec![1.0e6] },
                BracketField { kind: FieldKind::MaxPrincipal, min_si: 0.0, max_si: 2.0e6, element_values: vec![2.0e6] },
                BracketField { kind: FieldKind::MinPrincipal, min_si: -1.0e6, max_si: 0.0, element_values: vec![-1.0e6] },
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
}
