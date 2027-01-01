// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Exact CAD document recomputation through the geometry kernel worker, plus
//! the persisted engineering configuration (material, mesh, supports, loads
//! and result reference).
//!
//! The pure-Rust [`CadDocument::recompute`] evaluator is a preview mesh. This
//! module is the authority for exact geometry: every active feature runs as a
//! `bb-geom/1` request against an external OCCT/FreeCAD worker, outputs are
//! validated (solid count, validity flag, volume, STEP existence), and a
//! failed feature stops the recompute with a named error. The document is not
//! mutated, so the last valid shape stays intact and the caller can recover.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use blackbird_core::cancel::CancelToken;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::document::{
    resolve_edge_names, resolve_topological_names, CadDocument, CadFeature, CadOperation,
    DocumentError, EvaluatedShape, NameResolution, TopologyEdge, TopologyFace,
};
use crate::kernel::{
    BooleanOp, GeometryKernel, GeometryOperation, GeometryRequest, KernelError, KernelFace,
    KernelTopology, OutputSpec, TessellationOptions, TessellationProvenance,
};
use crate::picking::PickableTessellation;
use crate::topological_rebind::{rebind_faces_edges_after_rebuild, RebuildNamingReport};

pub const ENGINEERING_SCHEMA_VERSION: &str = "bb-engineering/1";

/// Largest accepted mesh size-field growth rate (§10.3). A growth rate is
/// the factor by which the target element size may increase per element
/// layer away from a refined region; values above 3 produce size jumps no
/// Tet4 mesher can grade smoothly, so they are refused by name instead of
/// silently producing a poor mesh.
pub const MESH_GROWTH_RATE_MAX: f64 = 3.0;

/// One local face refinement (§10.3): elements on the named persistent CAD
/// face target `target_size_m` instead of the global size.
///
/// Honest scope: the persisted name is a CAD face name. The Gmsh worker
/// only knows its own physical surface groups (`face_<tag>`), and the
/// CAD-face-to-group association is computed from a finished mesh, so a
/// single-pass workflow cannot resolve this name before meshing. The
/// structures workflow therefore refuses a non-empty list by name (see
/// `run_structural_workflow`) rather than silently ignoring it; the
/// step-mesh/worker plumbing accepts already-resolved group names for
/// callers that have them (e.g. a re-mesh after a first pass).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct LocalMeshRefinement {
    /// Persistent CAD face name (must resolve to a kernel face).
    pub face_name: String,
    /// Target element size on that face, in metres.
    pub target_size_m: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct MeshSettings {
    pub global_size_m: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_size_m: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_size_m: Option<f64>,
    #[serde(default = "default_element_family")]
    pub element_family: String,
    /// Size-field growth rate (§10.3): finite, `1.0 < growth_rate <= 3.0`.
    /// Additive: absent in documents written before Phase F2, and absent
    /// again on save when unset, so old documents stay byte-clean.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub growth_rate: Option<f64>,
    /// Refine from surface curvature (Gmsh `Mesh.MeshSizeFromCurvature`).
    /// Additive like `growth_rate`; `false` is not serialized.
    #[serde(default, skip_serializing_if = "is_false")]
    pub curvature_refinement: bool,
    /// Local per-face target sizes (§10.3). Additive; empty is not
    /// serialized. See [`LocalMeshRefinement`] for the resolution scope.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub local_refinements: Vec<LocalMeshRefinement>,
    /// Hard cap on produced volume elements (§10.6). `None` means the
    /// structures default budget applies at mesh time; a set value must
    /// be `> 0`. Additive; absent when unset.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_elements: Option<usize>,
    /// Hard cap on produced nodes (§10.6), same contract as
    /// `max_elements`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_nodes: Option<usize>,
    /// Element order: 1 = linear (Tet4), 2 = quadratic (Tet10 + Tri6
    /// boundary). Additive: absent in older documents means 1, and 1 is
    /// not serialized, so old documents stay byte-clean.
    #[serde(default = "default_element_order", skip_serializing_if = "is_element_order_one")]
    pub element_order: u8,
}

fn is_false(value: &bool) -> bool {
    !*value
}

fn default_element_order() -> u8 { 1 }
fn is_element_order_one(v: &u8) -> bool { *v == 1 }

fn default_element_family() -> String {
    "tet4".to_string()
}

impl MeshSettings {
    pub fn validate(&self) -> Result<(), DocumentError> {
        if !self.global_size_m.is_finite() || self.global_size_m <= 0.0 {
            return Err(engineering_err(
                "mesh.global_size_m",
                format!("must be finite and positive, got {}", self.global_size_m),
            ));
        }
        for (name, value) in [
            ("min_size_m", self.min_size_m),
            ("max_size_m", self.max_size_m),
        ] {
            if let Some(v) = value {
                if !v.is_finite() || v <= 0.0 {
                    return Err(engineering_err(
                        &format!("mesh.{name}"),
                        format!("must be finite and positive, got {v}"),
                    ));
                }
            }
        }
        if !matches!(self.element_order, 1 | 2) {
            return Err(engineering_err(
                "mesh.element_order",
                format!("must be 1 or 2, got {}", self.element_order),
            ));
        }
        if let (Some(min), Some(max)) = (self.min_size_m, self.max_size_m) {
            if min > max {
                return Err(engineering_err(
                    "mesh.min_size_m",
                    format!("min_size_m {min} is larger than max_size_m {max}"),
                ));
            }
        }
        if let Some(min) = self.min_size_m {
            if self.global_size_m < min {
                return Err(engineering_err(
                    "mesh.global_size_m",
                    format!(
                        "global_size_m {} is below min_size_m {min}",
                        self.global_size_m
                    ),
                ));
            }
        }
        if let Some(max) = self.max_size_m {
            if self.global_size_m > max {
                return Err(engineering_err(
                    "mesh.global_size_m",
                    format!(
                        "global_size_m {} is above max_size_m {max}",
                        self.global_size_m
                    ),
                ));
            }
        }
        if let Some(growth) = self.growth_rate {
            if !growth.is_finite() || growth <= 1.0 || growth > MESH_GROWTH_RATE_MAX {
                return Err(engineering_err(
                    "mesh.growth_rate",
                    format!("must be finite and in (1.0, {MESH_GROWTH_RATE_MAX}], got {growth}"),
                ));
            }
        }
        for (index, refinement) in self.local_refinements.iter().enumerate() {
            let field = format!("mesh.local_refinements[{index}]");
            if refinement.face_name.trim().is_empty() {
                return Err(engineering_err(
                    &format!("{field}.face_name"),
                    "face name must not be empty".into(),
                ));
            }
            if self.local_refinements[..index]
                .iter()
                .any(|earlier| earlier.face_name == refinement.face_name)
            {
                return Err(engineering_err(
                    &format!("{field}.face_name"),
                    format!(
                        "duplicate local refinement for face '{}'; keep one target size per face",
                        refinement.face_name
                    ),
                ));
            }
            let target = refinement.target_size_m;
            if !target.is_finite() || target <= 0.0 {
                return Err(engineering_err(
                    &format!("{field}.target_size_m"),
                    format!("must be finite and positive, got {target}"),
                ));
            }
            if let Some(min) = self.min_size_m {
                if target < min {
                    return Err(engineering_err(
                        &format!("{field}.target_size_m"),
                        format!("target_size_m {target} is below min_size_m {min}"),
                    ));
                }
            }
            if let Some(max) = self.max_size_m {
                if target > max {
                    return Err(engineering_err(
                        &format!("{field}.target_size_m"),
                        format!("target_size_m {target} is above max_size_m {max}"),
                    ));
                }
            }
        }
        for (name, cap) in [
            ("max_elements", self.max_elements),
            ("max_nodes", self.max_nodes),
        ] {
            if cap == Some(0) {
                return Err(engineering_err(
                    &format!("mesh.{name}"),
                    "resource cap must be > 0 when set".into(),
                ));
            }
        }
        if self.element_family != "tet4" {
            return Err(engineering_err(
                "mesh.element_family",
                format!(
                    "'{}' is not a supported volume element family; only 'tet4' is supported",
                    self.element_family
                ),
            ));
        }
        Ok(())
    }
}

fn default_force_direction() -> [f64; 3] {
    [0.0, 0.0, -1.0]
}

/// Explicit kind of a surface load applied to a persistent CAD face.
///
/// The kind names the physical unit so a load is never ambiguous between a
/// total force and a stress:
/// - `TotalForce` — total resultant force vector in newtons [N].
/// - `UniformPressure` — uniform pressure in pascals [Pa] (N/m²). Positive
///   pressure is compressive and acts **inward**, opposite the face's outward
///   normal.
/// - `Traction` — distributed surface traction in pascals [Pa] (N/m²) in
///   global coordinates, resolved into the global axes as given.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SurfaceLoadKind {
    TotalForce,
    UniformPressure,
    Traction,
}

impl SurfaceLoadKind {
    pub fn unit(&self) -> &'static str {
        match self {
            Self::TotalForce => "N",
            Self::UniformPressure => "Pa",
            Self::Traction => "Pa",
        }
    }
}

/// One surface load on one persistent CAD face, with its unit-bearing value.
///
/// [kind] selects which of the three value fields applies; the other fields
/// must be absent, so a load can never silently change type when a value is
/// edited.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct FaceLoadSpec {
    /// Persistent CAD face name (must resolve to a kernel face).
    pub face_name: String,
    pub kind: SurfaceLoadKind,
    /// Total resultant force vector in newtons [N] (kind = `total_force`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub total_force_n: Option<[f64; 3]>,
    /// Uniform pressure in pascals [Pa] (kind = `uniform_pressure`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pressure_pa: Option<f64>,
    /// Distributed traction vector in pascals [Pa] = N/m² (kind = `traction`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub traction_pa: Option<[f64; 3]>,
}

impl FaceLoadSpec {
    pub fn total_force(face_name: impl Into<String>, total_force_n: [f64; 3]) -> Self {
        Self {
            face_name: face_name.into(),
            kind: SurfaceLoadKind::TotalForce,
            total_force_n: Some(total_force_n),
            pressure_pa: None,
            traction_pa: None,
        }
    }

    pub fn uniform_pressure(face_name: impl Into<String>, pressure_pa: f64) -> Self {
        Self {
            face_name: face_name.into(),
            kind: SurfaceLoadKind::UniformPressure,
            total_force_n: None,
            pressure_pa: Some(pressure_pa),
            traction_pa: None,
        }
    }

    pub fn traction(face_name: impl Into<String>, traction_pa: [f64; 3]) -> Self {
        Self {
            face_name: face_name.into(),
            kind: SurfaceLoadKind::Traction,
            total_force_n: None,
            pressure_pa: None,
            traction_pa: Some(traction_pa),
        }
    }

    pub fn validate(&self, index: usize) -> Result<(), DocumentError> {
        if self.face_name.trim().is_empty() {
            return Err(engineering_err(
                &format!("structural.face_loads[{index}].face_name"),
                "face name must not be empty".into(),
            ));
        }
        let field = format!("structural.face_loads[{index}]");
        match self.kind {
            SurfaceLoadKind::TotalForce => {
                let Some(v) = self.total_force_n else {
                    return Err(engineering_err(
                        &format!("{field}.total_force_n"),
                        "kind 'total_force' requires a total_force_n vector in N".into(),
                    ));
                };
                if v.iter().any(|c| !c.is_finite()) {
                    return Err(engineering_err(
                        &format!("{field}.total_force_n"),
                        format!("total force vector must be finite, got {v:?}"),
                    ));
                }
                let mag = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
                if !mag.is_finite() || mag <= 0.0 {
                    return Err(engineering_err(
                        &format!("{field}.total_force_n"),
                        "total force vector must be non-zero".into(),
                    ));
                }
                if self.pressure_pa.is_some() || self.traction_pa.is_some() {
                    return Err(engineering_err(
                        &field,
                        "kind 'total_force' must not also carry pressure_pa or traction_pa".into(),
                    ));
                }
            }
            SurfaceLoadKind::UniformPressure => {
                let Some(p) = self.pressure_pa else {
                    return Err(engineering_err(
                        &format!("{field}.pressure_pa"),
                        "kind 'uniform_pressure' requires pressure_pa in Pa".into(),
                    ));
                };
                if !p.is_finite() {
                    return Err(engineering_err(
                        &format!("{field}.pressure_pa"),
                        format!("pressure must be finite, got {p}"),
                    ));
                }
                if p == 0.0 {
                    return Err(engineering_err(
                        &format!("{field}.pressure_pa"),
                        "pressure must be non-zero; remove the load instead of a zero-pressure load"
                            .into(),
                    ));
                }
                if self.total_force_n.is_some() || self.traction_pa.is_some() {
                    return Err(engineering_err(
                        &field,
                        "kind 'uniform_pressure' must not also carry total_force_n or traction_pa"
                            .into(),
                    ));
                }
            }
            SurfaceLoadKind::Traction => {
                let Some(t) = self.traction_pa else {
                    return Err(engineering_err(
                        &format!("{field}.traction_pa"),
                        "kind 'traction' requires traction_pa in Pa (N/m^2)".into(),
                    ));
                };
                if t.iter().any(|c| !c.is_finite()) {
                    return Err(engineering_err(
                        &format!("{field}.traction_pa"),
                        format!("traction vector must be finite, got {t:?}"),
                    ));
                }
                let mag = (t[0] * t[0] + t[1] * t[1] + t[2] * t[2]).sqrt();
                if !mag.is_finite() || mag <= 0.0 {
                    return Err(engineering_err(
                        &format!("{field}.traction_pa"),
                        "traction vector must be non-zero".into(),
                    ));
                }
                if self.total_force_n.is_some() || self.pressure_pa.is_some() {
                    return Err(engineering_err(
                        &field,
                        "kind 'traction' must not also carry total_force_n or pressure_pa".into(),
                    ));
                }
            }
        }
        Ok(())
    }
}

/// Boundary conditions attached to persistent CAD face names. The workflow
/// resolves each name to the mapped mesh node set; an unresolved name is an
/// error, never an arbitrary node.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct StructuralSetup {
    #[serde(default)]
    pub fixed_face_names: Vec<String>,
    #[serde(default)]
    pub force_face_name: Option<String>,
    #[serde(default = "default_force_direction")]
    pub force_direction: [f64; 3],
    #[serde(default)]
    pub force_magnitude_n: f64,
    /// Explicit surface loads with named units (see [FaceLoadSpec]). Additive
    /// and skipped when empty so existing documents keep their hash.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub face_loads: Vec<FaceLoadSpec>,
}

impl StructuralSetup {
    pub fn validate(&self) -> Result<(), DocumentError> {
        if self.fixed_face_names.iter().any(|n| n.trim().is_empty()) {
            return Err(engineering_err(
                "structural.fixed_face_names",
                "face names must not be empty".into(),
            ));
        }
        if self.force_face_name.is_some() {
            if !self.force_magnitude_n.is_finite() || self.force_magnitude_n <= 0.0 {
                return Err(engineering_err(
                    "structural.force_magnitude_n",
                    format!(
                        "a force load needs finite positive magnitude, got {}",
                        self.force_magnitude_n
                    ),
                ));
            }
            let n = self
                .force_direction
                .iter()
                .map(|v| v * v)
                .sum::<f64>()
                .sqrt();
            if !n.is_finite() || n <= 0.0 || self.force_direction.iter().any(|v| !v.is_finite()) {
                return Err(engineering_err(
                    "structural.force_direction",
                    "direction must be a finite non-zero vector".into(),
                ));
            }
        }
        for (index, load) in self.face_loads.iter().enumerate() {
            load.validate(index)?;
        }
        Ok(())
    }
}

/// Reference to the last structural result stored beside the document.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AnalysisRecord {
    pub run_id: String,
    pub solver: String,
    pub material: String,
    pub mesh_size_m: f64,
    pub node_count: usize,
    pub element_count: usize,
    pub max_displacement_m: f64,
    pub max_von_mises_pa: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_safety_factor_yield: Option<f64>,
    pub reaction_sum_n: [f64; 3],
    pub applied_load_sum_n: [f64; 3],
    pub results_hash: String,
    /// Path to the full result JSON relative to the document file, when saved.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub results_path: Option<String>,
    /// Identity of the input that produced this record (slice 07 §5.2):
    /// the same hashes the results-file provenance carries, persisted in
    /// the document so freshness survives save/reopen without loading the
    /// results file. Additive: legacy records have no binding and read
    /// `Unverified`, never current.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub binding: Option<AnalysisBinding>,
}

/// Input identity bound to an [`AnalysisRecord`] at run time.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AnalysisBinding {
    /// [`CadDocument::document_hash`] with `engineering.last_analysis`
    /// cleared (see [`AnalysisRecord::document_hash_for`]), so recording
    /// the result does not stale itself; any geometry/setup edit does.
    pub document_hash: String,
    /// Exact kernel body hash when reported, else `None` — never invented.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body_hash: Option<String>,
    /// Part the analysis ran on.
    pub part_id: String,
    /// Hash of (material record, mesh settings, structural setup) when it
    /// could be computed; `None` is recorded, not fabricated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engineering_setup_hash: Option<String>,
    /// Hash of the exact solver scene (mesh + BCs + loads): the input hash.
    pub solver_scene_hash: String,
    /// Results hash duplicated from the record so a hand-edit of either
    /// copy is detectable as an inconsistency, not a silent rebind.
    pub results_hash: String,
}

/// Freshness of a persisted [`AnalysisRecord`] against the live document
/// (slice 14 invariants I4/I5: absent ⇒ Unverified, mismatch ⇒ Stale with
/// named reasons, green only for Current).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AnalysisFreshness {
    NoAnalysis,
    Current,
    Stale { reasons: Vec<String> },
    Unverified { missing: Vec<String> },
}

impl AnalysisRecord {
    /// The document hash a binding is recorded against: the document with
    /// `engineering.last_analysis` cleared. Single normalisation shared
    /// with the structures provenance writer; callers checking freshness
    /// must hash through this, never the raw document.
    pub fn document_hash_for(doc: &CadDocument) -> String {
        let mut normalised = doc.clone();
        if let Some(engineering) = &mut normalised.engineering {
            engineering.last_analysis = None;
        }
        normalised.document_hash()
    }

    /// Judge this record against the current document. Legacy records
    /// (no binding), empty hashes, and a binding whose results hash
    /// disagrees with the record's are `Unverified` (fail closed);
    /// a document-hash mismatch is `Stale` naming
    /// the axis. String equality alone never yields `Current` unless
    /// the live document re-hashes to the bound value.
    pub fn freshness_for(&self, doc: &CadDocument) -> AnalysisFreshness {
        let Some(binding) = &self.binding else {
            return AnalysisFreshness::Unverified {
                missing: vec!["binding (legacy record: input identity not recorded)".into()],
            };
        };
        let mut missing = Vec::new();
        for (field, value) in [
            ("binding.document_hash", &binding.document_hash),
            ("binding.part_id", &binding.part_id),
            ("binding.solver_scene_hash", &binding.solver_scene_hash),
            ("binding.results_hash", &binding.results_hash),
            ("results_hash", &self.results_hash),
        ] {
            if value.trim().is_empty() {
                missing.push(format!("{field} is empty"));
            }
        }
        if binding.results_hash != self.results_hash {
            missing.push(
                "binding.results_hash does not match record results_hash".into(),
            );
        }
        if !missing.is_empty() {
            return AnalysisFreshness::Unverified { missing };
        }
        let mut reasons = Vec::new();
        if binding.document_hash != Self::document_hash_for(doc) {
            reasons.push(
                "document changed since the recorded analysis (document_hash differs)".into(),
            );
        }
        if reasons.is_empty() {
            AnalysisFreshness::Current
        } else {
            AnalysisFreshness::Stale { reasons }
        }
    }
}

impl CadDocument {
    /// Freshness of the persisted `last_analysis` record against this
    /// document, without loading any results file. `NoAnalysis` when no
    /// record is stored; legacy records are `Unverified`, never current.
    pub fn analysis_freshness(&self) -> AnalysisFreshness {
        match self
            .engineering
            .as_ref()
            .and_then(|engineering| engineering.last_analysis.as_ref())
        {
            Some(record) => record.freshness_for(self),
            None => AnalysisFreshness::NoAnalysis,
        }
    }
}

/// Engineering configuration attached to the CAD document.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct EngineeringModel {
    pub schema_version: String,
    /// Material name in `materials/` (for example `Al 7075-T6`).
    pub material: Option<String>,
    pub mesh: Option<MeshSettings>,
    pub structural: Option<StructuralSetup>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_analysis: Option<AnalysisRecord>,
}

impl EngineeringModel {
    pub fn validate(&self) -> Result<(), DocumentError> {
        if self.schema_version != ENGINEERING_SCHEMA_VERSION {
            return Err(DocumentError::InvalidParameter {
                name: "engineering.schema_version".into(),
                message: format!(
                    "unsupported engineering schema '{}' (expected '{ENGINEERING_SCHEMA_VERSION}')",
                    self.schema_version
                ),
            });
        }
        if let Some(material) = &self.material {
            if material.trim().is_empty() {
                return Err(engineering_err(
                    "engineering.material",
                    "must not be empty".into(),
                ));
            }
        }
        if let Some(mesh) = &self.mesh {
            mesh.validate()?;
        }
        if let Some(structural) = &self.structural {
            structural.validate()?;
        }
        if let Some(record) = &self.last_analysis {
            for (field, value) in [
                ("max_displacement_m", record.max_displacement_m),
                ("max_von_mises_pa", record.max_von_mises_pa),
            ] {
                if !value.is_finite() || value < 0.0 {
                    return Err(engineering_err(
                        &format!("last_analysis.{field}"),
                        format!("must be finite and non-negative, got {value}"),
                    ));
                }
            }
            if record.mesh_size_m <= 0.0 || !record.mesh_size_m.is_finite() {
                return Err(engineering_err(
                    "last_analysis.mesh_size_m",
                    format!("must be finite and positive, got {}", record.mesh_size_m),
                ));
            }
            if let Some(binding) = &record.binding {
                for (field, value) in [
                    ("binding.document_hash", &binding.document_hash),
                    ("binding.part_id", &binding.part_id),
                    ("binding.solver_scene_hash", &binding.solver_scene_hash),
                    ("binding.results_hash", &binding.results_hash),
                ] {
                    if value.trim().is_empty() {
                        return Err(engineering_err(
                            &format!("last_analysis.{field}"),
                            "must not be empty when a binding is recorded".into(),
                        ));
                    }
                }
                if binding.results_hash != record.results_hash {
                    return Err(engineering_err(
                        "last_analysis.binding.results_hash",
                        "does not match last_analysis.results_hash".into(),
                    ));
                }
            }
            if let Some(sf) = record.min_safety_factor_yield {
                if !sf.is_finite() || sf < 0.0 {
                    return Err(engineering_err(
                        "last_analysis.min_safety_factor_yield",
                        format!("must be finite and non-negative, got {sf}"),
                    ));
                }
            }
        }
        Ok(())
    }
}

fn engineering_err(field: &str, message: String) -> DocumentError {
    DocumentError::InvalidParameter {
        name: field.into(),
        message,
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ExactFeatureStatus {
    pub feature_id: String,
    pub feature_name: String,
    pub operation: String,
    /// `evaluated`, `suppressed`, `rolled_back` or `datum`.
    pub status: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detail: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kernel_operation: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_path: Option<String>,
}

/// Result of an exact recomputation. The STEP file and tessellated surface
/// are derived from the kernel worker, never from the preview evaluator.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ExactRecomputeReport {
    pub part_id: String,
    pub statuses: Vec<ExactFeatureStatus>,
    pub active_feature_count: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shape: Option<EvaluatedShape>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub topology: Option<KernelTopology>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_path: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body_hash: Option<String>,
    /// Triangle-to-kernel-face provenance for `shape` (plan 12H §7.1),
    /// present only when the kernel reported it *and* it bound cleanly to
    /// this report's topology and triangle count. `None` is the explicit
    /// unavailable state: viewport face picking refuses by name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tessellation_provenance: Option<TessellationProvenance>,
    /// Persistent-name resolution against the final kernel topology.
    #[serde(default)]
    pub names: Vec<NameResolution>,
    pub backend: String,
}

/// Signature tolerances for binding tessellation provenance to the feature
/// topology. The tessellation is produced from a STEP reload of the same
/// solid, so matching faces agree to numerical noise; anything looser would
/// risk binding a triangle to the wrong face.
pub const PROVENANCE_AREA_REL_TOLERANCE: f64 = 1e-6;
pub const PROVENANCE_CENTROID_TOLERANCE_M: f64 = 1e-6;
pub const PROVENANCE_NORMAL_MIN_DOT: f64 = 1.0 - 1e-6;

/// Returns the provenance to carry on the report: `Ok(Some)` bound,
/// `Ok(None)` when the kernel reported none (explicit unavailable), or
/// `Err(reason)` when reported provenance does not bind to this shape /
/// topology and must be dropped rather than trusted.
fn bind_tessellation_provenance(
    tess_response: &crate::kernel::GeometryResponse,
    topology: &KernelTopology,
    loaded_triangles: usize,
) -> Result<Option<TessellationProvenance>, String> {
    let Some(provenance) = &tess_response.tessellation_provenance else {
        return Ok(None);
    };
    if provenance.triangle_face_ids.len() != loaded_triangles {
        return Err(format!(
            "{} provenance face ids for {loaded_triangles} loaded triangles",
            provenance.triangle_face_ids.len()
        ));
    }
    let Some(tess_topology) = &tess_response.topology else {
        return Err("kernel reported provenance without its topology".into());
    };
    if tess_topology.faces.len() != topology.faces.len() {
        return Err(format!(
            "tessellation topology has {} faces, feature topology has {}",
            tess_topology.faces.len(),
            topology.faces.len()
        ));
    }
    for tess_face in &tess_topology.faces {
        let Some(face) = topology
            .faces
            .iter()
            .find(|face| face.kernel_id == tess_face.kernel_id)
        else {
            return Err(format!(
                "tessellation face id {} is not in the feature topology",
                tess_face.kernel_id
            ));
        };
        let area_scale = face.area_m2.abs().max(tess_face.area_m2.abs());
        if area_scale == 0.0
            || (face.area_m2 - tess_face.area_m2).abs() > PROVENANCE_AREA_REL_TOLERANCE * area_scale
        {
            return Err(format!(
                "face {} area differs between tessellation and feature topology ({} vs {} m2)",
                face.kernel_id, tess_face.area_m2, face.area_m2
            ));
        }
        let centroid_gap = (0..3)
            .map(|axis| (face.centroid_m[axis] - tess_face.centroid_m[axis]).powi(2))
            .sum::<f64>()
            .sqrt();
        if centroid_gap > PROVENANCE_CENTROID_TOLERANCE_M {
            return Err(format!(
                "face {} centroid differs by {centroid_gap} m between tessellation and feature topology",
                face.kernel_id
            ));
        }
        let normal_dot: f64 = (0..3)
            .map(|axis| face.normal[axis] * tess_face.normal[axis])
            .sum();
        if normal_dot < PROVENANCE_NORMAL_MIN_DOT {
            return Err(format!(
                "face {} normal differs between tessellation and feature topology (dot {normal_dot})",
                face.kernel_id
            ));
        }
    }
    Ok(Some(provenance.clone()))
}

fn feature_status(
    feature: &CadFeature,
    state: &str,
    detail: Option<String>,
    kernel_operation: Option<String>,
    step_path: Option<String>,
) -> ExactFeatureStatus {
    ExactFeatureStatus {
        feature_id: feature.id.clone(),
        feature_name: feature.name.clone(),
        operation: feature.op.kind_name().to_string(),
        status: state.to_string(),
        detail,
        kernel_operation,
        step_path,
    }
}

impl ExactRecomputeReport {
    /// The display tessellation as a pickable surface, stamped with this
    /// report's part id and `body_hash` as geometry revision. `None` when
    /// the report carries no shape or no revision stamp; provenance may
    /// still be absent inside, in which case picking refuses by name.
    pub fn pickable_tessellation(&self) -> Option<PickableTessellation> {
        let shape = self.shape.as_ref()?;
        let geometry_revision = self.body_hash.clone()?;
        Some(PickableTessellation {
            part_id: self.part_id.clone(),
            geometry_revision,
            positions_m: shape.positions_m.clone(),
            triangles: shape.triangles.clone(),
            provenance: self.tessellation_provenance.clone(),
        })
    }
}

impl CadDocument {
    /// Returns the exact-kernel faces as document topological faces for
    /// persistent-name matching.
    pub fn kernel_faces_as_topology(topology: &KernelTopology) -> Vec<TopologyFace> {
        topology
            .faces
            .iter()
            .map(|face| TopologyFace {
                rebuild_id: format!("F{}", face.kernel_id),
                known_name: None,
                area_m2: face.area_m2,
                centroid_m: face.centroid_m,
                normal: face.normal,
                adjacent_faces: face.adjacent_face_ids.len(),
                feature_id: None,
            })
            .collect()
    }

    /// Returns the exact-kernel edges as document topological edges for
    /// persistent edge-name matching. Rebuild ids are `E<kernel_id>`.
    pub fn kernel_edges_as_topology(topology: &KernelTopology) -> Vec<TopologyEdge> {
        topology
            .edges
            .iter()
            .map(|edge| TopologyEdge {
                rebuild_id: format!("E{}", edge.kernel_id),
                curve_type: edge.curve_type.clone(),
                length_m: edge.length_m,
                midpoint_m: edge.midpoint_m,
                tangent: edge.tangent,
                adjacent_faces: edge.face_ids.len(),
                feature_id: None,
            })
            .collect()
    }

    /// Recomputes one part through the exact geometry kernel.
    ///
    /// `out_dir` holds the generated STEP, tessellation and per-feature
    /// outputs; it must be a directory the caller keeps for as long as the
    /// STEP path is referenced. The document is read-only here: a kernel
    /// error returns before any document mutation, so the previous valid
    /// document and its last STEP stay usable.
    #[allow(clippy::needless_late_init)] // every supported match arm assigns `op` before it is read
    pub fn recompute_exact(
        &self,
        part_id: &str,
        kernel: &dyn GeometryKernel,
        out_dir: &Path,
        cancel: &CancelToken,
    ) -> Result<ExactRecomputeReport, DocumentError> {
        let part = self.part(part_id)?;
        part.validate()?;
        let limit = part.active_limit()?;
        std::fs::create_dir_all(out_dir).map_err(|e| DocumentError::Evaluation {
            feature: "workspace".into(),
            message: format!("could not create '{}': {e}", out_dir.display()),
        })?;

        let info = kernel.info();
        let probe = kernel.probe(cancel).map_err(|e| exact_err("probe", &e))?;
        let caps = &probe.capabilities;

        let mut statuses: Vec<ExactFeatureStatus> = Vec::new();
        let mut active = 0usize;
        let mut current_step: Option<PathBuf> = None;
        let mut current_topology: Option<KernelTopology> = None;
        let mut feature_steps: BTreeMap<String, PathBuf> = BTreeMap::new();
        let mut prefix_hasher = Sha256::new();
        prefix_hasher.update(info.backend.as_bytes());
        prefix_hasher.update(
            probe
                .health
                .backend_version
                .as_deref()
                .unwrap_or("unknown")
                .as_bytes(),
        );
        prefix_hasher.update([0u8]);
        let mut cache_broken = false;

        for (index, feature) in part.features.iter().enumerate() {
            let op_name = feature.op.kind_name();
            if index >= limit {
                statuses.push(feature_status(feature, "rolled_back", None, None, None));
                continue;
            }
            if feature.suppressed {
                statuses.push(feature_status(feature, "suppressed", None, None, None));
                continue;
            }
            if matches!(
                feature.op,
                CadOperation::DatumPlane { .. }
                    | CadOperation::DatumAxis { .. }
                    | CadOperation::DatumPoint { .. }
            ) {
                statuses.push(feature_status(feature, "datum", None, None, None));
                continue;
            }
            match &feature.op {
                CadOperation::SurfaceExtrude { .. }
                | CadOperation::SurfaceRevolve { .. }
                | CadOperation::SurfaceSweep { .. }
                | CadOperation::SurfaceLoft { .. } => {
                    return Err(DocumentError::UnsupportedFeature {
                        feature: feature.id.clone(),
                        op: op_name.to_string(),
                        status: "design-only".into(),
                        detail: "surface operations are not implemented by the exact kernel".into(),
                    });
                }
                _ => {}
            }

            let step_path = out_dir.join(format!("{}-{}.step", feature.id, op_name));
            let mut request_id = format!("{}-{}-{}", part.id, feature.id, index);
            let op: Option<GeometryOperation>;

            match &feature.op {
                CadOperation::Box {
                    width_m,
                    height_m,
                    depth_m,
                } => {
                    op = Some(GeometryOperation::MakeBox {
                        width_m: *width_m,
                        height_m: *height_m,
                        depth_m: *depth_m,
                    });
                }
                CadOperation::Cylinder { radius_m, height_m } => {
                    op = Some(GeometryOperation::MakeCylinder {
                        radius_m: *radius_m,
                        height_m: *height_m,
                    });
                }
                CadOperation::Extrude {
                    polygon_xy,
                    depth_m,
                    symmetric,
                } => {
                    op = Some(GeometryOperation::ExtrudeProfile {
                        profile_xy_m: polygon_xy.clone(),
                        depth_m: *depth_m,
                        symmetric: *symmetric,
                    });
                }
                CadOperation::ExtrudeWire {
                    segments,
                    depth_m,
                    symmetric,
                    frame,
                } => {
                    op = Some(GeometryOperation::ExtrudeWire {
                        segments: kernel_wire_segments(segments),
                        depth_m: *depth_m,
                        symmetric: *symmetric,
                        frame: *frame,
                    });
                }
                CadOperation::PocketWireAt {
                    segments,
                    depth_m,
                    through_all,
                } => {
                    let base = require_current(&current_step, feature, "pocket_wire_at")?;
                    op = Some(GeometryOperation::PocketWire {
                        base_step: path_string(base),
                        segments: kernel_wire_segments(segments),
                        depth_m: *depth_m,
                        through_all: *through_all,
                    });
                }
                CadOperation::PocketAt {
                    polygon_xy,
                    depth_m,
                    through_all,
                } => {
                    let base = require_current(&current_step, feature, "pocket")?;
                    op = Some(GeometryOperation::Pocket {
                        base_step: path_string(base),
                        profile_xy_m: polygon_xy.clone(),
                        depth_m: *depth_m,
                        through_all: *through_all,
                    });
                }
                CadOperation::HoleAt {
                    center_xy_m,
                    diameter_m,
                    depth_m,
                    through_all,
                } => {
                    let base = require_current(&current_step, feature, "hole")?;
                    op = Some(GeometryOperation::Hole {
                        base_step: path_string(base),
                        center_xy_m: *center_xy_m,
                        diameter_m: *diameter_m,
                        depth_m: *depth_m,
                        through_all: *through_all,
                    });
                }
                CadOperation::Boolean { mode, tool_feature } => {
                    // Base is the first dependency that is not the tool feature
                    // (or the current solid when no base dependency is named).
                    let base_dep = feature
                        .dependencies
                        .iter()
                        .find(|d| *d != tool_feature)
                        .and_then(|d| feature_steps.get(d).cloned());
                    let base: PathBuf = match base_dep {
                        Some(path) => path,
                        None => require_current(&current_step, feature, "boolean")?.clone(),
                    };
                    let tool_path = feature_steps.get(tool_feature).cloned().ok_or_else(|| {
                        DocumentError::Evaluation {
                            feature: feature.id.clone(),
                            message: format!(
                                "boolean tool feature '{tool_feature}' has no exact solid; it must be an earlier active primitive/extrude feature"
                            ),
                        }
                    })?;
                    let mode = match mode.as_str() {
                        "union" => BooleanOp::Union,
                        "cut" => BooleanOp::Cut,
                        "intersect" => BooleanOp::Intersect,
                        other => {
                            return Err(DocumentError::InvalidFeatureParameter {
                                feature: feature.id.clone(),
                                field: "mode".into(),
                                message: format!("unknown boolean mode '{other}'"),
                            })
                        }
                    };
                    op = Some(GeometryOperation::Boolean {
                        mode,
                        base_step: path_string(&base),
                        tool_step: path_string(&tool_path),
                    });
                }
                CadOperation::Fillet { radius_m, .. } => {
                    let base = require_current(&current_step, feature, "fillet")?;
                    op = Some(GeometryOperation::Fillet {
                        input_step: path_string(base),
                        radius_m: *radius_m,
                        edge_ids: None,
                    });
                }
                CadOperation::Chamfer { distance_m } => {
                    let base = require_current(&current_step, feature, "chamfer")?;
                    op = Some(GeometryOperation::Chamfer {
                        input_step: path_string(base),
                        distance_m: *distance_m,
                        edge_ids: None,
                    });
                }
                CadOperation::Shell { thickness_m } => {
                    let base = require_current(&current_step, feature, "shell")?;
                    op = Some(GeometryOperation::Shell {
                        input_step: path_string(base),
                        thickness_m: *thickness_m,
                        opening_face_ids: None,
                    });
                }
                CadOperation::Transform {
                    translate_m,
                    rotate_deg,
                    scale,
                } => {
                    let base = require_current(&current_step, feature, "transform")?;
                    op = Some(GeometryOperation::TransformSolid {
                        input_step: path_string(base),
                        translate_m: *translate_m,
                        rotate_deg: *rotate_deg,
                        scale: *scale,
                    });
                }
                CadOperation::Mirror { axis } => {
                    let base = require_current(&current_step, feature, "mirror")?;
                    let plane = match axis.as_str() {
                        "xy" | "z" => "xy",
                        "xz" | "y" => "xz",
                        "yz" | "x" => "yz",
                        other => {
                            return Err(DocumentError::InvalidFeatureParameter {
                                feature: feature.id.clone(),
                                field: "axis".into(),
                                message: format!(
                                    "mirror axis '{other}' is not one of x, y, z, xy, xz, yz"
                                ),
                            })
                        }
                    };
                    op = Some(GeometryOperation::MirrorSolid {
                        input_step: path_string(base),
                        plane: plane.to_string(),
                    });
                }
                CadOperation::LinearPattern { count, spacing_x_m } => {
                    let base = require_current(&current_step, feature, "linear pattern")?;
                    op = Some(GeometryOperation::LinearPatternSolid {
                        input_step: path_string(base),
                        count: *count,
                        spacing_m: [*spacing_x_m, 0.0, 0.0],
                    });
                }
                CadOperation::Revolve {
                    radius_m,
                    height_m,
                    ..
                } => {
                    op = Some(GeometryOperation::RevolveProfile {
                        profile_xy_m: vec![
                            [0.0, 0.0],
                            [*radius_m, 0.0],
                            [*radius_m, *height_m],
                            [0.0, *height_m],
                        ],
                        axis_origin_m: [0.0, 0.0, 0.0],
                        axis_dir: [0.0, 1.0, 0.0],
                        angle_deg: 360.0,
                    });
                }
                CadOperation::Loft { sections } => {
                    op = Some(GeometryOperation::LoftProfiles {
                        profiles: sections.clone(),
                        ruled: true,
                    });
                }
                CadOperation::Sweep {
                    profile_xy,
                    path_xy,
                } => {
                    let spine_points_m: Vec<[f64; 3]> =
                        path_xy.iter().map(|&[x, y]| [x, 0.0, y]).collect();
                    op = Some(GeometryOperation::SweepProfile {
                        profile_xy_m: profile_xy.clone(),
                        spine_points_m,
                    });
                }
                CadOperation::Draft { angle_deg } => {
                    let base = require_current(&current_step, feature, "draft")?;
                    op = Some(GeometryOperation::DraftSolid {
                        input_step: path_string(base),
                        angle_deg: *angle_deg,
                        neutral_origin_m: [0.0, 0.0, 0.0],
                        neutral_normal: [0.0, 0.0, 1.0],
                        pull_dir: [0.0, 0.0, 1.0],
                        face_ids: None,
                    });
                }
                CadOperation::Slot { length_m, width_m } => {
                    use crate::kernel::protocol::WireSegment as KerWire;
                    let base = require_current(&current_step, feature, "slot")?;
                    let r = 0.5 * width_m;
                    let half_straight = (0.5 * length_m - r).max(0.0);
                    let segments = if half_straight > 1e-9 {
                        vec![
                            KerWire::Line {
                                start: [-half_straight, -r],
                                end: [half_straight, -r],
                            },
                            KerWire::Arc {
                                center: [half_straight, 0.0],
                                radius_m: r,
                                start_deg: 270.0,
                                end_deg: 90.0,
                            },
                            KerWire::Line {
                                start: [half_straight, r],
                                end: [-half_straight, r],
                            },
                            KerWire::Arc {
                                center: [-half_straight, 0.0],
                                radius_m: r,
                                start_deg: 90.0,
                                end_deg: 270.0,
                            },
                        ]
                    } else {
                        vec![KerWire::Circle {
                            center: [0.0, 0.0],
                            radius_m: r,
                        }]
                    };
                    op = Some(GeometryOperation::PocketWire {
                        base_step: path_string(base),
                        segments,
                        depth_m: 0.0,
                        through_all: true,
                    });
                }
                CadOperation::Rib {
                    thickness_m,
                    height_m,
                } => {
                    let half_t = 0.5 * thickness_m;
                    op = Some(GeometryOperation::ExtrudeProfile {
                        profile_xy_m: vec![
                            [-half_t, -half_t],
                            [half_t, -half_t],
                            [half_t, half_t],
                            [-half_t, half_t],
                        ],
                        depth_m: *height_m,
                        symmetric: false,
                    });
                }
                CadOperation::Groove { radius_m, width_m } => {
                    let base = require_current(&current_step, feature, "groove")?;
                    let half_w = 0.5 * width_m;
                    op = Some(GeometryOperation::Pocket {
                        base_step: path_string(base),
                        profile_xy_m: vec![
                            [-*radius_m, -half_w],
                            [*radius_m, -half_w],
                            [*radius_m, half_w],
                            [-*radius_m, half_w],
                        ],
                        depth_m: half_w,
                        through_all: false,
                    });
                }
                other => {
                    return Err(DocumentError::UnsupportedFeature {
                        feature: feature.id.clone(),
                        op: op_name.to_string(),
                        status: "design-only".into(),
                        detail: format!(
                            "exact kernel has no bb-geom/1 operation for '{}'; use Box, Cylinder, Extrude, ExtrudeWire, PocketAt, PocketWireAt, HoleAt, Boolean, Fillet, Chamfer, Shell, Transform, Mirror, LinearPattern, Revolve, Loft, Sweep, Draft, Slot, Rib or Groove",
                            other.kind_name()
                        ),
                    });
                }
            }

            let kernel_op = op.expect("every supported branch sets an operation");
            let op_name_kernel = kernel_op.name().to_string();
            if !caps.supports_operation(&kernel_op) {
                return Err(DocumentError::Evaluation {
                    feature: feature.id.clone(),
                    message: format!(
                        "geometry backend '{}' does not support operation '{op_name_kernel}' needed by feature '{}'",
                        info.backend, feature.id
                    ),
                });
            }
            // Cumulative SHA-256 prefix hash: if this feature and every upstream
            // dependency are unchanged and the cached STEP + topology sidecar
            // exist and validate, skip invoking the exact geometry kernel.
            let op_json = serde_json::to_vec(&kernel_op).map_err(|e| DocumentError::Evaluation {
                feature: feature.id.clone(),
                message: format!("serializing kernel op for prefix cache: {e}"),
            })?;
            prefix_hasher.update(feature.id.as_bytes());
            prefix_hasher.update([0u8]);
            prefix_hasher.update(&op_json);
            prefix_hasher.update([0u8]);
            let prefix_hash: String = prefix_hasher
                .clone()
                .finalize()
                .iter()
                .map(|b| format!("{b:02x}"))
                .collect();
            let sidecar_path = out_dir.join(format!("{}-{}.cache.json", feature.id, op_name));
            if !cache_broken && step_path.exists() && sidecar_path.exists() {
                if let Ok(raw) = std::fs::read_to_string(&sidecar_path) {
                    #[derive(serde::Deserialize)]
                    struct PrefixCacheEntry {
                        prefix_hash: String,
                        op_name: String,
                        topology: KernelTopology,
                    }
                    if let Ok(entry) = serde_json::from_str::<PrefixCacheEntry>(&raw) {
                        if entry.prefix_hash == prefix_hash
                            && entry.op_name == op_name_kernel
                            && entry.topology.valid
                            && entry.topology.solid_count > 0
                            && entry.topology.volume_m3.is_finite()
                            && entry.topology.volume_m3 > 0.0
                        {
                            feature_steps.insert(feature.id.clone(), step_path.clone());
                            current_step = Some(step_path.clone());
                            current_topology = Some(entry.topology);
                            statuses.push(feature_status(
                                feature,
                                "cached",
                                None,
                                Some(op_name_kernel),
                                Some(path_string(&step_path)),
                            ));
                            active += 1;
                            continue;
                        }
                    }
                }
            }
            cache_broken = true;
            let mut request = GeometryRequest::new(std::mem::take(&mut request_id), kernel_op);
            request.output = OutputSpec {
                step_path: Some(path_string(&step_path)),
                stl_path: None,
            };
            // PLAN_55 P2: remove stale STEP so existence proves this run wrote it.
            match std::fs::remove_file(&step_path) {
                Ok(()) => {}
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                Err(e) => {
                    return Err(DocumentError::Evaluation {
                        feature: feature.id.clone(),
                        message: format!(
                            "could not clear stale STEP '{}': {e}",
                            step_path.display()
                        ),
                    })
                }
            }
            let response = kernel
                .execute(&request, cancel)
                .map_err(|e| exact_err(&feature.id, &e))?;
            response
                .validate_for(&request)
                .map_err(|e| exact_err(&feature.id, &e))?;
            let topology = response.topology.clone().ok_or_else(|| DocumentError::Evaluation {
                feature: feature.id.clone(),
                message: format!(
                    "backend '{}' returned no boundary topology for '{op_name_kernel}'; solid validity and persistent naming cannot be verified",
                    info.backend
                ),
            })?;
            if !topology.valid {
                return Err(DocumentError::Evaluation {
                    feature: feature.id.clone(),
                    message: format!(
                        "kernel reported an invalid solid after '{op_name_kernel}' (solid_count={})",
                        topology.solid_count
                    ),
                });
            }
            if topology.solid_count == 0 {
                return Err(DocumentError::Evaluation {
                    feature: feature.id.clone(),
                    message: format!(
                        "kernel operation '{op_name_kernel}' produced no solid (empty result refused)"
                    ),
                });
            }
            if !(topology.volume_m3.is_finite() && topology.volume_m3 > 0.0) {
                return Err(DocumentError::Evaluation {
                    feature: feature.id.clone(),
                    message: format!(
                        "kernel operation '{op_name_kernel}' reported non-positive volume {}",
                        topology.volume_m3
                    ),
                });
            }
            if !step_path.exists() {
                return Err(DocumentError::Evaluation {
                    feature: feature.id.clone(),
                    message: format!(
                        "kernel reported success for '{op_name_kernel}' but STEP '{}' does not exist",
                        step_path.display()
                    ),
                });
            }
            // Persist prefix-hash sidecar so subsequent edits downstream skip
            // re-executing this unchanged upstream feature; log write failures
            // loudly to stderr without discarding the valid STEP just produced.
            match serde_json::to_vec(&serde_json::json!({
                "prefix_hash": prefix_hash,
                "op_name": op_name_kernel,
                "topology": &topology,
            })) {
                Ok(bytes) => {
                    if let Err(err) = std::fs::write(&sidecar_path, bytes) {
                        eprintln!(
                            "warning: could not persist prefix-cache sidecar '{}': {err}",
                            sidecar_path.display()
                        );
                    }
                }
                Err(err) => {
                    eprintln!(
                        "warning: could not serialize prefix-cache sidecar for '{}': {err}",
                        feature.id
                    );
                }
            }
            feature_steps.insert(feature.id.clone(), step_path.clone());
            current_step = Some(step_path.clone());
            current_topology = Some(topology);
            statuses.push(feature_status(
                feature,
                "evaluated",
                None,
                Some(op_name_kernel),
                Some(path_string(&step_path)),
            ));
            active += 1;
        }

        let (Some(step_path), Some(topology)) = (current_step, current_topology) else {
            return Err(DocumentError::NoGeometry(part.id.clone()));
        };

        // Tessellate the final exact solid into a validated display/preview surface.
        let stl_path = out_dir.join(format!("{}-surface.stl", part.id));
        let mut tess_request = GeometryRequest::new(
            format!("{}-tessellate", part.id),
            GeometryOperation::Tessellate {
                input_step: path_string(&step_path),
            },
        );
        tess_request.output = OutputSpec {
            step_path: None,
            stl_path: Some(path_string(&stl_path)),
        };
        tess_request.tessellation = Some(TessellationOptions {
            linear_deflection_m: 0.0005,
            angular_deflection_rad: 0.25,
        });
        match std::fs::remove_file(&stl_path) {
            Ok(()) => {}
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Err(e) => {
                return Err(DocumentError::Evaluation {
                    feature: "tessellate".into(),
                    message: format!("could not clear stale STL '{}': {e}", stl_path.display()),
                })
            }
        }
        let tess_response = kernel
            .execute(&tess_request, cancel)
            .map_err(|e| exact_err("tessellate", &e))?;
        tess_response
            .validate_for(&tess_request)
            .map_err(|e| exact_err("tessellate", &e))?;
        if !stl_path.exists() {
            return Err(DocumentError::Evaluation {
                feature: "tessellate".into(),
                message: format!(
                    "kernel reported success but STL '{}' does not exist",
                    stl_path.display()
                ),
            });
        }
        let validated =
            crate::load_and_validate_mesh(&stl_path, crate::CadUnits::Meters).map_err(|e| {
                DocumentError::Evaluation {
                    feature: "tessellate".into(),
                    message: format!("kernel tessellation failed mesh validation: {e}"),
                }
            })?;
        // Solid validity is the kernel topology report above. The STL is a
        // derived display tessellation; STL text precision can leave open
        // seams on curved (filleted/cylindrical) faces, which is reported in
        // `closed` and in the evaluator note rather than hidden or promoted
        // to solid invalidity.
        let mut tessellation_note = if validated.report.watertight {
            String::new()
        } else {
            format!(
                "; display tessellation not watertight ({} boundary edges, {} non-manifold edges; exact solid topology is valid)",
                validated.report.boundary_edges, validated.report.non_manifold_edges
            )
        };
        // Bind tessellation provenance (plan 12H §7.1) only when it provably
        // describes this shape and this topology: same triangle count as
        // the loaded STL, and the topology reported with the tessellation
        // (of the STEP-reloaded shape) matching the feature topology face
        // for face by signature. A STEP round trip is not guaranteed to
        // preserve face enumeration, so an unmatched binding is dropped to
        // the explicit unavailable state with a note — never trusted.
        let tessellation_provenance = match bind_tessellation_provenance(
            &tess_response,
            &topology,
            validated.triangles.len(),
        ) {
            Ok(provenance) => provenance,
            Err(reason) => {
                tessellation_note
                    .push_str(&format!("; face-picking provenance unavailable: {reason}"));
                None
            }
        };
        let shape = EvaluatedShape {
            positions_m: validated.vertices_m,
            triangles: validated.triangles,
            closed: validated.report.watertight,
            evaluator: format!(
                "{} exact solid tessellation ({} back end); STEP {}{}",
                info.backend,
                probe
                    .health
                    .backend_version
                    .clone()
                    .unwrap_or_else(|| "version not reported".into()),
                step_path.display(),
                tessellation_note
            ),
        };

        let mut hasher = Sha256::new();
        let step_bytes = std::fs::read(&step_path).map_err(|e| DocumentError::Evaluation {
            feature: "tessellate".into(),
            message: format!(
                "could not read STEP '{}' for body_hash: {e}",
                step_path.display()
            ),
        })?;
        if step_bytes.is_empty() {
            return Err(DocumentError::Evaluation {
                feature: "tessellate".into(),
                message: format!("STEP '{}' is empty; body_hash refused", step_path.display()),
            });
        }
        hasher.update(&step_bytes);
        for p in &shape.positions_m {
            for v in p {
                hasher.update(v.to_bits().to_le_bytes());
            }
        }
        for t in &shape.triangles {
            for v in t {
                hasher.update((*v as u64).to_le_bytes());
            }
        }
        let body_hash = hasher
            .finalize()
            .iter()
            .map(|b| format!("{b:02x}"))
            .collect::<String>();

        let topo_faces = Self::kernel_faces_as_topology(&topology);
        let mut names = resolve_topological_names(&self.topological_names, &topo_faces);
        let topo_edges = Self::kernel_edges_as_topology(&topology);
        names.extend(resolve_edge_names(&self.topological_names, &topo_edges));

        Ok(ExactRecomputeReport {
            part_id: part.id.clone(),
            statuses,
            active_feature_count: active,
            shape: Some(shape),
            topology: Some(topology),
            step_path: Some(path_string(&step_path)),
            body_hash: Some(body_hash),
            tessellation_provenance,
            names,
            backend: info.backend,
        })
    }

    /// Anchors a persistent name to the exact-kernel face closest to the
    /// given kernel face id from a report. Returns an error when that id is
    /// not present in the topology; never anchors by face-list position.
    pub fn anchor_exact_face_by_id(
        &mut self,
        name: &str,
        topology: &KernelTopology,
        kernel_face_id: usize,
        feature_id: Option<String>,
    ) -> Result<(), DocumentError> {
        let face: &KernelFace = topology
            .faces
            .iter()
            .find(|f| f.kernel_id == kernel_face_id)
            .ok_or_else(|| DocumentError::TopologyNameLost {
                name: name.to_string(),
                reason: format!("kernel face id {kernel_face_id} is not in the topology"),
            })?;
        self.anchor_kernel_face(name, face, feature_id)
    }

    /// Anchors a persistent edge name to the exact-kernel edge with the
    /// given kernel edge id. Returns an error when that id is not present in
    /// the topology; never anchors by edge-list position.
    pub fn anchor_exact_edge_by_id(
        &mut self,
        name: &str,
        topology: &KernelTopology,
        kernel_edge_id: usize,
        feature_id: Option<String>,
    ) -> Result<(), DocumentError> {
        let edge = topology
            .edges
            .iter()
            .find(|e| e.kernel_id == kernel_edge_id)
            .ok_or_else(|| DocumentError::TopologyNameLost {
                name: name.to_string(),
                reason: format!("kernel edge id {kernel_edge_id} is not in the topology"),
            })?;
        self.anchor_kernel_edge(name, edge, feature_id)
    }

    /// Production rebind caller (PLAN_55 rank 4): refreshes persistent
    /// face/edge anchors against an exact-recompute report's kernel
    /// topology. `recompute_exact` itself is read-only, so the caller that
    /// installs the report (UI panel, workflow) invokes this to make the
    /// rebind real instead of leaving `topological_rebind` as dead code.
    ///
    /// Fail-closed, all checked **before any anchor mutates**: a report
    /// with no topology, a report for a part not in this document, or
    /// duplicate kernel face/edge ids (corrupt identity) refuse by name.
    /// Resolved anchors refresh geometry and bump `generation`;
    /// Ambiguous (including bijection violations: two names claiming one
    /// entity) and Lost anchors are left unchanged and named in the
    /// returned report — downstream preflight/workflow must block on
    /// `report.blocking_names()`, never guess. Vertex anchors are not
    /// assessed: exact-kernel topology reports no vertices.
    pub fn rebind_names_from_exact_report(
        &mut self,
        report: &ExactRecomputeReport,
    ) -> Result<RebuildNamingReport, DocumentError> {
        let topology = report.topology.as_ref().ok_or_else(|| {
            DocumentError::Evaluation {
                feature: "topological_rebind".into(),
                message: format!(
                    "exact recompute report for part '{}' carries no kernel topology;                      persistent names cannot be rebound and are left unchanged",
                    report.part_id
                ),
            }
        })?;
        if !self.parts.iter().any(|part| part.id == report.part_id) {
            return Err(DocumentError::Evaluation {
                feature: "topological_rebind".into(),
                message: format!(
                    "exact recompute report is for part '{}', which is not in this document;                      refusing to rebind names against another part's topology",
                    report.part_id
                ),
            });
        }
        let mut face_ids: Vec<usize> = topology.faces.iter().map(|f| f.kernel_id).collect();
        face_ids.sort_unstable();
        if let Some(dup) = face_ids.windows(2).find(|w| w[0] == w[1]) {
            return Err(DocumentError::Evaluation {
                feature: "topological_rebind".into(),
                message: format!(
                    "kernel topology reports duplicate face id {}; face identity is corrupt,                      refusing to rebind persistent names",
                    dup[0]
                ),
            });
        }
        let mut edge_ids: Vec<usize> = topology.edges.iter().map(|e| e.kernel_id).collect();
        edge_ids.sort_unstable();
        if let Some(dup) = edge_ids.windows(2).find(|w| w[0] == w[1]) {
            return Err(DocumentError::Evaluation {
                feature: "topological_rebind".into(),
                message: format!(
                    "kernel topology reports duplicate edge id {}; edge identity is corrupt,                      refusing to rebind persistent names",
                    dup[0]
                ),
            });
        }
        let faces = Self::kernel_faces_as_topology(topology);
        let edges = Self::kernel_edges_as_topology(topology);
        Ok(rebind_faces_edges_after_rebuild(
            &mut self.topological_names,
            &faces,
            &edges,
        ))
    }
}

fn kernel_wire_segments(
    segments: &[crate::document::WireSegment],
) -> Vec<crate::kernel::protocol::WireSegment> {
    use crate::document::WireSegment as Doc;
    use crate::kernel::protocol::WireSegment as Ker;
    segments
        .iter()
        .map(|segment| match segment {
            Doc::Line { start, end } => Ker::Line {
                start: *start,
                end: *end,
            },
            Doc::Arc {
                center,
                radius_m,
                start_deg,
                end_deg,
            } => Ker::Arc {
                center: *center,
                radius_m: *radius_m,
                start_deg: *start_deg,
                end_deg: *end_deg,
            },
            Doc::Circle { center, radius_m } => Ker::Circle {
                center: *center,
                radius_m: *radius_m,
            },
            Doc::Ellipse {
                center,
                major_radius_m,
                minor_radius_m,
                rotation_deg,
            } => Ker::Ellipse {
                center: *center,
                major_radius_m: *major_radius_m,
                minor_radius_m: *minor_radius_m,
                rotation_deg: *rotation_deg,
            },
            Doc::Spline { points, closed } => Ker::Spline {
                points: points.clone(),
                closed: *closed,
            },
        })
        .collect()
}

fn require_current<'a>(
    current: &'a Option<PathBuf>,
    feature: &CadFeature,
    operation: &str,
) -> Result<&'a PathBuf, DocumentError> {
    current.as_ref().ok_or_else(|| DocumentError::Evaluation {
        feature: feature.id.clone(),
        message: format!(
            "'{operation}' requires an earlier active solid feature; the document has no current solid"
        ),
    })
}

fn path_string(path: &Path) -> String {
    path.to_string_lossy().replace('\\', "/")
}

fn exact_err(feature: &str, error: &KernelError) -> DocumentError {
    DocumentError::Evaluation {
        feature: feature.to_string(),
        message: format!("exact geometry kernel: {error}"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn setup_with(face_loads: Vec<FaceLoadSpec>) -> StructuralSetup {
        StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: None,
            force_direction: default_force_direction(),
            force_magnitude_n: 0.0,
            face_loads,
        }
    }

    fn rebind_fixture() -> (CadDocument, String, ExactRecomputeReport) {
        let mut doc = CadDocument::new("rebind-doc");
        let part = doc.add_part("Part1");
        let face = KernelFace {
            kernel_id: 7,
            surface_type: "plane".into(),
            area_m2: 1.0,
            centroid_m: [0.0, 0.0, 0.5],
            normal: [0.0, 0.0, 1.0],
            edge_ids: vec![],
            adjacent_face_ids: vec![1, 2, 3, 4],
        };
        let topology = KernelTopology {
            valid: true,
            solid_count: 1,
            volume_m3: 0.5,
            area_m2: 6.0,
            bbox_min_m: [0.0; 3],
            bbox_max_m: [1.0; 3],
            faces: vec![face.clone()],
            edges: vec![],
        };
        doc.anchor_exact_face_by_id("support", &topology, 7, None)
            .unwrap();
        // A second anchor whose face is absent from the rebuild: Lost.
        let gone = KernelFace {
            kernel_id: 8,
            centroid_m: [0.0, 0.0, -0.5],
            normal: [0.0, 0.0, -1.0],
            ..face
        };
        let gone_topo = KernelTopology {
            faces: vec![gone],
            ..topology.clone()
        };
        doc.anchor_exact_face_by_id("gone", &gone_topo, 8, None)
            .unwrap();
        let report = ExactRecomputeReport {
            part_id: part.clone(),
            statuses: vec![],
            active_feature_count: 0,
            shape: None,
            topology: Some(topology),
            step_path: None,
            body_hash: Some("hash".into()),
            tessellation_provenance: None,
            names: vec![],
            backend: "test".into(),
        };
        (doc, part, report)
    }

    #[test]
    fn rebind_from_exact_report_refreshes_resolved_and_reports_lost() {
        let (mut doc, _part, mut report) = rebind_fixture();
        // Small in-tolerance edit so a resolved rebind refreshes geometry.
        report.topology.as_mut().unwrap().faces[0].area_m2 = 1.02;
        let naming = doc.rebind_names_from_exact_report(&report).unwrap();
        assert_eq!((naming.resolved, naming.lost, naming.rebound), (1, 1, 1));
        assert_eq!(naming.lost_names, vec!["gone".to_string()]);
        assert_eq!(naming.rebuild_id_for("support"), Some("F7"));
        assert_eq!(doc.topological_names.anchors["support"].area_m2, 1.02);
        assert_eq!(doc.topological_names.anchors["support"].generation, 1);
        // Lost anchor is untouched, ready for a later matching rebuild.
        assert_eq!(doc.topological_names.anchors["gone"].generation, 0);
    }

    #[test]
    fn rebind_from_exact_report_refuses_before_mutating() {
        let (mut doc, _part, report) = rebind_fixture();
        let before = doc.topological_names.clone();
        // No topology: nothing to rebind against.
        let mut no_topo = report.clone();
        no_topo.topology = None;
        let err = doc.rebind_names_from_exact_report(&no_topo).unwrap_err();
        assert!(format!("{err}").contains("topology"), "{err}");
        // Report for another part.
        let mut wrong_part = report.clone();
        wrong_part.part_id = "part-9999".into();
        let err = doc.rebind_names_from_exact_report(&wrong_part).unwrap_err();
        assert!(format!("{err}").contains("part-9999"), "{err}");
        // Duplicate kernel face ids: identity is corrupt, refuse by id.
        let mut dup = report.clone();
        let face = dup.topology.as_ref().unwrap().faces[0].clone();
        dup.topology.as_mut().unwrap().faces.push(face);
        let err = doc.rebind_names_from_exact_report(&dup).unwrap_err();
        assert!(format!("{err}").contains("duplicate"), "{err}");
        assert_eq!(doc.topological_names, before);
    }

    #[test]
    fn tessellation_provenance_binds_only_on_exact_signature_match() {
        use crate::kernel::GeometryResponse;
        let face = |kernel_id: usize, centroid_m: [f64; 3]| KernelFace {
            kernel_id,
            surface_type: "Plane".into(),
            area_m2: 0.01,
            centroid_m,
            normal: [0.0, 0.0, 1.0],
            edge_ids: vec![],
            adjacent_face_ids: vec![],
        };
        let topology = KernelTopology {
            valid: true,
            solid_count: 1,
            volume_m3: 0.001,
            area_m2: 0.02,
            bbox_min_m: [0.0; 3],
            bbox_max_m: [0.1; 3],
            faces: vec![face(1, [0.0, 0.0, 0.0]), face(2, [0.0, 0.0, 0.1])],
            edges: vec![],
        };
        let response = |provenance: Option<TessellationProvenance>,
                        tess_topology: Option<KernelTopology>| {
            GeometryResponse {
                protocol: crate::kernel::PROTOCOL_ID.into(),
                request_id: "tess".into(),
                backend: "occt-python-external".into(),
                backend_version: None,
                ok: true,
                capabilities: None,
                output_step: None,
                output_tessellation: Some("/tmp/a.stl".into()),
                tessellation_triangles: Some(2),
                measured: None,
                topology: tess_topology,
                tessellation_provenance: provenance,
                error: None,
            }
        };
        let provenance = TessellationProvenance {
            triangle_face_ids: vec![1, 2],
        };
        // Exact match binds; absent provenance is the unavailable state.
        assert_eq!(
            bind_tessellation_provenance(
                &response(Some(provenance.clone()), Some(topology.clone())),
                &topology,
                2
            )
            .unwrap(),
            Some(provenance.clone())
        );
        assert_eq!(
            bind_tessellation_provenance(&response(None, None), &topology, 2).unwrap(),
            None
        );
        // Triangle-count mismatch (loaded STL differs) drops provenance.
        assert!(bind_tessellation_provenance(
            &response(Some(provenance.clone()), Some(topology.clone())),
            &topology,
            3
        )
        .is_err());
        // STEP-reload enumeration drift (face signatures swapped) drops it.
        let mut drifted = topology.clone();
        drifted.faces[0].centroid_m = [0.0, 0.0, 0.1];
        drifted.faces[1].centroid_m = [0.0, 0.0, 0.0];
        let err =
            bind_tessellation_provenance(&response(Some(provenance), Some(drifted)), &topology, 2)
                .unwrap_err();
        assert!(err.contains("centroid"), "{err}");
    }

    #[test]
    fn face_load_specs_validate_kind_value_and_units() {
        // Valid construction for every kind.
        let ok = setup_with(vec![
            FaceLoadSpec::total_force("LoadFace_01", [0.0, -100.0, 0.0]),
            FaceLoadSpec::uniform_pressure("TopFace", 2500.0),
            FaceLoadSpec::traction("SideFace", [0.0, -50.0, 0.0]),
        ]);
        ok.validate().unwrap();

        // Superposition: two loads on the same face are allowed.
        let superposed = setup_with(vec![
            FaceLoadSpec::total_force("LoadFace_01", [0.0, -100.0, 0.0]),
            FaceLoadSpec::uniform_pressure("LoadFace_01", 1200.0),
        ]);
        superposed.validate().unwrap();

        // Missing value for the declared kind.
        let missing = setup_with(vec![FaceLoadSpec {
            face_name: "LoadFace_01".into(),
            kind: SurfaceLoadKind::UniformPressure,
            total_force_n: None,
            pressure_pa: None,
            traction_pa: None,
        }]);
        let err = missing.validate().unwrap_err().to_string();
        assert!(err.contains("pressure_pa"), "{err}");
        assert!(err.contains("structural.face_loads[0]"), "{err}");

        // Carrying a field that belongs to a different kind.
        let mismatched = setup_with(vec![FaceLoadSpec {
            face_name: "LoadFace_01".into(),
            kind: SurfaceLoadKind::TotalForce,
            total_force_n: Some([0.0, -10.0, 0.0]),
            pressure_pa: Some(5.0),
            traction_pa: None,
        }]);
        let err = mismatched.validate().unwrap_err().to_string();
        assert!(err.contains("pressure_pa"), "{err}");

        // Zero pressure is refused rather than silently ignored.
        let zero = setup_with(vec![FaceLoadSpec::uniform_pressure("TopFace", 0.0)]);
        assert!(zero
            .validate()
            .unwrap_err()
            .to_string()
            .contains("non-zero"));

        // Zero total force is refused by name.
        let zero_force = setup_with(vec![FaceLoadSpec::total_force("F", [0.0, 0.0, 0.0])]);
        assert!(zero_force
            .validate()
            .unwrap_err()
            .to_string()
            .contains("non-zero"));

        // Non-finite components are refused.
        let nan = setup_with(vec![FaceLoadSpec::traction("F", [0.0, f64::NAN, 0.0])]);
        assert!(nan.validate().unwrap_err().to_string().contains("finite"));

        // Empty face name is refused.
        let empty = setup_with(vec![FaceLoadSpec::total_force("  ", [0.0, -1.0, 0.0])]);
        assert!(empty
            .validate()
            .unwrap_err()
            .to_string()
            .contains("face_name"));
    }

    #[test]
    fn face_load_specs_round_trip_and_old_setup_json_parses_without_face_loads() {
        let setup = setup_with(vec![
            FaceLoadSpec::uniform_pressure("TopFace", 1500.0),
            FaceLoadSpec::traction("SideFace", [0.0, -25.0, 0.0]),
        ]);
        let json = serde_json::to_string(&setup).unwrap();
        let back: StructuralSetup = serde_json::from_str(&json).unwrap();
        assert_eq!(back, setup);
        // The kind tag is snake_case and the load carries its unit field.
        assert!(json.contains("\"kind\":\"uniform_pressure\""), "{json}");
        assert!(json.contains("\"pressure_pa\":1500.0"), "{json}");

        // Old document JSON without face_loads parses with an empty vector.
        let old = r#"{
            "fixed_face_names": ["FixedSupport_01"],
            "force_face_name": "LoadFace_01",
            "force_direction": [0.0, -1.0, 0.0],
            "force_magnitude_n": 150.0
        }"#;
        let parsed: StructuralSetup = serde_json::from_str(old).unwrap();
        assert!(parsed.face_loads.is_empty());
        parsed.validate().unwrap();
        // An empty vector is omitted on serialize so old hashes do not move.
        let reserialized = serde_json::to_string(&parsed).unwrap();
        assert!(!reserialized.contains("face_loads"), "{reserialized}");

        // Unknown fields are still refused.
        let unknown = r#"{
            "fixed_face_names": [],
            "face_loads": [{"face_name":"F","kind":"uniform_pressure","pressure_pa":1.0,"bogus":2}]
        }"#;
        assert!(serde_json::from_str::<StructuralSetup>(unknown).is_err());
    }

    fn base_mesh_settings() -> MeshSettings {
        MeshSettings {
            global_size_m: 0.005,
            min_size_m: Some(0.002),
            max_size_m: Some(0.01),
            element_family: "tet4".into(),
            growth_rate: None,
            curvature_refinement: false,
            local_refinements: Vec::new(),
            max_elements: None,
            max_nodes: None,
            element_order: 1,
        }
    }

    fn mesh_error_field(settings: &MeshSettings) -> String {
        match settings.validate().unwrap_err() {
            DocumentError::InvalidParameter { name, .. } => name,
            other => panic!("expected InvalidParameter, got {other:?}"),
        }
    }

    #[test]
    fn mesh_settings_old_json_loads_and_reserializes_byte_clean() {
        // Pre-Phase-F2 serialized form: no growth/curvature/local/cap keys.
        let old = r#"{"global_size_m":0.005,"min_size_m":0.002,"max_size_m":0.01,"element_family":"tet4"}"#;
        let parsed: MeshSettings = serde_json::from_str(old).unwrap();
        assert_eq!(parsed, base_mesh_settings());
        parsed.validate().unwrap();
        // Absent/default new fields are not serialized, so the old
        // document (and any hash over it) does not move.
        assert_eq!(serde_json::to_string(&parsed).unwrap(), old);

        // Set fields do serialize and round-trip.
        let mut full = base_mesh_settings();
        full.growth_rate = Some(1.3);
        full.curvature_refinement = true;
        full.local_refinements = vec![LocalMeshRefinement {
            face_name: "fixed_end".into(),
            target_size_m: 0.0025,
        }];
        full.max_elements = Some(100_000);
        full.max_nodes = Some(60_000);
        full.validate().unwrap();
        let json = serde_json::to_string(&full).unwrap();
        for key in [
            "growth_rate",
            "curvature_refinement",
            "local_refinements",
            "max_elements",
            "max_nodes",
        ] {
            assert!(json.contains(key), "{key} missing from {json}");
        }
        let back: MeshSettings = serde_json::from_str(&json).unwrap();
        assert_eq!(back, full);

        // Unknown fields inside a local refinement are refused.
        let unknown = r#"{"global_size_m":0.005,"element_family":"tet4",
            "local_refinements":[{"face_name":"F","target_size_m":0.002,"bogus":1}]}"#;
        assert!(serde_json::from_str::<MeshSettings>(unknown).is_err());
    }

    #[test]
    fn mesh_settings_validate_refuses_out_of_range_controls_by_field() {
        let mut s = base_mesh_settings();
        s.global_size_m = 0.001; // below min_size_m
        assert_eq!(mesh_error_field(&s), "mesh.global_size_m");
        s.global_size_m = 0.02; // above max_size_m
        assert_eq!(mesh_error_field(&s), "mesh.global_size_m");
        s = base_mesh_settings();
        s.global_size_m = 0.002; // exactly min: allowed
        s.validate().unwrap();
        s.global_size_m = 0.01; // exactly max: allowed
        s.validate().unwrap();

        for bad_growth in [1.0, 0.5, 3.01, f64::NAN, f64::INFINITY] {
            let mut s = base_mesh_settings();
            s.growth_rate = Some(bad_growth);
            assert_eq!(mesh_error_field(&s), "mesh.growth_rate", "{bad_growth}");
        }
        let mut s = base_mesh_settings();
        s.growth_rate = Some(MESH_GROWTH_RATE_MAX);
        s.validate().unwrap();

        let mut s = base_mesh_settings();
        s.local_refinements = vec![LocalMeshRefinement {
            face_name: "  ".into(),
            target_size_m: 0.003,
        }];
        assert_eq!(mesh_error_field(&s), "mesh.local_refinements[0].face_name");
        s.local_refinements[0].face_name = "fixed_end".into();
        s.local_refinements[0].target_size_m = 0.0;
        assert_eq!(
            mesh_error_field(&s),
            "mesh.local_refinements[0].target_size_m"
        );
        s.local_refinements[0].target_size_m = 0.001; // below min_size_m
        assert_eq!(
            mesh_error_field(&s),
            "mesh.local_refinements[0].target_size_m"
        );
        s.local_refinements[0].target_size_m = 0.02; // above max_size_m
        assert_eq!(
            mesh_error_field(&s),
            "mesh.local_refinements[0].target_size_m"
        );
        s.local_refinements[0].target_size_m = 0.003;
        s.local_refinements.push(LocalMeshRefinement {
            face_name: "fixed_end".into(),
            target_size_m: 0.004,
        });
        assert_eq!(mesh_error_field(&s), "mesh.local_refinements[1].face_name");

        let mut s = base_mesh_settings();
        s.max_elements = Some(0);
        assert_eq!(mesh_error_field(&s), "mesh.max_elements");
        s.max_elements = None;
        s.max_nodes = Some(0);
        assert_eq!(mesh_error_field(&s), "mesh.max_nodes");
    }

    fn bound_record(doc: &CadDocument, part: &str) -> AnalysisRecord {
        AnalysisRecord {
            run_id: "run-1".into(),
            solver: "linear_static".into(),
            material: "Al".into(),
            mesh_size_m: 0.004,
            node_count: 10,
            element_count: 4,
            max_displacement_m: 1.0e-6,
            max_von_mises_pa: 1.0e6,
            min_safety_factor_yield: Some(2.0),
            reaction_sum_n: [0.0; 3],
            applied_load_sum_n: [0.0; 3],
            results_hash: "results-hash".into(),
            results_path: None,
            binding: Some(AnalysisBinding {
                document_hash: AnalysisRecord::document_hash_for(doc),
                body_hash: Some("body-hash".into()),
                part_id: part.into(),
                engineering_setup_hash: Some("setup-hash".into()),
                solver_scene_hash: "scene-hash".into(),
                results_hash: "results-hash".into(),
            }),
        }
    }

    #[test]
    fn analysis_record_binding_current_stale_unverified() {
        let mut doc = CadDocument::new("bound-doc");
        let part = doc.add_part("Part1");
        doc.engineering = Some(EngineeringModel {
            schema_version: ENGINEERING_SCHEMA_VERSION.into(),
            material: Some("Al".into()),
            mesh: None,
            structural: None,
            last_analysis: None,
        });
        let record = bound_record(&doc, &part);
        // Recording the record itself must not stale it (normalised hash).
        doc.engineering.as_mut().unwrap().last_analysis = Some(record.clone());
        assert_eq!(record.freshness_for(&doc), AnalysisFreshness::Current);
        assert_eq!(doc.analysis_freshness(), AnalysisFreshness::Current);

        // Any document edit after the run stales, naming the axis.
        let mut edited = doc.clone();
        edited.name = "renamed".into();
        match record.freshness_for(&edited) {
            AnalysisFreshness::Stale { reasons } => {
                assert!(reasons.iter().any(|r| r.contains("document")), "{reasons:?}")
            }
            other => panic!("expected Stale, got {other:?}"),
        }

        // Legacy record without binding: Unverified, never Current.
        let mut legacy = record.clone();
        legacy.binding = None;
        match legacy.freshness_for(&doc) {
            AnalysisFreshness::Unverified { missing } => {
                assert!(missing.iter().any(|m| m.contains("binding")), "{missing:?}")
            }
            other => panic!("expected Unverified, got {other:?}"),
        }
        // Legacy JSON (no binding field) parses to the same Unverified state.
        let json = serde_json::to_value(&legacy).unwrap();
        assert!(json.get("binding").is_none());
        let parsed: AnalysisRecord = serde_json::from_value(json).unwrap();
        assert!(matches!(
            parsed.freshness_for(&doc),
            AnalysisFreshness::Unverified { .. }
        ));

        // Tampered/empty binding hashes fail closed as Unverified.
        let mut tampered = record.clone();
        tampered.binding.as_mut().unwrap().results_hash = "other".into();
        assert!(matches!(
            tampered.freshness_for(&doc),
            AnalysisFreshness::Unverified { .. }
        ));
        let mut empty = record.clone();
        empty.binding.as_mut().unwrap().document_hash = String::new();
        assert!(matches!(
            empty.freshness_for(&doc),
            AnalysisFreshness::Unverified { .. }
        ));

        // No record at all is its own state.
        let bare = CadDocument::new("bare");
        assert_eq!(bare.analysis_freshness(), AnalysisFreshness::NoAnalysis);
    }

    #[test]
    fn analysis_binding_validation_refuses_empty_hashes() {
        let mut doc = CadDocument::new("bound-doc");
        let part = doc.add_part("Part1");
        let mut record = bound_record(&doc, &part);
        record.binding.as_mut().unwrap().solver_scene_hash = "  ".into();
        let model = EngineeringModel {
            schema_version: ENGINEERING_SCHEMA_VERSION.into(),
            material: None,
            mesh: None,
            structural: None,
            last_analysis: Some(record),
        };
        let err = model.validate().unwrap_err().to_string();
        assert!(err.contains("binding.solver_scene_hash"), "{err}");
    }

    #[test]
    fn recompute_exact_reuses_prefix_cache_when_unchanged() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        struct CountingKernel {
            step_calls: AtomicUsize,
            caps: crate::kernel::KernelCapabilities,
        }
        impl GeometryKernel for CountingKernel {
            fn info(&self) -> crate::kernel::KernelInfo {
                crate::kernel::KernelInfo {
                    backend: "counting-mock".into(),
                    protocol: crate::kernel::PROTOCOL_ID.into(),
                    executable: None,
                    version_hint: Some("v1".into()),
                }
            }
            fn probe(&self, _cancel: &CancelToken) -> Result<crate::kernel::KernelProbe, KernelError> {
                Ok(crate::kernel::KernelProbe {
                    info: self.info(),
                    health: crate::kernel::KernelHealth {
                        healthy: true,
                        detail: "ok".into(),
                        backend_version: Some("v1".into()),
                    },
                    capabilities: self.caps.clone(),
                })
            }
            fn execute(
                &self,
                request: &GeometryRequest,
                _cancel: &CancelToken,
            ) -> Result<crate::kernel::GeometryResponse, KernelError> {
                let mut resp = crate::kernel::GeometryResponse {
                    protocol: crate::kernel::PROTOCOL_ID.into(),
                    request_id: request.request_id.clone(),
                    backend: "counting-mock".into(),
                    backend_version: Some("v1".into()),
                    ok: true,
                    capabilities: None,
                    output_step: None,
                    output_tessellation: None,
                    tessellation_triangles: None,
                    measured: None,
                    topology: None,
                    tessellation_provenance: None,
                    error: None,
                };
                let topo = KernelTopology {
                    valid: true,
                    solid_count: 1,
                    volume_m3: 1.0e-4,
                    area_m2: 0.016,
                    bbox_min_m: [0.0, 0.0, 0.0],
                    bbox_max_m: [0.1, 0.05, 0.02],
                    faces: Vec::new(),
                    edges: Vec::new(),
                };
                match &request.operation {
                    GeometryOperation::Tessellate { .. } => {
                        let stl = request.output.stl_path.as_ref().unwrap();
                        std::fs::write(
                            stl,
                            "solid tet\n\
 facet normal 0 0 -1\n  outer loop\n   vertex 0 0 0\n   vertex 0 0.05 0\n   vertex 0.1 0 0\n  endloop\n endfacet\n\
 facet normal 0 -1 0\n  outer loop\n   vertex 0 0 0\n   vertex 0.1 0 0\n   vertex 0 0 0.02\n  endloop\n endfacet\n\
 facet normal -1 0 0\n  outer loop\n   vertex 0 0 0\n   vertex 0 0 0.02\n   vertex 0 0.05 0\n  endloop\n endfacet\n\
 facet normal 1 1 1\n  outer loop\n   vertex 0.1 0 0\n   vertex 0 0.05 0\n   vertex 0 0 0.02\n  endloop\n endfacet\n\
endsolid tet\n",
                        )
                        .unwrap();
                        resp.output_tessellation = Some(stl.clone());
                        resp.tessellation_triangles = Some(4);
                    }
                    _ => {
                        self.step_calls.fetch_add(1, Ordering::SeqCst);
                        let step = request.output.step_path.as_ref().unwrap();
                        std::fs::write(step, "ISO-10303-21;\nEND-ISO-10303-21;\n").unwrap();
                        resp.output_step = Some(step.clone());
                        resp.topology = Some(topo);
                    }
                }
                Ok(resp)
            }
        }

        let dir = std::env::temp_dir().join(format!(
            "bb-prefix-cache-{}",
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let mut doc = CadDocument::new("prefix-cache-doc");
        let part_id = doc.add_part("Part1");
        doc.add_feature(
            &part_id,
            "BaseBox",
            CadOperation::Box {
                width_m: 0.1,
                height_m: 0.05,
                depth_m: 0.02,
            },
            vec![],
        )
        .unwrap();
        let kernel = CountingKernel {
            step_calls: AtomicUsize::new(0),
            caps: crate::kernel::occt::occt_capabilities(),
        };
        let cancel = CancelToken::new();

        let first = doc.recompute_exact(&part_id, &kernel, &dir, &cancel).unwrap();
        assert_eq!(first.statuses[0].status, "evaluated");
        assert_eq!(kernel.step_calls.load(Ordering::SeqCst), 1);

        let second = doc.recompute_exact(&part_id, &kernel, &dir, &cancel).unwrap();
        assert_eq!(second.statuses[0].status, "cached");
        assert_eq!(
            kernel.step_calls.load(Ordering::SeqCst),
            1,
            "cached feature must not re-invoke kernel"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }
}
