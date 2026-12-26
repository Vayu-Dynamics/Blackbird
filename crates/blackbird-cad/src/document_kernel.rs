// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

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

pub const ENGINEERING_SCHEMA_VERSION: &str = "bb-engineering/1";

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
}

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
        if let (Some(min), Some(max)) = (self.min_size_m, self.max_size_m) {
            if min > max {
                return Err(engineering_err(
                    "mesh.min_size_m",
                    format!("min_size_m {min} is larger than max_size_m {max}"),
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
                other => {
                    return Err(DocumentError::UnsupportedFeature {
                        feature: feature.id.clone(),
                        op: op_name.to_string(),
                        status: "design-only".into(),
                        detail: format!(
                            "exact kernel has no bb-geom/1 operation for '{}'; use Box, Cylinder, Extrude, ExtrudeWire, PocketAt, PocketWireAt, HoleAt, Boolean, Fillet, Chamfer, Shell, Transform, Mirror or LinearPattern",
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
            let mut request = GeometryRequest::new(std::mem::take(&mut request_id), kernel_op);
            request.output = OutputSpec {
                step_path: Some(path_string(&step_path)),
                stl_path: None,
            };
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
        hasher.update(std::fs::read(&step_path).unwrap_or_default());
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
}
