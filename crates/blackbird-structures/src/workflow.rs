//! One integrated engineering workflow: exact CAD -> Gmsh volume mesh ->
//! material -> supports and loads on mapped CAD faces -> linear static solve
//! -> failure/factor-of-safety assessment -> persisted results.
//!
//! Every stage consumes the real output of the previous one. A missing kernel,
//! Gmsh, material, face mapping or non-equilibrium solution stops the workflow
//! with a named error; nothing is fabricated or silently substituted.

use std::path::{Path, PathBuf};

use blackbird_cad::document::{CadDocument, CadOperation, DocumentError, NameResolution};
use blackbird_cad::kernel::{GeometryKernel, KernelTopology};
use blackbird_cad::document_kernel::{
    AnalysisRecord, EngineeringModel, ExactRecomputeReport, MeshSettings, StructuralSetup,
    ENGINEERING_SCHEMA_VERSION,
};
use blackbird_core::cancel::CancelToken;
use blackbird_core::scene::CURRENT_SCHEMA_VERSION;
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::assemble::{ConstraintPreset, PointLoad};
use crate::failure::{
    assess_failure, ElementStressDemand, FailureError, FailurePolicy, FailureReport,
};
use crate::material::{load_material, MaterialError};
use crate::mesh::MeshError;
use crate::recover::{run_struct_scene, RecoverError, StructAnalysisKind, StructRunOutput, StructScene};
use crate::step_mesh::{
    generate_volume_mesh_from_step_cancellable, map_cad_faces_to_surface_groups,
    uniform_face_nodal_forces, FaceMeshBinding, StepVolumeMesh, DEFAULT_MESH_TIMEOUT,
};

#[derive(Debug, Error)]
pub enum WorkflowError {
    #[error(transparent)]
    Document(#[from] DocumentError),
    #[error(transparent)]
    Mesh(#[from] MeshError),
    #[error(transparent)]
    Material(#[from] MaterialError),
    #[error(transparent)]
    Recover(#[from] RecoverError),
    #[error(transparent)]
    Failure(#[from] FailureError),
    #[error("workflow needs an engineering model with {0}")]
    MissingConfig(&'static str),
    #[error("persistent face name '{name}' could not be resolved: {reason}")]
    UnresolvedFace { name: String, reason: String },
    #[error("boundary condition targets an empty node set for face '{face}'")]
    EmptyFaceNodes { face: String },
    #[error("force face load direction must be finite and non-zero (got {0:?})")]
    BadLoadDirection([f64; 3]),
    #[error("solution is not in moment equilibrium: residual {residual:?} N*m exceeds tolerance {tolerance:.3e} N*m (reactions {reaction:?} N*m, applied {applied:?} N*m)")]
    NotInMomentEquilibrium {
        residual: [f64; 3],
        reaction: [f64; 3],
        applied: [f64; 3],
        tolerance: f64,
    },
    #[error("solution is not in equilibrium: residual {residual:?} N exceeds tolerance {tolerance:.3e} N (reactions {reaction:?} N, applied {applied:?} N)")]
    NotInEquilibrium {
        residual: [f64; 3],
        reaction: [f64; 3],
        applied: [f64; 3],
        tolerance: f64,
    },
    #[error("I/O error writing workflow results '{path}': {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("invalid workflow results '{path}': {reason}")]
    InvalidResults { path: String, reason: String },
}

/// Outputs of one complete workflow run.
#[derive(Debug, Clone)]
pub struct WorkflowReport {
    pub exact: ExactRecomputeReport,
    pub mesh: StepVolumeMesh,
    pub face_bindings: Vec<FaceMeshBinding>,
    /// Persistent face name -> kernel face id used for the boundary conditions.
    pub resolved_faces: Vec<(String, usize)>,
    pub run: StructRunOutput,
    pub failure: FailureReport,
    pub results_path: PathBuf,
}

/// Schema tag of the saved workflow results file (`results.json`).
pub const WORKFLOW_RESULTS_SCHEMA: &str = "bb-workflow-results/1";

/// Full saved output of [`run_structural_workflow`].
///
/// This is the on-disk contract read by the UI results view and by any tool
/// that needs the real mesh, displacements, element stresses and failure
/// assessment of a finished analysis.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorkflowResults {
    pub schema_version: String,
    pub scene: StructScene,
    pub run: StructRunOutput,
    pub failure: FailureReport,
    pub face_bindings: Vec<FaceMeshBinding>,
}

impl WorkflowResults {
    /// Loads a results file and checks its schema tag. A file with another
    /// schema or invalid JSON is refused by name; nothing is defaulted.
    pub fn load(path: &Path) -> Result<Self, WorkflowError> {
        let text = std::fs::read_to_string(path).map_err(|source| WorkflowError::Io {
            path: path.display().to_string(),
            source,
        })?;
        let parsed: Self = serde_json::from_str(&text).map_err(|e| {
            WorkflowError::InvalidResults {
                path: path.display().to_string(),
                reason: format!("JSON parse failed: {e}"),
            }
        })?;
        if parsed.schema_version != WORKFLOW_RESULTS_SCHEMA {
            return Err(WorkflowError::InvalidResults {
                path: path.display().to_string(),
                reason: format!(
                    "unsupported schema '{}' (expected '{WORKFLOW_RESULTS_SCHEMA}')",
                    parsed.schema_version
                ),
            });
        }
        Ok(parsed)
    }

    /// Writes the results file with a trailing newline.
    pub fn save(&self, path: &Path) -> Result<(), WorkflowError> {
        let mut text = serde_json::to_string_pretty(self).map_err(|e| WorkflowError::Io {
            path: path.display().to_string(),
            source: std::io::Error::other(e),
        })?;
        text.push('\n');
        std::fs::write(path, text).map_err(|source| WorkflowError::Io {
            path: path.display().to_string(),
            source,
        })
    }
}

/// The bracket model used by the integrated workflow and the results view.
pub struct BracketModel {
    pub document: CadDocument,
    pub part_id: String,
}

/// Validated parametric dimensions for the L-shaped mechanical mounting
/// bracket (SI metres). Built from an actual closed 2D L-profile extrusion
/// plus mounting-hole features, never a hard-coded triangle mesh.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct LBracketParams {
    pub base_length_m: f64,
    pub base_width_m: f64,
    pub base_thickness_m: f64,
    pub wall_height_m: f64,
    pub wall_thickness_m: f64,
    pub hole_diameter_m: f64,
    pub hole_count: usize,
    pub edge_clearance_m: f64,
    pub material: String,
    pub mesh_size_m: f64,
    pub load_magnitude_n: f64,
}

impl Default for LBracketParams {
    fn default() -> Self {
        Self {
            base_length_m: 0.080,
            base_width_m: 0.040,
            base_thickness_m: 0.010,
            wall_height_m: 0.050,
            wall_thickness_m: 0.010,
            hole_diameter_m: 0.008,
            hole_count: 2,
            edge_clearance_m: 0.008,
            material: "Al 7075-T6".into(),
            mesh_size_m: 0.004,
            load_magnitude_n: 150.0,
        }
    }
}

impl LBracketParams {
    pub fn validate(&self) -> Result<(), WorkflowError> {
        for (name, val) in [
            ("base_length_m", self.base_length_m),
            ("base_width_m", self.base_width_m),
            ("base_thickness_m", self.base_thickness_m),
            ("wall_height_m", self.wall_height_m),
            ("wall_thickness_m", self.wall_thickness_m),
            ("hole_diameter_m", self.hole_diameter_m),
            ("edge_clearance_m", self.edge_clearance_m),
            ("mesh_size_m", self.mesh_size_m),
            ("load_magnitude_n", self.load_magnitude_n),
        ] {
            if !val.is_finite() || val <= 0.0 {
                return Err(WorkflowError::MissingConfig(match name {
                    "base_length_m" => "positive finite base_length_m",
                    "base_width_m" => "positive finite base_width_m",
                    "base_thickness_m" => "positive finite base_thickness_m",
                    "wall_height_m" => "positive finite wall_height_m",
                    "wall_thickness_m" => "positive finite wall_thickness_m",
                    "hole_diameter_m" => "positive finite hole_diameter_m",
                    "edge_clearance_m" => "positive finite edge_clearance_m",
                    "mesh_size_m" => "positive finite mesh_size_m",
                    _ => "positive finite load_magnitude_n",
                }));
            }
        }
        if self.wall_thickness_m >= self.base_length_m {
            return Err(WorkflowError::MissingConfig(
                "wall_thickness_m strictly smaller than base_length_m",
            ));
        }
        if self.wall_height_m <= self.base_thickness_m {
            return Err(WorkflowError::MissingConfig(
                "wall_height_m strictly larger than base_thickness_m",
            ));
        }
        if self.hole_count == 0 {
            return Err(WorkflowError::MissingConfig("at least one mounting hole"));
        }
        let avail_span = self.base_width_m - 2.0 * self.edge_clearance_m;
        if avail_span < self.hole_diameter_m {
            return Err(WorkflowError::MissingConfig(
                "base_width_m wide enough for edge_clearance_m and hole_diameter_m",
            ));
        }
        if self.material.trim().is_empty() {
            return Err(WorkflowError::MissingConfig("non-empty material name"));
        }
        Ok(())
    }

    /// Closed 6-vertex L-section polygon in the XY plane (SI metres).
    pub fn profile_xy(&self) -> Vec<[f64; 2]> {
        vec![
            [0.0, 0.0],
            [self.base_length_m, 0.0],
            [self.base_length_m, self.base_thickness_m],
            [self.wall_thickness_m, self.base_thickness_m],
            [self.wall_thickness_m, self.wall_height_m],
            [0.0, self.wall_height_m],
        ]
    }
}

/// Builds the parametric L-bracket [`CadDocument`] without invoking an external
/// kernel (useful for headless editing, UI previews, and persistence tests).
pub fn build_l_bracket_document_preview(
    params: &LBracketParams,
) -> Result<BracketModel, WorkflowError> {
    params.validate()?;
    let mut doc = CadDocument::new("l-bracket-parametric");
    let part = doc.add_part("LBracket");
    let base = doc.add_feature(
        &part,
        "LProfileExtrude",
        CadOperation::Extrude {
            polygon_xy: params.profile_xy(),
            depth_m: params.base_width_m,
            symmetric: false,
        },
        vec![],
    )?;

    let usable_x = params.base_length_m - params.wall_thickness_m;
    let hole_x = params.wall_thickness_m + usable_x * 0.5;
    for i in 0..params.hole_count {
        let y = if params.hole_count == 1 {
            params.base_width_m * 0.5
        } else {
            let step = (params.base_width_m - 2.0 * params.edge_clearance_m)
                / (params.hole_count as f64 - 1.0);
            params.edge_clearance_m + step * i as f64
        };
        doc.add_feature(
            &part,
            &format!("MountingHole_{}", i + 1),
            CadOperation::HoleAt {
                center_xy_m: [hole_x, y],
                diameter_m: params.hole_diameter_m,
                depth_m: params.base_thickness_m,
                through_all: true,
            },
            vec![base.clone()],
        )?;
    }

    doc.set_engineering_model(EngineeringModel {
        schema_version: ENGINEERING_SCHEMA_VERSION.into(),
        material: Some(params.material.clone()),
        mesh: Some(MeshSettings {
            global_size_m: params.mesh_size_m,
            min_size_m: Some(params.mesh_size_m * 0.5),
            max_size_m: Some(params.mesh_size_m * 1.5),
            element_family: "tet4".into(),
        }),
        structural: Some(StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: Some("LoadFace_01".into()),
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: params.load_magnitude_n,
        }),
        last_analysis: None,
    })?;
    Ok(BracketModel {
        document: doc,
        part_id: part,
    })
}

/// Builds the parametric L-bracket and anchors `FixedSupport_01` (outer wall
/// face `x = 0`) and `LoadFace_01` (distal base face `x = base_length_m`)
/// against real exact-kernel topology.
pub fn build_l_bracket_document(
    params: &LBracketParams,
    kernel: &dyn GeometryKernel,
    cad_dir: &Path,
    cancel: &CancelToken,
) -> Result<BracketModel, WorkflowError> {
    let mut model = build_l_bracket_document_preview(params)?;
    let first = model
        .document
        .recompute_exact(&model.part_id, kernel, &cad_dir.join("lbracket-init"), cancel)?;
    let topology = first
        .topology
        .as_ref()
        .ok_or(WorkflowError::MissingConfig("kernel topology for L-bracket"))?;
    let base_feature_id = model
        .document
        .parts
        .first()
        .and_then(|p| p.features.first())
        .map(|f| f.id.clone())
        .ok_or(WorkflowError::MissingConfig("base L-profile feature"))?;
    let fixed_face = topology
        .faces
        .iter()
        .find(|f| f.centroid_m[0].abs() < 1e-6)
        .map(|f| f.kernel_id)
        .ok_or(WorkflowError::MissingConfig("FixedSupport_01 face at x = 0"))?;
    let load_face = topology
        .faces
        .iter()
        .find(|f| (f.centroid_m[0] - params.base_length_m).abs() < 1e-6)
        .map(|f| f.kernel_id)
        .ok_or(WorkflowError::MissingConfig("LoadFace_01 face at x = base_length_m"))?;
    model.document.anchor_exact_face_by_id(
        "FixedSupport_01",
        topology,
        fixed_face,
        Some(base_feature_id.clone()),
    )?;
    model.document.anchor_exact_face_by_id(
        "LoadFace_01",
        topology,
        load_face,
        Some(base_feature_id),
    )?;
    Ok(model)
}

/// Builds the standard bracket document: an 80 x 40 x 10 mm plate with one
/// 10 mm through hole, persistent end faces anchored from a first exact
/// recompute, and the aluminium / 4 mm mesh / 120 N setup stored in the
/// document's engineering model.
///
/// This is only model construction. The analysis runs through
/// [`run_structural_workflow`], which is the single verified pipeline.
pub fn build_bracket_document(
    kernel: &dyn GeometryKernel,
    cad_dir: &Path,
    cancel: &CancelToken,
) -> Result<BracketModel, WorkflowError> {
    let mut doc = CadDocument::new("bracket-demo");
    let part = doc.add_part("Bracket");
    let base = doc.add_feature(
        &part,
        "Plate",
        CadOperation::Extrude {
            polygon_xy: vec![
                [0.0, 0.0],
                [0.08, 0.0],
                [0.08, 0.04],
                [0.0, 0.04],
            ],
            depth_m: 0.01,
            symmetric: false,
        },
        vec![],
    )?;
    let first = doc.recompute_exact(&part, kernel, &cad_dir.join("cad-first"), cancel)?;
    let topology = first
        .topology
        .as_ref()
        .ok_or(WorkflowError::MissingConfig("kernel topology for the bracket plate"))?;
    let fixed_face = topology
        .faces
        .iter()
        .find(|f| f.centroid_m[0].abs() < 1e-6)
        .map(|f| f.kernel_id)
        .ok_or(WorkflowError::MissingConfig("fixed-end face at x = 0 on the bracket plate"))?;
    let load_face = topology
        .faces
        .iter()
        .find(|f| (f.centroid_m[0] - 0.08).abs() < 1e-6)
        .map(|f| f.kernel_id)
        .ok_or(WorkflowError::MissingConfig("load-end face at x = 80 mm on the bracket plate"))?;
    doc.anchor_exact_face_by_id("fixed_end", topology, fixed_face, Some(base.clone()))?;
    doc.anchor_exact_face_by_id("load_end", topology, load_face, Some(base.clone()))?;
    doc.add_feature(
        &part,
        "MountingHole",
        CadOperation::HoleAt {
            center_xy_m: [0.04, 0.02],
            diameter_m: 0.01,
            depth_m: 0.01,
            through_all: true,
        },
        vec![base],
    )?;
    doc.set_engineering_model(EngineeringModel {
        schema_version: ENGINEERING_SCHEMA_VERSION.into(),
        material: Some("Al 7075-T6".into()),
        mesh: Some(MeshSettings {
            global_size_m: 0.004,
            min_size_m: Some(0.002),
            max_size_m: Some(0.006),
            element_family: "tet4".into(),
        }),
        structural: Some(StructuralSetup {
            fixed_face_names: vec!["fixed_end".into()],
            force_face_name: Some("load_end".into()),
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 120.0,
        }),
        last_analysis: None,
    })?;
    Ok(BracketModel {
        document: doc,
        part_id: part,
    })
}

fn name_to_kernel_face(
    exact: &ExactRecomputeReport,
    name: &str,
) -> Result<usize, WorkflowError> {
    for resolution in &exact.names {
        if let NameResolution::Resolved { name: n, rebuild_id, .. } = resolution {
            if n == name {
                let id = rebuild_id
                    .strip_prefix('F')
                    .and_then(|s| s.parse::<usize>().ok())
                    .ok_or_else(|| WorkflowError::UnresolvedFace {
                        name: name.to_string(),
                        reason: format!("kernel rebuild id '{rebuild_id}' is not a face id"),
                    })?;
                return Ok(id);
            }
        }
    }
    let reason = exact
        .names
        .iter()
        .find_map(|r| match r {
            NameResolution::Ambiguous { name: n, candidates } if n == name => Some(format!(
                "name is ambiguous between kernel faces {candidates:?}; reassign the name"
            )),
            NameResolution::Lost { name: n, reason } if n == name => Some(reason.clone()),
            _ => None,
        })
        .unwrap_or_else(|| {
            format!(
                "no stored persistent name '{name}'; anchor it with CadDocument::anchor_exact_face_by_id"
            )
        });
    Err(WorkflowError::UnresolvedFace {
        name: name.to_string(),
        reason,
    })
}

/// Runs the complete bracket-style workflow on one document part.
///
/// The document must carry an [`EngineeringModel`] with a material name, mesh
/// settings and structural setup (fixed faces, optional force face). On
/// success the last-analysis record is written into the document and results
/// are saved to `out_dir/results.json`.
pub fn run_structural_workflow(
    doc: &mut CadDocument,
    part_id: &str,
    kernel: &dyn GeometryKernel,
    out_dir: &Path,
    materials_dir: Option<&Path>,
    cancel: &CancelToken,
) -> Result<WorkflowReport, WorkflowError> {
    let engineering = doc
        .engineering
        .clone()
        .ok_or(WorkflowError::MissingConfig("material, mesh and structural setup"))?;
    engineering.validate()?;
    let material_name = engineering
        .material
        .clone()
        .ok_or(WorkflowError::MissingConfig("a material assignment"))?;
    let mesh_settings = engineering
        .mesh
        .clone()
        .ok_or(WorkflowError::MissingConfig("mesh settings"))?;
    let structural = engineering
        .structural
        .clone()
        .ok_or(WorkflowError::MissingConfig("structural boundary conditions"))?;
    if structural.fixed_face_names.is_empty() {
        return Err(WorkflowError::MissingConfig("at least one fixed-support face"));
    }

    std::fs::create_dir_all(out_dir).map_err(|source| WorkflowError::Io {
        path: out_dir.display().to_string(),
        source,
    })?;

    // 1. Exact CAD recompute through the geometry kernel.
    let cad_dir = out_dir.join("cad");
    let exact = doc.recompute_exact(part_id, kernel, &cad_dir, cancel)?;
    let step_path = PathBuf::from(
        exact
            .step_path
            .clone()
            .ok_or(WorkflowError::MissingConfig("a kernel STEP output"))?,
    );
    let topology: &KernelTopology = exact
        .topology
        .as_ref()
        .ok_or(WorkflowError::MissingConfig("kernel topology"))?;

    // 2. Real Gmsh volume mesh from the STEP solid.
    let msh_path = out_dir.join("mesh.msh");
    let volume = generate_volume_mesh_from_step_cancellable(
        &step_path,
        &msh_path,
        mesh_settings.global_size_m,
        mesh_settings.min_size_m,
        mesh_settings.max_size_m,
        cancel,
        Some(DEFAULT_MESH_TIMEOUT),
    )?;

    // 3. Map CAD faces to Gmsh surface groups.
    let tolerance = (mesh_settings.global_size_m * 0.05).max(1e-5);
    let bindings = map_cad_faces_to_surface_groups(&topology.faces, &volume, tolerance)?;

    let mut resolved_faces = Vec::new();
    let mut fixed_nodes: Vec<usize> = Vec::new();
    for name in &structural.fixed_face_names {
        let face_id = name_to_kernel_face(&exact, name)?;
        resolved_faces.push((name.clone(), face_id));
        let binding = bindings.get(&face_id).ok_or_else(|| WorkflowError::UnresolvedFace {
            name: name.clone(),
            reason: format!("kernel face {face_id} has no Gmsh surface binding"),
        })?;
        let nodes = volume
            .mesh
            .node_sets
            .get(&binding.surface_group)
            .ok_or_else(|| WorkflowError::UnresolvedFace {
                name: name.clone(),
                reason: format!("Gmsh surface group '{}' has no node set", binding.surface_group),
            })?;
        fixed_nodes.extend(nodes.iter().copied());
    }
    fixed_nodes.sort_unstable();
    fixed_nodes.dedup();
    if fixed_nodes.is_empty() {
        return Err(WorkflowError::EmptyFaceNodes {
            face: structural.fixed_face_names.join(", "),
        });
    }

    let mut point_loads: Vec<PointLoad> = Vec::new();
    if let Some(force_face) = &structural.force_face_name {
        let face_id = name_to_kernel_face(&exact, force_face)?;
        resolved_faces.push((force_face.clone(), face_id));
        let binding = bindings.get(&face_id).ok_or_else(|| WorkflowError::UnresolvedFace {
            name: force_face.clone(),
            reason: format!("kernel face {face_id} has no Gmsh surface binding"),
        })?;
        let nodes = volume
            .mesh
            .node_sets
            .get(&binding.surface_group)
            .ok_or_else(|| WorkflowError::UnresolvedFace {
                name: force_face.clone(),
                reason: format!("Gmsh surface group '{}' has no node set", binding.surface_group),
            })?;
        if nodes.is_empty() {
            return Err(WorkflowError::EmptyFaceNodes { face: force_face.clone() });
        }
        let d = structural.force_direction;
        if d.iter().any(|v| !v.is_finite()) {
            return Err(WorkflowError::BadLoadDirection(d));
        }
        let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if !len.is_finite() || len <= 0.0 {
            return Err(WorkflowError::BadLoadDirection(d));
        }
        let total = [
            d[0] / len * structural.force_magnitude_n,
            d[1] / len * structural.force_magnitude_n,
            d[2] / len * structural.force_magnitude_n,
        ];
        let triangles = volume
            .surface_triangles
            .get(&binding.surface_group)
            .ok_or_else(|| {
                WorkflowError::UnresolvedFace {
                    name: force_face.clone(),
                    reason: format!(
                        "Gmsh surface group '{}' has no Tri3 connectivity for load integration",
                        binding.surface_group
                    ),
                }
            })?;
        // Consistent nodal loads: for a constant traction over linear Tri3
        // boundary elements every vertex receives one third of its incident
        // triangles' area times the traction. Equal splitting per node would
        // put the load's resultant at the node average instead of the face
        // centroid and fabricate a spurious moment.
        let integrated = uniform_face_nodal_forces(&volume.mesh.nodes, triangles, total)?;
        let mut integrated_total = [0.0_f64; 3];
        for (node, force) in integrated {
            integrated_total[0] += force[0];
            integrated_total[1] += force[1];
            integrated_total[2] += force[2];
            point_loads.push(PointLoad {
                node,
                force,
                moment: [0.0; 3],
            });
        }
        // Guard against a silent mismatch between the triangle set and the
        // face resultant before the solve starts.
        for d in 0..3 {
            if (integrated_total[d] - total[d]).abs() > 1.0e-9 * total[d].abs().max(1.0) {
                return Err(WorkflowError::UnresolvedFace {
                    name: force_face.clone(),
                    reason: format!(
                        "integrated face load {integrated_total:?} N does not match requested total {total:?} N"
                    ),
                });
            }
        }
    }

    // 4. Linear static solve with the assigned material.
    let scene = StructScene {
        schema_version: CURRENT_SCHEMA_VERSION.to_string(),
        case_name: format!("{}-{}", doc.name, part_id),
        seed: 0,
        analysis: StructAnalysisKind::LinearStatic,
        material: material_name.clone(),
        bar_area_m2: 1.0e-4,
        sections: Default::default(),
        mesh: volume.mesh.clone(),
        dirichlet_bcs: Vec::new(),
        constraint_presets: vec![ConstraintPreset::Fixed { nodes: fixed_nodes }],
        point_loads,
        beam_loads: Vec::new(),
        face_pressures: Vec::new(),
        aero_field: None,
        gravity_mps2: None,
        centrifugal: None,
    };
    let material = load_material(&material_name, materials_dir)?;
    let run = run_struct_scene(&scene, materials_dir)?;

    // 5. Equilibrium validation: reactions must balance applied loads in
    // both force and moment about the global origin.
    let reaction = run.results.reaction_sum_n;
    let residual = [
        reaction[0] + run.results.applied_load_sum_n[0],
        reaction[1] + run.results.applied_load_sum_n[1],
        reaction[2] + run.results.applied_load_sum_n[2],
    ];
    let applied_mag = (run.results.applied_load_sum_n[0].powi(2)
        + run.results.applied_load_sum_n[1].powi(2)
        + run.results.applied_load_sum_n[2].powi(2))
    .sqrt();
    let residual_mag = (residual[0].powi(2) + residual[1].powi(2) + residual[2].powi(2)).sqrt();
    let tolerance = 1.0e-6 * applied_mag.max(1.0);
    if !residual_mag.is_finite() || residual_mag > tolerance {
        return Err(WorkflowError::NotInEquilibrium {
            residual,
            reaction,
            applied: run.results.applied_load_sum_n,
            tolerance,
        });
    }
    let reaction_moment = run.results.reaction_moment_sum_nm;
    let residual_moment = [
        reaction_moment[0] + run.results.applied_load_moment_sum_nm[0],
        reaction_moment[1] + run.results.applied_load_moment_sum_nm[1],
        reaction_moment[2] + run.results.applied_load_moment_sum_nm[2],
    ];
    let applied_moment_mag = (run.results.applied_load_moment_sum_nm[0].powi(2)
        + run.results.applied_load_moment_sum_nm[1].powi(2)
        + run.results.applied_load_moment_sum_nm[2].powi(2))
    .sqrt();
    let residual_moment_mag = (residual_moment[0].powi(2)
        + residual_moment[1].powi(2)
        + residual_moment[2].powi(2))
    .sqrt();
    let moment_tolerance = 1.0e-6 * applied_moment_mag.max(applied_mag).max(1.0);
    if !residual_moment_mag.is_finite() || residual_moment_mag > moment_tolerance {
        return Err(WorkflowError::NotInMomentEquilibrium {
            residual: residual_moment,
            reaction: reaction_moment,
            applied: run.results.applied_load_moment_sum_nm,
            tolerance: moment_tolerance,
        });
    }

    // 6. Failure assessment and factor of safety from the assigned material.
    let demands: Vec<ElementStressDemand> = run
        .results
        .element_stresses
        .iter()
        .map(|e| ElementStressDemand {
            element_id: e.element_id,
            voigt_stress_pa: e.voigt_stress_pa,
        })
        .collect();
    let policy = FailurePolicy::default();
    let failure = assess_failure(&material, &demands, &policy)?;

    // 7. Save results beside the document.
    let results_path = out_dir.join("results.json");
    let saved = WorkflowResults {
        schema_version: WORKFLOW_RESULTS_SCHEMA.into(),
        scene: scene.clone(),
        run: run.clone(),
        failure: failure.clone(),
        face_bindings: bindings.values().cloned().collect(),
    };
    saved.save(&results_path)?;

    // 8. Persist the analysis record in the document.
    let record = AnalysisRecord {
        run_id: run.receipt.run_id.clone(),
        solver: run.receipt.solver.clone(),
        material: material_name.clone(),
        mesh_size_m: mesh_settings.global_size_m,
        node_count: volume.mesh.nodes.len(),
        element_count: volume.mesh.elements.len(),
        max_displacement_m: run.results.max_displacement_m,
        max_von_mises_pa: run.results.max_von_mises_pa,
        min_safety_factor_yield: failure.min_safety_factor.or(run.results.min_safety_factor_yield),
        reaction_sum_n: reaction,
        applied_load_sum_n: run.results.applied_load_sum_n,
        results_hash: run.receipt.results_hash.clone(),
        results_path: Some(results_path.to_string_lossy().replace('\\', "/")),
    };
    let mut updated: EngineeringModel = engineering;
    updated.last_analysis = Some(record);
    doc.set_engineering_model(updated)?;

    Ok(WorkflowReport {
        exact,
        mesh: volume,
        face_bindings: bindings.into_values().collect(),
        resolved_faces,
        run,
        failure,
        results_path,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn l_bracket_params_validate_and_match_example_json() {
        let p = LBracketParams::default();
        p.validate().unwrap();
        assert_eq!(p.profile_xy().len(), 6);

        let mut bad = p.clone();
        bad.wall_thickness_m = bad.base_length_m;
        assert!(bad.validate().is_err());

        bad = p.clone();
        bad.wall_height_m = bad.base_thickness_m;
        assert!(bad.validate().is_err());

        bad = p.clone();
        bad.hole_count = 0;
        assert!(bad.validate().is_err());

        let raw = include_str!("../../../examples/structural/l_bracket/l_bracket_params.json");
        let parsed: LBracketParams = serde_json::from_str(raw).unwrap();
        parsed.validate().unwrap();
        assert_eq!(parsed, p);
    }

    #[test]
    fn l_bracket_document_preview_builds_features_and_persists() {
        let model = build_l_bracket_document_preview(&LBracketParams::default()).unwrap();
        let part = model.document.parts.first().unwrap();
        assert_eq!(part.features.len(), 3); // 1 L-profile extrude + 2 mounting holes
        let eng = model.document.engineering.as_ref().unwrap();
        assert_eq!(eng.material.as_deref(), Some("Al 7075-T6"));
        let st = eng.structural.as_ref().unwrap();
        assert_eq!(st.fixed_face_names, vec!["FixedSupport_01".to_string()]);
        assert_eq!(st.force_face_name.as_deref(), Some("LoadFace_01"));

        let json = serde_json::to_string_pretty(&model.document).unwrap();
        let reloaded = CadDocument::load_json(&json).unwrap();
        assert_eq!(reloaded.parts[0].features.len(), 3);
        assert_eq!(reloaded.engineering, model.document.engineering);
    }
}
