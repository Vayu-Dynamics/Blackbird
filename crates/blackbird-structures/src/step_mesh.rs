//! STEP -> Gmsh volume mesh (Tet4) with CAD face to mesh node-set mapping.
//!
//! Gmsh runs as a separate Python process (`scripts/bb_gmsh_worker.py`) and is
//! never linked. The worker creates one physical surface group per imported
//! OpenCASCADE face and writes ASCII MSH 2.2. This module parses that mesh,
//! keeps the Tet4 volume elements for the structural solver, records each
//! surface group as a node set, and maps exact-kernel faces to those node sets
//! by geometric signature (area, centre of mass, normal). A face that cannot
//! be matched uniquely is refused by name, never silently bound.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::Command;

use blackbird_cad::KernelFace;
use serde::{Deserialize, Serialize};

use crate::mesh::{ElementKind, ElementRecord, MeshError, StructMesh, parse_gmsh_msh2};

pub const MESH_PROTOCOL: &str = "bb-mesh/1";

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SurfaceGroup {
    pub tag: usize,
    pub area_m2: f64,
    pub center_of_mass_m: [f64; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
struct WorkerResponse {
    protocol: String,
    ok: bool,
    #[serde(default)]
    error: Option<String>,
    #[serde(default)]
    traceback: Option<String>,
    #[serde(default)]
    gmsh_version: Option<String>,
    #[serde(default)]
    surface_groups: BTreeMap<String, SurfaceGroup>,
}

/// Result of an external Gmsh volume meshing run.
#[derive(Debug, Clone)]
pub struct StepVolumeMesh {
    /// Volume-only Tet4 mesh. Surface groups are stored as `node_sets`
    /// (`face_<tag>`), not as mixed-dimensional elements.
    pub mesh: StructMesh,
    pub gmsh_version: String,
    pub surface_groups: BTreeMap<String, SurfaceGroup>,
    pub msh_path: PathBuf,
}

fn find_worker_script() -> Option<PathBuf> {
    if let Ok(path) = std::env::var("BLACKBIRD_GMSH_WORKER") {
        let p = PathBuf::from(path);
        if p.is_file() {
            return Some(p);
        }
    }
    let mut candidates = vec![PathBuf::from("scripts/bb_gmsh_worker.py")];
    if let Ok(exe) = std::env::current_exe() {
        let mut dir = exe.parent().map(Path::to_path_buf);
        while let Some(d) = dir {
            candidates.push(d.join("scripts/bb_gmsh_worker.py"));
            dir = d.parent().map(Path::to_path_buf);
        }
    }
    candidates.into_iter().find(|p| p.is_file())
}

fn python_with_gmsh(candidate: &str) -> bool {
    let mut command = Command::new(candidate);
    command
        .args(["-c", "import gmsh"])
        .stdin(std::process::Stdio::null())
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        command.creation_flags(CREATE_NO_WINDOW);
    }
    command.status().map(|s| s.success()).unwrap_or(false)
}

fn discover_gmsh_python() -> Option<String> {
    let mut candidates = Vec::new();
    for var in ["BLACKBIRD_GMSH_PYTHON", "BLACKBIRD_PYTHON"] {
        if let Ok(py) = std::env::var(var) {
            if !py.trim().is_empty() {
                candidates.push(py);
            }
        }
    }
    if cfg!(windows) {
        candidates.push(".tools/venv/Scripts/python.exe".to_string());
    } else {
        candidates.push(".tools/venv/bin/python".to_string());
    }
    candidates.push("python".to_string());
    candidates
        .into_iter()
        .find(|candidate| python_with_gmsh(candidate))
}

/// Runs the external Gmsh worker on a STEP file and returns a volume-only
/// Tet4 mesh plus the Gmsh surface groups.
pub fn generate_volume_mesh_from_step(
    input_step: &Path,
    out_msh: &Path,
    global_size_m: f64,
    min_size_m: Option<f64>,
    max_size_m: Option<f64>,
) -> Result<StepVolumeMesh, MeshError> {
    if !global_size_m.is_finite() || global_size_m <= 0.0 {
        return Err(MeshError::InvalidMesh(format!(
            "global_size_m must be finite and positive, got {global_size_m}"
        )));
    }
    if !input_step.is_file() {
        return Err(MeshError::Io {
            path: input_step.display().to_string(),
            source: std::io::Error::new(std::io::ErrorKind::NotFound, "STEP input not found"),
        });
    }
    let python = discover_gmsh_python().ok_or_else(|| {
        MeshError::GmshUnavailable(
            "no Python interpreter with the 'gmsh' module was found (checked BLACKBIRD_GMSH_PYTHON, BLACKBIRD_PYTHON, .tools/venv and python on PATH); run scripts/setup-external-tools.ps1".into(),
        )
    })?;
    let worker = find_worker_script().ok_or_else(|| {
        MeshError::GmshUnavailable(
            "scripts/bb_gmsh_worker.py was not found; set BLACKBIRD_GMSH_WORKER or run from the repository root".into(),
        )
    })?;
    if let Some(parent) = out_msh.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|source| MeshError::Io {
                path: parent.display().to_string(),
                source,
            })?;
        }
    }
    let request_path = out_msh.with_extension("mesh-request.json");
    let response_path = out_msh.with_extension("mesh-response.json");
    let request = serde_json::json!({
        "protocol": MESH_PROTOCOL,
        "input_step": input_step.to_string_lossy().replace('\\', "/"),
        "output_msh": out_msh.to_string_lossy().replace('\\', "/"),
        "global_size_m": global_size_m,
        "min_size_m": min_size_m,
        "max_size_m": max_size_m,
    });
    std::fs::write(
        &request_path,
        serde_json::to_string_pretty(&request).unwrap_or_default(),
    )
    .map_err(|source| MeshError::Io {
        path: request_path.display().to_string(),
        source,
    })?;
    let _ = std::fs::remove_file(&response_path);
    let mut command = Command::new(&python);
    command.arg(&worker).arg(&request_path).arg(&response_path);
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        command.creation_flags(CREATE_NO_WINDOW);
    }
    let output = command.output().map_err(|e| {
        MeshError::GmshUnavailable(format!("could not start Gmsh worker '{python}': {e}"))
    })?;
    let response_text = std::fs::read_to_string(&response_path).map_err(|e| MeshError::Io {
        path: response_path.display().to_string(),
        source: e,
    })?;
    let response: WorkerResponse = serde_json::from_str(&response_text).map_err(|e| {
        MeshError::MshParse(format!("Gmsh worker response is not valid JSON: {e}"))
    })?;
    if response.protocol != MESH_PROTOCOL {
        return Err(MeshError::MshParse(format!(
            "Gmsh worker protocol '{}' does not match '{MESH_PROTOCOL}'",
            response.protocol
        )));
    }
    if !response.ok {
        let detail = response
            .error
            .clone()
            .unwrap_or_else(|| "worker reported failure".into());
        let stderr_tail = response.traceback.clone().unwrap_or_default();
        return Err(MeshError::GmshFailed {
            code: output.status.code().unwrap_or(-1),
            stderr: format!("{detail}\n{stderr_tail}"),
        });
    }
    let raw = std::fs::read_to_string(out_msh).map_err(|source| MeshError::Io {
        path: out_msh.display().to_string(),
        source,
    })?;
    let parsed = parse_gmsh_msh2(&raw)?;

    // Split the mixed Gmsh output: Tet4 -> volume elements, Tri3 -> node sets
    // named by their physical surface group.
    let mut volume_elements: Vec<ElementRecord> = Vec::new();
    let mut surface_nodes: BTreeMap<String, Vec<usize>> = BTreeMap::new();
    for element in parsed.elements {
        match element.kind {
            ElementKind::Tet4 => {
                let mut e = element;
                e.id = volume_elements.len();
                volume_elements.push(e);
            }
            ElementKind::Tri3 => {
                let group = element
                    .physical_tag
                    .clone()
                    .unwrap_or_else(|| "surface".to_string());
                let entry = surface_nodes.entry(group).or_default();
                for node in &element.nodes {
                    if !entry.contains(node) {
                        entry.push(*node);
                    }
                }
            }
            other => {
                return Err(MeshError::InvalidMesh(format!(
                    "Gmsh volume mesh contains unsupported element kind {other:?}; only Tet4 volume elements and Tri3 boundary surfaces are accepted"
                )));
            }
        }
    }
    if volume_elements.is_empty() {
        return Err(MeshError::InvalidMesh(
            "Gmsh produced no Tet4 volume elements for the STEP solid".into(),
        ));
    }
    for nodes in surface_nodes.values_mut() {
        nodes.sort_unstable();
    }
    let volume_ids: Vec<usize> = volume_elements.iter().map(|e| e.id).collect();
    let mut element_sets: std::collections::HashMap<String, Vec<usize>> =
        std::collections::HashMap::new();
    element_sets.insert("volume".to_string(), volume_ids);
    let mesh = StructMesh {
        nodes: parsed.nodes,
        elements: volume_elements,
        node_sets: surface_nodes.into_iter().collect(),
        element_sets,
    };
    let report = mesh.validate();
    if !report.valid {
        return Err(MeshError::InvalidMesh(format!(
            "Gmsh STEP volume mesh failed validation: {}",
            report.errors.join("; ")
        )));
    }
    Ok(StepVolumeMesh {
        mesh,
        gmsh_version: response.gmsh_version.unwrap_or_else(|| "unknown".into()),
        surface_groups: response.surface_groups,
        msh_path: out_msh.to_path_buf(),
    })
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FaceMeshBinding {
    pub kernel_face_id: usize,
    pub surface_group: String,
    pub node_count: usize,
}

fn centroid_distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

/// Maps each CAD face to the Gmsh physical surface with a matching area and
/// centre of mass. Returns the binding per kernel face id; an unmatched or
/// ambiguous face is a named error.
pub fn map_cad_faces_to_surface_groups(
    faces: &[KernelFace],
    volume: &StepVolumeMesh,
    length_tolerance_m: f64,
) -> Result<BTreeMap<usize, FaceMeshBinding>, MeshError> {
    let mut bindings = BTreeMap::new();
    for face in faces {
        let mut matches: Vec<(&String, &SurfaceGroup, f64)> = volume
            .surface_groups
            .iter()
            .filter_map(|(name, group)| {
                let area_ref = face.area_m2.max(group.area_m2);
                if area_ref <= 0.0 {
                    return None;
                }
                let area_rel = (face.area_m2 - group.area_m2).abs() / area_ref;
                let dist = centroid_distance(face.centroid_m, group.center_of_mass_m);
                if area_rel <= 0.05 && dist <= length_tolerance_m {
                    Some((name, group, area_rel + dist / length_tolerance_m * 0.01))
                } else {
                    None
                }
            })
            .collect();
        matches.sort_by(|a, b| a.2.total_cmp(&b.2));
        match matches.as_slice() {
            [] => {
                return Err(MeshError::InvalidMesh(format!(
                    "CAD face {} (area {:.6} m^2, centroid {:?}) has no matching Gmsh surface group; Gmsh surface groups: {:?}",
                    face.kernel_id, face.area_m2, face.centroid_m,
                    volume.surface_groups.keys().collect::<Vec<_>>()
                )));
            }
            [(name, _, score), (_, _, second), ..] if (second - score).abs() < 0.05 => {
                return Err(MeshError::InvalidMesh(format!(
                    "CAD face {} matches more than one Gmsh surface group equally well (best '{}'); refine the mesh size or check duplicate faces",
                    face.kernel_id, name
                )));
            }
            [(name, _, _), ..] => {
                let nodes = volume.mesh.node_sets.get(*name).map(|n| n.len()).unwrap_or(0);
                if nodes == 0 {
                    return Err(MeshError::InvalidMesh(format!(
                        "Gmsh surface group '{name}' has no nodes in the volume mesh"
                    )));
                }
                bindings.insert(
                    face.kernel_id,
                    FaceMeshBinding {
                        kernel_face_id: face.kernel_id,
                        surface_group: (*name).clone(),
                        node_count: nodes,
                    },
                );
            }
        }
    }
    Ok(bindings)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn protocol_constant_matches_worker() {
        assert_eq!(MESH_PROTOCOL, "bb-mesh/1");
    }

    #[test]
    fn missing_step_is_a_named_io_error_before_any_process() {
        let err = generate_volume_mesh_from_step(
            Path::new("no-such-input.step"),
            Path::new("out.msh"),
            0.01,
            None,
            None,
        )
        .unwrap_err();
        assert!(matches!(err, MeshError::Io { .. }), "{err:?}");
    }
}
