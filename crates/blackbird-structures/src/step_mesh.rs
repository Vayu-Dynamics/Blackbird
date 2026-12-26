// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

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
use std::process::{Child, Command, ExitStatus, Stdio};
use std::time::{Duration, Instant};

use blackbird_cad::KernelFace;
use blackbird_core::cancel::CancelToken;
use serde::{Deserialize, Serialize};

use crate::mesh::{parse_gmsh_msh2, ElementKind, ElementRecord, MeshError, StructMesh};

pub const MESH_PROTOCOL: &str = "bb-mesh/1";

/// Default wall-clock bound for one external Gmsh worker run. A mesher that
/// hangs (broken OCC kernel, huge refinement) is killed and reported by name
/// instead of blocking the caller forever.
pub const DEFAULT_MESH_TIMEOUT: Duration = Duration::from_secs(600);

/// Poll interval for the worker's `try_wait` loop.
const WORKER_POLL_INTERVAL: Duration = Duration::from_millis(10);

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
    /// Boundary Tri3 connectivity per Gmsh physical surface group. Kept so a
    /// face load can be integrated consistently over the surface triangles
    /// (each linear triangle gives one third of its area to each vertex)
    /// instead of being split equally across the node set.
    pub surface_triangles: BTreeMap<String, Vec<[usize; 3]>>,
    /// Boundary Quad4 connectivity per Gmsh physical surface group. Gmsh can
    /// emit quadrilaterals on a surface; they are integrated by splitting each
    /// quad along its (0,2) diagonal into two Tri3 contributions so the total
    /// area and centroid are preserved.
    pub surface_quads: BTreeMap<String, Vec<[usize; 4]>>,
    pub msh_path: PathBuf,
}

/// Area weights for a constant uniform load over a Tri3 surface mesh.
///
/// For a linear triangle with area `A`, the consistent nodal load of a uniform
/// traction `t` (force per area) is `A/3 * t` at each of its three nodes. A
/// node's tributary area is therefore the sum of `A/3` over its incident
/// triangles. The weights sum to the total surface area.
pub fn tri3_tributary_areas(
    nodes: &[[f64; 3]],
    triangles: &[[usize; 3]],
) -> Result<BTreeMap<usize, f64>, MeshError> {
    if triangles.is_empty() {
        return Err(MeshError::InvalidMesh(
            "surface load face has no Tri3 triangles to integrate over".into(),
        ));
    }
    let mut areas: BTreeMap<usize, f64> = BTreeMap::new();
    for (ti, tri) in triangles.iter().enumerate() {
        for &nid in tri {
            if nid >= nodes.len() {
                return Err(MeshError::InvalidMesh(format!(
                    "surface triangle {ti} references out-of-range node {nid} (node count {})",
                    nodes.len()
                )));
            }
        }
        let a = nodes[tri[0]];
        let b = nodes[tri[1]];
        let c = nodes[tri[2]];
        let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let cr = [
            ab[1] * ac[2] - ab[2] * ac[1],
            ab[2] * ac[0] - ab[0] * ac[2],
            ab[0] * ac[1] - ab[1] * ac[0],
        ];
        let area = 0.5 * (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();
        if !area.is_finite() || area <= 0.0 {
            return Err(MeshError::InvalidMesh(format!(
                "surface triangle {ti} is degenerate (area {area:.3e} m^2)"
            )));
        }
        for &nid in tri {
            *areas.entry(nid).or_insert(0.0) += area / 3.0;
        }
    }
    Ok(areas)
}

/// Consistent nodal force distribution for a uniform total force applied over
/// a Tri3 face. Returns `(node, force)` pairs whose vector sum is exactly the
/// requested total (to round-off), weighted by each node's tributary area.
pub fn uniform_face_nodal_forces(
    nodes: &[[f64; 3]],
    triangles: &[[usize; 3]],
    total_force: [f64; 3],
) -> Result<Vec<(usize, [f64; 3])>, MeshError> {
    if total_force.iter().any(|v| !v.is_finite()) {
        return Err(MeshError::InvalidMesh(format!(
            "face load total force must be finite, got {total_force:?}"
        )));
    }
    let areas = tri3_tributary_areas(nodes, triangles)?;
    let total_area: f64 = areas.values().sum();
    if !total_area.is_finite() || total_area <= 0.0 {
        return Err(MeshError::InvalidMesh(format!(
            "surface load face has non-positive total area {total_area:.3e} m^2"
        )));
    }
    Ok(areas
        .into_iter()
        .map(|(node, area)| {
            let fraction = area / total_area;
            (
                node,
                [
                    total_force[0] * fraction,
                    total_force[1] * fraction,
                    total_force[2] * fraction,
                ],
            )
        })
        .collect())
}

/// Computes the area vector `0.5 * cross(b - a, c - a)` of one linear
/// triangle (magnitude = area, direction = right-hand normal), checking node
/// indices and refusing a degenerate triangle by name.
fn tri_area_vector(
    nodes: &[[f64; 3]],
    tri: [usize; 3],
    label: &str,
) -> Result<[f64; 3], MeshError> {
    for &nid in &tri {
        if nid >= nodes.len() {
            return Err(MeshError::InvalidMesh(format!(
                "{label} references out-of-range node {nid} (node count {})",
                nodes.len()
            )));
        }
    }
    let a = nodes[tri[0]];
    let b = nodes[tri[1]];
    let c = nodes[tri[2]];
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let nv = [
        0.5 * (ab[1] * ac[2] - ab[2] * ac[1]),
        0.5 * (ab[2] * ac[0] - ab[0] * ac[2]),
        0.5 * (ab[0] * ac[1] - ab[1] * ac[0]),
    ];
    let area = (nv[0] * nv[0] + nv[1] * nv[1] + nv[2] * nv[2]).sqrt();
    if !area.is_finite() || area <= 0.0 {
        return Err(MeshError::InvalidMesh(format!(
            "{label} is degenerate (area {area:.3e} m^2)"
        )));
    }
    Ok(nv)
}

/// Area weights for a constant uniform load over Tri3 and Quad4 boundary
/// elements. A linear Tri3 gives `A/3` to each of its three vertices. A Quad4
/// is split along its (0,2) diagonal into two triangles, each contributing
/// `A/3` to its vertices; for a planar quad this preserves its area and
/// centroid. The weights sum to the total surface area.
pub fn surface_tributary_areas(
    nodes: &[[f64; 3]],
    triangles: &[[usize; 3]],
    quads: &[[usize; 4]],
) -> Result<BTreeMap<usize, f64>, MeshError> {
    if triangles.is_empty() && quads.is_empty() {
        return Err(MeshError::InvalidMesh(
            "surface load face has no Tri3/Quad4 elements to integrate over".into(),
        ));
    }
    let mut areas: BTreeMap<usize, f64> = BTreeMap::new();
    for (ti, tri) in triangles.iter().enumerate() {
        let nv = tri_area_vector(nodes, *tri, &format!("surface triangle {ti}"))?;
        let area = (nv[0] * nv[0] + nv[1] * nv[1] + nv[2] * nv[2]).sqrt();
        for &nid in tri {
            *areas.entry(nid).or_insert(0.0) += area / 3.0;
        }
    }
    for (qi, quad) in quads.iter().enumerate() {
        for &nid in quad {
            if nid >= nodes.len() {
                return Err(MeshError::InvalidMesh(format!(
                    "surface quad {qi} references out-of-range node {nid} (node count {})",
                    nodes.len()
                )));
            }
        }
        for (si, sub) in [[quad[0], quad[1], quad[2]], [quad[0], quad[2], quad[3]]]
            .into_iter()
            .enumerate()
        {
            let nv = tri_area_vector(nodes, sub, &format!("surface quad {qi} half-triangle {si}"))?;
            let area = (nv[0] * nv[0] + nv[1] * nv[1] + nv[2] * nv[2]).sqrt();
            for &nid in &sub {
                *areas.entry(nid).or_insert(0.0) += area / 3.0;
            }
        }
    }
    Ok(areas)
}

/// Total area of a Tri3/Quad4 surface patch in m².
pub fn surface_area(
    nodes: &[[f64; 3]],
    triangles: &[[usize; 3]],
    quads: &[[usize; 4]],
) -> Result<f64, MeshError> {
    let areas = surface_tributary_areas(nodes, triangles, quads)?;
    let total: f64 = areas.values().sum();
    if !total.is_finite() || total <= 0.0 {
        return Err(MeshError::InvalidMesh(format!(
            "surface load face has non-positive total area {total:.3e} m^2"
        )));
    }
    Ok(total)
}

/// Explicit surface load for consistent `∫ N^T t dA` integration over Tri3
/// (and Quad4) boundary elements. Every variant states its own physical unit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SurfaceLoad {
    /// Total resultant force vector in newtons [N]. Distributed proportional
    /// to tributary area so the resultant vector and its moment are conserved.
    TotalForce([f64; 3]),
    /// Uniform pressure in pascals [Pa] (N/m²). Positive pressure is
    /// compressive and acts inward, opposite the outward face normal. Each
    /// element receives `-p * n_out * A_e`; `n_out` is the element normal
    /// oriented to agree with [Self::UniformPressure]'s supplied CAD face
    /// normal, so reversed mesh winding does not change the physical load.
    UniformPressure {
        pressure_pa: f64,
        outward_normal: [f64; 3],
    },
    /// Uniform surface traction in pascals [Pa] (N/m²) in global axes. The
    /// integration is orientation-independent: `∫ N^T t dA`.
    Traction([f64; 3]),
}

fn nodal_from_traction(areas: &BTreeMap<usize, f64>, traction: [f64; 3]) -> Vec<(usize, [f64; 3])> {
    areas
        .iter()
        .map(|(&node, &area)| {
            (
                node,
                [traction[0] * area, traction[1] * area, traction[2] * area],
            )
        })
        .collect()
}

/// Integrates one [SurfaceLoad] consistently over Tri3/Quad4 surface elements
/// and returns `(node, force [N])` pairs whose vector sum equals the physical
/// resultant. Invalid inputs (empty element set, out-of-range index,
/// degenerate element, non-finite load, zero outward normal) are refused by
/// name; a load is never silently dropped or replaced by equal splitting.
pub fn integrate_surface_load(
    nodes: &[[f64; 3]],
    triangles: &[[usize; 3]],
    quads: &[[usize; 4]],
    load: SurfaceLoad,
) -> Result<Vec<(usize, [f64; 3])>, MeshError> {
    match load {
        SurfaceLoad::TotalForce(total) => {
            if total.iter().any(|v| !v.is_finite()) {
                return Err(MeshError::InvalidMesh(format!(
                    "total force load must be finite, got {total:?}"
                )));
            }
            let areas = surface_tributary_areas(nodes, triangles, quads)?;
            let total_area: f64 = areas.values().sum();
            if !total_area.is_finite() || total_area <= 0.0 {
                return Err(MeshError::InvalidMesh(format!(
                    "surface load face has non-positive total area {total_area:.3e} m^2"
                )));
            }
            Ok(areas
                .into_iter()
                .map(|(node, area)| {
                    let fraction = area / total_area;
                    (
                        node,
                        [
                            total[0] * fraction,
                            total[1] * fraction,
                            total[2] * fraction,
                        ],
                    )
                })
                .collect())
        }
        SurfaceLoad::UniformPressure {
            pressure_pa,
            outward_normal,
        } => {
            if !pressure_pa.is_finite() {
                return Err(MeshError::InvalidMesh(format!(
                    "uniform pressure must be finite, got {pressure_pa}"
                )));
            }
            if outward_normal.iter().any(|v| !v.is_finite()) {
                return Err(MeshError::InvalidMesh(format!(
                    "outward normal must be finite, got {outward_normal:?}"
                )));
            }
            let nlen = (outward_normal[0] * outward_normal[0]
                + outward_normal[1] * outward_normal[1]
                + outward_normal[2] * outward_normal[2])
                .sqrt();
            if !nlen.is_finite() || nlen <= 0.0 {
                return Err(MeshError::InvalidMesh(
                    "outward normal for a uniform pressure load must be non-zero".into(),
                ));
            }
            let hint = [
                outward_normal[0] / nlen,
                outward_normal[1] / nlen,
                outward_normal[2] / nlen,
            ];
            if triangles.is_empty() && quads.is_empty() {
                return Err(MeshError::InvalidMesh(
                    "surface load face has no Tri3/Quad4 elements to integrate over".into(),
                ));
            }
            let mut forces: BTreeMap<usize, [f64; 3]> = BTreeMap::new();
            let mut add_sub = |sub: [usize; 3], label: String| -> Result<(), MeshError> {
                let mut nv = tri_area_vector(nodes, sub, &label)?;
                let dot = nv[0] * hint[0] + nv[1] * hint[1] + nv[2] * hint[2];
                if dot < 0.0 {
                    nv = [-nv[0], -nv[1], -nv[2]];
                }
                // Compressive pressure = -p * n_out; distribute A/3 to each vertex.
                for &nid in &sub {
                    let f = forces.entry(nid).or_insert([0.0; 3]);
                    for d in 0..3 {
                        f[d] += -pressure_pa * nv[d] / 3.0;
                    }
                }
                Ok(())
            };
            for (ti, tri) in triangles.iter().enumerate() {
                add_sub(*tri, format!("surface triangle {ti}"))?;
            }
            for (qi, quad) in quads.iter().enumerate() {
                for &nid in quad {
                    if nid >= nodes.len() {
                        return Err(MeshError::InvalidMesh(format!(
                            "surface quad {qi} references out-of-range node {nid} (node count {})",
                            nodes.len()
                        )));
                    }
                }
                add_sub(
                    [quad[0], quad[1], quad[2]],
                    format!("surface quad {qi} half-triangle 0"),
                )?;
                add_sub(
                    [quad[0], quad[2], quad[3]],
                    format!("surface quad {qi} half-triangle 1"),
                )?;
            }
            Ok(forces.into_iter().collect())
        }
        SurfaceLoad::Traction(traction) => {
            if traction.iter().any(|v| !v.is_finite()) {
                return Err(MeshError::InvalidMesh(format!(
                    "surface traction must be finite, got {traction:?}"
                )));
            }
            let areas = surface_tributary_areas(nodes, triangles, quads)?;
            Ok(nodal_from_traction(&areas, traction))
        }
    }
}

/// Waits for a spawned worker with cooperative cancellation and a wall-clock
/// timeout. On either stop condition the child is killed and reaped before the
/// named error is returned; no orphan worker is left running.
fn wait_for_worker(
    child: &mut Child,
    cancel: &CancelToken,
    timeout: Option<Duration>,
    input_path: &Path,
    started: Instant,
) -> Result<ExitStatus, MeshError> {
    loop {
        if cancel.is_cancelled() {
            let _ = child.kill();
            let _ = child.wait();
            return Err(MeshError::GmshCancelled {
                path: input_path.display().to_string(),
            });
        }
        match child.try_wait() {
            Ok(Some(status)) => return Ok(status),
            Ok(None) => {}
            Err(source) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(MeshError::Io {
                    path: input_path.display().to_string(),
                    source,
                });
            }
        }
        if let Some(limit) = timeout {
            let elapsed = started.elapsed();
            if elapsed >= limit {
                let _ = child.kill();
                let _ = child.wait();
                return Err(MeshError::GmshTimeout {
                    path: input_path.display().to_string(),
                    timeout_s: limit.as_secs_f64(),
                });
            }
        }
        std::thread::sleep(WORKER_POLL_INTERVAL);
    }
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
/// Tet4 mesh plus the Gmsh surface groups. Uses the default 10-minute
/// timeout and an uncancelled token; callers that need cancellation or a
/// different timeout use [`generate_volume_mesh_from_step_cancellable`].
pub fn generate_volume_mesh_from_step(
    input_step: &Path,
    out_msh: &Path,
    global_size_m: f64,
    min_size_m: Option<f64>,
    max_size_m: Option<f64>,
) -> Result<StepVolumeMesh, MeshError> {
    generate_volume_mesh_from_step_cancellable(
        input_step,
        out_msh,
        global_size_m,
        min_size_m,
        max_size_m,
        &CancelToken::never(),
        Some(DEFAULT_MESH_TIMEOUT),
    )
}

/// Runs the external Gmsh worker with cooperative cancellation and an
/// optional wall-clock timeout. The worker is a separate process; on cancel
/// or timeout it is killed and reaped and the result is a named
/// [`MeshError::GmshCancelled`] / [`MeshError::GmshTimeout`].
#[allow(clippy::too_many_arguments)]
pub fn generate_volume_mesh_from_step_cancellable(
    input_step: &Path,
    out_msh: &Path,
    global_size_m: f64,
    min_size_m: Option<f64>,
    max_size_m: Option<f64>,
    cancel: &CancelToken,
    timeout: Option<Duration>,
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
    if cancel.is_cancelled() {
        return Err(MeshError::GmshCancelled {
            path: input_step.display().to_string(),
        });
    }
    let mut command = Command::new(&python);
    command
        .arg(&worker)
        .arg(&request_path)
        .arg(&response_path)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        command.creation_flags(CREATE_NO_WINDOW);
    }
    let started = Instant::now();
    let mut child = command.spawn().map_err(|e| {
        MeshError::GmshUnavailable(format!("could not start Gmsh worker '{python}': {e}"))
    })?;
    let status = wait_for_worker(&mut child, cancel, timeout, input_step, started)?;
    let response_text = std::fs::read_to_string(&response_path).map_err(|e| MeshError::Io {
        path: response_path.display().to_string(),
        source: e,
    })?;
    let response: WorkerResponse = serde_json::from_str(&response_text)
        .map_err(|e| MeshError::MshParse(format!("Gmsh worker response is not valid JSON: {e}")))?;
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
            code: status.code().unwrap_or(-1),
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
    let mut surface_triangles: BTreeMap<String, Vec<[usize; 3]>> = BTreeMap::new();
    let mut surface_quads: BTreeMap<String, Vec<[usize; 4]>> = BTreeMap::new();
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
                let entry = surface_nodes.entry(group.clone()).or_default();
                for node in &element.nodes {
                    if !entry.contains(node) {
                        entry.push(*node);
                    }
                }
                surface_triangles.entry(group).or_default().push([
                    element.nodes[0],
                    element.nodes[1],
                    element.nodes[2],
                ]);
            }
            ElementKind::Quad4 => {
                let group = element
                    .physical_tag
                    .clone()
                    .unwrap_or_else(|| "surface".to_string());
                let entry = surface_nodes.entry(group.clone()).or_default();
                for node in &element.nodes {
                    if !entry.contains(node) {
                        entry.push(*node);
                    }
                }
                surface_quads.entry(group).or_default().push([
                    element.nodes[0],
                    element.nodes[1],
                    element.nodes[2],
                    element.nodes[3],
                ]);
            }
            other => {
                return Err(MeshError::InvalidMesh(format!(
                    "Gmsh volume mesh contains unsupported element kind {other:?}; only Tet4 volume elements and Tri3/Quad4 boundary surfaces are accepted"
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
        surface_triangles,
        surface_quads,
        msh_path: out_msh.to_path_buf(),
    })
}

/// Default relative area tolerance for matching a CAD face to a Gmsh
/// surface group.
pub const DEFAULT_FACE_AREA_REL_TOL: f64 = 0.05;
/// Default minimum score gap between the best and second-best association
/// candidate; closer scores are refused as ambiguous.
pub const DEFAULT_FACE_AMBIGUITY_SCORE_GAP: f64 = 0.05;

/// Tolerance policy for matching CAD faces to Gmsh surface groups. Every
/// binding records the policy it was produced under, so a mesh-to-geometry
/// association carries its own tolerance provenance.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct FaceAssociationTolerance {
    /// Maximum relative area difference |A_cad - A_mesh| / max(A_cad, A_mesh).
    pub area_rel_tol: f64,
    /// Maximum centroid distance between the CAD face and the mesh group.
    pub centroid_tol_m: f64,
    /// Minimum score separation between best and second-best candidates.
    pub ambiguity_score_gap: f64,
}

impl FaceAssociationTolerance {
    /// Builds the policy from the caller's mesh-size-derived length tolerance
    /// and the documented default area and ambiguity tolerances.
    pub fn for_length_tolerance(length_tolerance_m: f64) -> Self {
        Self {
            area_rel_tol: DEFAULT_FACE_AREA_REL_TOL,
            centroid_tol_m: length_tolerance_m,
            ambiguity_score_gap: DEFAULT_FACE_AMBIGUITY_SCORE_GAP,
        }
    }

    /// Refuses non-finite or non-physical tolerances by field name.
    pub fn validate(&self) -> Result<(), MeshError> {
        if !self.area_rel_tol.is_finite() || self.area_rel_tol <= 0.0 || self.area_rel_tol > 1.0 {
            return Err(MeshError::InvalidMesh(format!(
                "association tolerance field 'area_rel_tol' must be finite and in (0, 1], got {}",
                self.area_rel_tol
            )));
        }
        if !self.centroid_tol_m.is_finite() || self.centroid_tol_m <= 0.0 {
            return Err(MeshError::InvalidMesh(format!(
                "association tolerance field 'centroid_tol_m' must be finite and positive, got {}",
                self.centroid_tol_m
            )));
        }
        if !self.ambiguity_score_gap.is_finite()
            || self.ambiguity_score_gap <= 0.0
            || self.ambiguity_score_gap > 1.0
        {
            return Err(MeshError::InvalidMesh(format!(
                "association tolerance field 'ambiguity_score_gap' must be finite and in (0, 1], got {}",
                self.ambiguity_score_gap
            )));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FaceMeshBinding {
    pub kernel_face_id: usize,
    pub surface_group: String,
    pub node_count: usize,
    /// Relative area error of the chosen surface group (|A_cad - A_mesh| / max).
    #[serde(default)]
    pub area_rel_error: f64,
    /// Centroid distance in metres between CAD face and chosen surface group.
    #[serde(default)]
    pub centroid_error_m: f64,
    /// Association confidence in [0, 1]: 1 is a perfect area and centroid match,
    /// 0 sits at the tolerance limit. Derived from the same errors recorded above.
    #[serde(default)]
    pub confidence: f64,
    /// Score gap to the second-best candidate; `None` when only one candidate
    /// matched within the policy's tolerances.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub score_margin: Option<f64>,
    /// Number of surface groups that matched within the policy tolerances.
    #[serde(default)]
    pub candidates_considered: usize,
    /// The tolerance policy this binding was produced under.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tolerance: Option<FaceAssociationTolerance>,
}

fn centroid_distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

/// Maps each CAD face to the Gmsh physical surface with a matching area and
/// centre of mass using the default tolerance policy
/// ([\`DEFAULT_FACE_AREA_REL_TOL\`] and [\`DEFAULT_FACE_AMBIGUITY_SCORE_GAP\`] with
/// `length_tolerance_m` as the centroid tolerance). Returns the binding per
/// kernel face id; an unmatched or ambiguous face is a named error.
pub fn map_cad_faces_to_surface_groups(
    faces: &[KernelFace],
    volume: &StepVolumeMesh,
    length_tolerance_m: f64,
) -> Result<BTreeMap<usize, FaceMeshBinding>, MeshError> {
    let policy = FaceAssociationTolerance::for_length_tolerance(length_tolerance_m);
    map_cad_faces_to_surface_groups_with_policy(faces, volume, &policy)
}

/// Maps each CAD face to a Gmsh surface group under an explicit tolerance
/// policy. Each returned binding records the area and centroid errors, the
/// resulting confidence and the policy it was matched under. A malformed
/// policy, non-finite CAD face geometry, an unmatched face and an ambiguous
/// face are named errors before any binding is returned.
pub fn map_cad_faces_to_surface_groups_with_policy(
    faces: &[KernelFace],
    volume: &StepVolumeMesh,
    policy: &FaceAssociationTolerance,
) -> Result<BTreeMap<usize, FaceMeshBinding>, MeshError> {
    policy.validate()?;
    let mut bindings = BTreeMap::new();
    for face in faces {
        if !face.area_m2.is_finite()
            || face.area_m2 <= 0.0
            || face.centroid_m.iter().any(|v| !v.is_finite())
        {
            return Err(MeshError::InvalidMesh(format!(
                "CAD face {} has non-finite or non-positive area/centroid (area {}, centroid {:?}); cannot associate it with a surface group",
                face.kernel_id, face.area_m2, face.centroid_m
            )));
        }
        let mut matches: Vec<(&String, &SurfaceGroup, f64, f64, f64)> = volume
            .surface_groups
            .iter()
            .filter_map(|(name, group)| {
                if !group.area_m2.is_finite()
                    || group.area_m2 <= 0.0
                    || group.center_of_mass_m.iter().any(|v| !v.is_finite())
                {
                    return None;
                }
                let area_ref = face.area_m2.max(group.area_m2);
                if area_ref <= 0.0 {
                    return None;
                }
                let area_rel = (face.area_m2 - group.area_m2).abs() / area_ref;
                let dist = centroid_distance(face.centroid_m, group.center_of_mass_m);
                if area_rel <= policy.area_rel_tol && dist <= policy.centroid_tol_m {
                    let score = area_rel + dist / policy.centroid_tol_m * 0.01;
                    Some((name, group, score, area_rel, dist))
                } else {
                    None
                }
            })
            .collect();
        matches.sort_by(|a, b| a.2.total_cmp(&b.2));
        match matches.as_slice() {
            [] => {
                return Err(MeshError::InvalidMesh(format!(
                    "CAD face {} (area {:.6} m^2, centroid {:?}) has no matching Gmsh surface group within tolerances area_rel <= {} and centroid <= {} m; Gmsh surface groups: {:?}",
                    face.kernel_id, face.area_m2, face.centroid_m, policy.area_rel_tol, policy.centroid_tol_m,
                    volume.surface_groups.keys().collect::<Vec<_>>()
                )));
            }
            [(name, _, score, _, _), (_, _, second, _, _), ..]
                if (second - score).abs() < policy.ambiguity_score_gap =>
            {
                return Err(MeshError::InvalidMesh(format!(
                    "CAD face {} matches more than one Gmsh surface group equally well (best '{}'; score gap {:.5} < ambiguity_score_gap {}); refine the mesh size, tighten the tolerance or check duplicate faces",
                    face.kernel_id, name, (second - score).abs(), policy.ambiguity_score_gap
                )));
            }
            [(name, _, score, area_rel, dist), rest @ ..] => {
                let nodes = volume
                    .mesh
                    .node_sets
                    .get(*name)
                    .map(|n| n.len())
                    .unwrap_or(0);
                if nodes == 0 {
                    return Err(MeshError::InvalidMesh(format!(
                        "Gmsh surface group '{name}' has no nodes in the volume mesh"
                    )));
                }
                let candidates_considered = rest.len() + 1;
                let score_margin = rest.first().map(|(_, _, second, _, _)| second - score);
                let normalized =
                    0.5 * (area_rel / policy.area_rel_tol) + 0.5 * (dist / policy.centroid_tol_m);
                let confidence = (1.0 - normalized).clamp(0.0, 1.0);
                bindings.insert(
                    face.kernel_id,
                    FaceMeshBinding {
                        kernel_face_id: face.kernel_id,
                        surface_group: (*name).clone(),
                        node_count: nodes,
                        area_rel_error: *area_rel,
                        centroid_error_m: *dist,
                        confidence,
                        score_margin,
                        candidates_considered,
                        tolerance: Some(*policy),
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

    fn sleeping_command() -> Command {
        #[cfg(windows)]
        {
            let mut cmd = Command::new("cmd");
            cmd.args(["/C", "ping", "-n", "6", "127.0.0.1"]);
            cmd
        }
        #[cfg(not(windows))]
        {
            let mut cmd = Command::new("sh");
            cmd.args(["-c", "sleep 5"]);
            cmd
        }
    }

    #[test]
    fn worker_timeout_and_cancel_are_named_and_reap_the_child() {
        let mut cmd = sleeping_command();
        cmd.stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        let mut child = cmd.spawn().expect("start sleeping test process");
        let started = Instant::now();
        let err = wait_for_worker(
            &mut child,
            &CancelToken::new(),
            Some(Duration::from_millis(80)),
            Path::new("timeout.step"),
            started,
        )
        .unwrap_err();
        assert!(
            matches!(&err, MeshError::GmshTimeout { path, .. } if path == "timeout.step"),
            "{err:?}"
        );
        assert!(
            started.elapsed() < Duration::from_secs(3),
            "timeout did not stop promptly"
        );
        assert!(
            child.try_wait().unwrap().is_some(),
            "timed-out worker was not reaped"
        );

        let mut cmd = sleeping_command();
        cmd.stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        let mut child = cmd.spawn().expect("start sleeping test process");
        let cancel = CancelToken::new();
        cancel.cancel();
        let err = wait_for_worker(
            &mut child,
            &cancel,
            Some(Duration::from_secs(10)),
            Path::new("cancel.step"),
            Instant::now(),
        )
        .unwrap_err();
        assert!(
            matches!(&err, MeshError::GmshCancelled { path } if path == "cancel.step"),
            "{err:?}"
        );
        assert!(
            child.try_wait().unwrap().is_some(),
            "cancelled worker was not reaped"
        );
    }

    #[test]
    fn tri3_load_integration_is_area_weighted_and_sums_to_the_total_force() {
        // Two adjacent triangles of unequal area: 1.0 and 1.5 m^2.
        let nodes = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [5.0, 0.0, 0.0],
        ];
        let triangles = [[0, 1, 2], [1, 3, 2]];
        let areas = tri3_tributary_areas(&nodes, &triangles).unwrap();
        assert!((areas[&0] - 1.0 / 3.0).abs() < 1e-12);
        assert!((areas[&1] - (1.0 / 3.0 + 0.5)).abs() < 1e-12);
        assert!((areas[&2] - (1.0 / 3.0 + 0.5)).abs() < 1e-12);
        assert!((areas[&3] - 0.5).abs() < 1e-12);
        let sum_areas: f64 = areas.values().sum();
        assert!((sum_areas - 2.5).abs() < 1e-12);

        let total = [25.0, -10.0, 0.0];
        let loads = uniform_face_nodal_forces(&nodes, &triangles, total).unwrap();
        let by_node: BTreeMap<usize, [f64; 3]> = loads.iter().copied().collect();
        assert!((by_node[&0][1] + 10.0 * (2.0 / 15.0)).abs() < 1e-12);
        assert!((by_node[&1][1] + 10.0 / 3.0).abs() < 1e-12);
        assert!((by_node[&2][1] + 10.0 / 3.0).abs() < 1e-12);
        assert!((by_node[&3][1] + 2.0).abs() < 1e-12);
        let sum = [
            loads.iter().map(|(_, f)| f[0]).sum::<f64>(),
            loads.iter().map(|(_, f)| f[1]).sum::<f64>(),
            loads.iter().map(|(_, f)| f[2]).sum::<f64>(),
        ];
        for d in 0..3 {
            assert!(
                (sum[d] - total[d]).abs() < 1e-12,
                "sum {sum:?} vs {total:?}"
            );
        }
        // Resultant moment about z from the y-load: integral x*t_y dA =
        // xbar * F_y with xbar = (1*2/3 + 1.5*7/3)/2.5 = 5/3 m.
        let moment_z: f64 = loads.iter().map(|(n, f)| nodes[*n][0] * f[1]).sum::<f64>();
        assert!(
            (moment_z - (-10.0 * 5.0 / 3.0)).abs() < 1e-12,
            "moment {moment_z} vs analytic {}",
            -10.0 * 5.0 / 3.0
        );
        // Equal nodal splitting would give xbar = 7/4 m; prove the new path
        // is not doing that.
        assert!((moment_z - (-10.0 * 7.0 / 4.0)).abs() > 0.1);
    }

    #[test]
    fn empty_and_degenerate_load_triangles_are_refused_by_name() {
        let err = uniform_face_nodal_forces(&[[0.0; 3]], &[], [1.0, 0.0, 0.0]).unwrap_err();
        assert!(matches!(err, MeshError::InvalidMesh(_)), "{err:?}");
        let nodes = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]];
        let err = uniform_face_nodal_forces(&nodes, &[[0, 1, 2]], [1.0, 0.0, 0.0]).unwrap_err();
        assert!(matches!(err, MeshError::InvalidMesh(_)), "{err:?}");
    }

    #[test]
    fn total_force_conserves_resultant_and_moment_over_tri3_and_quad4() {
        // 4 m x 3 m rectangle on z = 0: two Tri3 and one Quad4 representation.
        let nodes = [
            [0.0, 0.0, 0.0],
            [4.0, 0.0, 0.0],
            [4.0, 3.0, 0.0],
            [0.0, 3.0, 0.0],
        ];
        let tris = [[0usize, 1, 2], [0, 2, 3]];
        let quads = [[0usize, 1, 2, 3]];
        let total = [12.0, -6.0, 3.0];
        let xbar = 2.0_f64;
        let ybar = 1.5_f64;
        let expected_mz = xbar * total[1] - ybar * total[0];
        for (tris, quads) in [(tris.as_slice(), &[][..]), (&[][..], quads.as_slice())] {
            let area = surface_area(&nodes, tris, quads).unwrap();
            assert!((area - 12.0).abs() < 1e-12, "area {area}");
            let loads = integrate_surface_load(&nodes, tris, quads, SurfaceLoad::TotalForce(total))
                .unwrap();
            let sum = [
                loads.iter().map(|(_, f)| f[0]).sum::<f64>(),
                loads.iter().map(|(_, f)| f[1]).sum::<f64>(),
                loads.iter().map(|(_, f)| f[2]).sum::<f64>(),
            ];
            for d in 0..3 {
                assert!(
                    (sum[d] - total[d]).abs() < 1e-12,
                    "sum {sum:?} vs {total:?}"
                );
            }
            let moment_z: f64 = loads
                .iter()
                .map(|(n, f)| nodes[*n][0] * f[1] - nodes[*n][1] * f[0])
                .sum();
            assert!(
                (moment_z - expected_mz).abs() < 1e-12,
                "moment_z {moment_z} vs {expected_mz}"
            );
        }
    }

    #[test]
    fn uniform_pressure_acts_inward_with_pressure_times_area() {
        let nodes = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 2.0, 0.0],
            [0.0, 2.0, 0.0],
        ];
        let tris = [[0usize, 1, 2], [0, 2, 3]];
        let load = SurfaceLoad::UniformPressure {
            pressure_pa: 100.0,
            outward_normal: [0.0, 0.0, 1.0],
        };
        let loads = integrate_surface_load(&nodes, &tris, &[], load).unwrap();
        let sum_z: f64 = loads.iter().map(|(_, f)| f[2]).sum();
        // Positive pressure is compressive: -p * n_out * A = -100 * 1 * 4.
        assert!((sum_z + 400.0).abs() < 1e-9, "sum_z {sum_z}");
        let sum_x: f64 = loads.iter().map(|(_, f)| f[0]).sum();
        let sum_y: f64 = loads.iter().map(|(_, f)| f[1]).sum();
        assert!(sum_x.abs() < 1e-12 && sum_y.abs() < 1e-12);
        // Two triangles share nodes 0 and 2 along the diagonal, so the corner
        // nodes each integrate both triangles (-400/3 N) and nodes 1,3 one
        // triangle (-200/3 N); the total equals -p*A.
        let mut by_node = std::collections::BTreeMap::new();
        for (node, f) in &loads {
            by_node.insert(*node, f[2]);
        }
        assert!((by_node[&0] + 400.0 / 3.0).abs() < 1e-9, "{by_node:?}");
        assert!((by_node[&2] + 400.0 / 3.0).abs() < 1e-9, "{by_node:?}");
        assert!((by_node[&1] + 200.0 / 3.0).abs() < 1e-9, "{by_node:?}");
        assert!((by_node[&3] + 200.0 / 3.0).abs() < 1e-9, "{by_node:?}");
    }

    #[test]
    fn uniform_pressure_is_invariant_to_reversed_winding_and_follows_normal_hint() {
        let nodes = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 2.0, 0.0],
            [0.0, 2.0, 0.0],
        ];
        let forward = [[0usize, 1, 2], [0, 2, 3]];
        let reversed = [[0usize, 2, 1], [0, 3, 2]];
        let hint = [0.0, 0.0, 1.0];
        let a = integrate_surface_load(
            &nodes,
            &forward,
            &[],
            SurfaceLoad::UniformPressure {
                pressure_pa: 250.0,
                outward_normal: hint,
            },
        )
        .unwrap();
        let b = integrate_surface_load(
            &nodes,
            &reversed,
            &[],
            SurfaceLoad::UniformPressure {
                pressure_pa: 250.0,
                outward_normal: hint,
            },
        )
        .unwrap();
        let map = |v: &Vec<(usize, [f64; 3])>| -> BTreeMap<usize, [f64; 3]> {
            v.iter().copied().collect()
        };
        let (a, b) = (map(&a), map(&b));
        assert_eq!(a.len(), b.len());
        for (node, fa) in &a {
            let fb = b[node];
            for d in 0..3 {
                assert!(
                    (fa[d] - fb[d]).abs() < 1e-12,
                    "node {node} {fa:?} vs {fb:?}"
                );
            }
        }
        // Reversing the declared outward normal flips the pressure resultant.
        let flipped = integrate_surface_load(
            &nodes,
            &forward,
            &[],
            SurfaceLoad::UniformPressure {
                pressure_pa: 250.0,
                outward_normal: [0.0, 0.0, -1.0],
            },
        )
        .unwrap();
        let sum_z: f64 = flipped.iter().map(|(_, f)| f[2]).sum();
        assert!((sum_z - 250.0 * 4.0).abs() < 1e-9, "sum_z {sum_z}");
    }

    #[test]
    fn surface_traction_equals_traction_times_area_and_conserves_moment() {
        let nodes = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 2.0, 0.0],
            [0.0, 2.0, 0.0],
        ];
        let tris = [[0usize, 1, 2], [0, 2, 3]];
        let t = [5.0, -2.0, 1.0];
        let loads = integrate_surface_load(&nodes, &tris, &[], SurfaceLoad::Traction(t)).unwrap();
        let area = 4.0_f64;
        let sum = [
            loads.iter().map(|(_, f)| f[0]).sum::<f64>(),
            loads.iter().map(|(_, f)| f[1]).sum::<f64>(),
            loads.iter().map(|(_, f)| f[2]).sum::<f64>(),
        ];
        for d in 0..3 {
            assert!((sum[d] - t[d] * area).abs() < 1e-9, "sum {sum:?}");
        }
        let moment_z: f64 = loads
            .iter()
            .map(|(n, f)| nodes[*n][0] * f[1] - nodes[*n][1] * f[0])
            .sum();
        let expected = 1.0 * (t[1] * area) - 1.0 * (t[0] * area);
        assert!(
            (moment_z - expected).abs() < 1e-9,
            "moment {moment_z} vs {expected}"
        );
    }

    #[test]
    fn quad4_integration_preserves_area_and_centroid() {
        let nodes = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        let quads = [[0usize, 1, 2, 3]];
        let area = surface_area(&nodes, &[], &quads).unwrap();
        assert!((area - 1.0).abs() < 1e-12);
        let weights = surface_tributary_areas(&nodes, &[], &quads).unwrap();
        assert!((weights[&0] - 1.0 / 3.0).abs() < 1e-12);
        assert!((weights[&1] - 1.0 / 6.0).abs() < 1e-12);
        assert!((weights[&2] - 1.0 / 3.0).abs() < 1e-12);
        assert!((weights[&3] - 1.0 / 6.0).abs() < 1e-12);
        let loads = integrate_surface_load(
            &nodes,
            &[],
            &quads,
            SurfaceLoad::UniformPressure {
                pressure_pa: 80.0,
                outward_normal: [0.0, 0.0, 1.0],
            },
        )
        .unwrap();
        let sum_z: f64 = loads.iter().map(|(_, f)| f[2]).sum();
        assert!((sum_z + 80.0).abs() < 1e-9, "sum_z {sum_z}");
        let moment_z: f64 = loads
            .iter()
            .map(|(n, f)| nodes[*n][0] * f[1] - nodes[*n][1] * f[0])
            .sum();
        assert!(moment_z.abs() < 1e-12);
    }

    #[test]
    fn surface_load_refinement_invariance() {
        // Fine 2x2 grid over the same 4 m x 3 m rectangle (8 triangles) vs 2.
        let coarse_nodes = [
            [0.0, 0.0, 0.0],
            [4.0, 0.0, 0.0],
            [4.0, 3.0, 0.0],
            [0.0, 3.0, 0.0],
        ];
        let coarse_tris = [[0usize, 1, 2], [0, 2, 3]];
        let mut fine_nodes: Vec<[f64; 3]> = Vec::new();
        for j in 0..=2 {
            for i in 0..=2 {
                fine_nodes.push([2.0 * i as f64, 1.5 * j as f64, 0.0]);
            }
        }
        let idx = |i: usize, j: usize| j * 3 + i;
        let mut fine_tris: Vec<[usize; 3]> = Vec::new();
        for j in 0..2 {
            for i in 0..2 {
                let a = idx(i, j);
                let b = idx(i + 1, j);
                let c = idx(i + 1, j + 1);
                let d = idx(i, j + 1);
                fine_tris.push([a, b, c]);
                fine_tris.push([a, c, d]);
            }
        }
        let total = [16.0, -4.0, 0.0];
        let run = |nodes: &[[f64; 3]], tris: &[[usize; 3]]| -> ([f64; 3], f64) {
            let loads =
                integrate_surface_load(nodes, tris, &[], SurfaceLoad::TotalForce(total)).unwrap();
            let sum = [
                loads.iter().map(|(_, f)| f[0]).sum::<f64>(),
                loads.iter().map(|(_, f)| f[1]).sum::<f64>(),
                loads.iter().map(|(_, f)| f[2]).sum::<f64>(),
            ];
            let mz: f64 = loads
                .iter()
                .map(|(n, f)| nodes[*n][0] * f[1] - nodes[*n][1] * f[0])
                .sum();
            (sum, mz)
        };
        let (cs, cm) = run(&coarse_nodes, &coarse_tris);
        let (fs, fm) = run(&fine_nodes, &fine_tris);
        assert!((cm - fm).abs() < 1e-9, "moment {cm} vs {fm}");
        for d in 0..3 {
            assert!((cs[d] - fs[d]).abs() < 1e-12, "sum {cs:?} vs {fs:?}");
            assert!((cs[d] - total[d]).abs() < 1e-12);
        }
    }

    #[test]
    fn malformed_surface_loads_are_refused_by_name() {
        let nodes = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]];
        // Empty element set.
        let err =
            integrate_surface_load(&nodes, &[], &[], SurfaceLoad::TotalForce([1.0, 0.0, 0.0]))
                .unwrap_err();
        assert!(matches!(err, MeshError::InvalidMesh(_)), "{err:?}");
        // Out-of-range node index.
        let err = integrate_surface_load(
            &nodes,
            &[[0, 1, 9]],
            &[],
            SurfaceLoad::TotalForce([1.0, 0.0, 0.0]),
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("out-of-range node 9"), "{msg}");
        // Degenerate triangle.
        let collinear = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]];
        let err = integrate_surface_load(
            &collinear,
            &[[0, 1, 2]],
            &[],
            SurfaceLoad::Traction([1.0, 0.0, 0.0]),
        )
        .unwrap_err();
        assert!(format!("{err}").contains("degenerate"), "{err:?}");
        // Non-finite force.
        let err = integrate_surface_load(
            &nodes,
            &[[0, 1, 2]],
            &[],
            SurfaceLoad::TotalForce([f64::NAN, 0.0, 0.0]),
        )
        .unwrap_err();
        assert!(format!("{err}").contains("finite"), "{err:?}");
        // Zero / non-finite outward normal for pressure.
        let err = integrate_surface_load(
            &nodes,
            &[[0, 1, 2]],
            &[],
            SurfaceLoad::UniformPressure {
                pressure_pa: 10.0,
                outward_normal: [0.0, 0.0, 0.0],
            },
        )
        .unwrap_err();
        assert!(format!("{err}").contains("outward normal"), "{err:?}");
        let err = integrate_surface_load(
            &nodes,
            &[[0, 1, 2]],
            &[],
            SurfaceLoad::UniformPressure {
                pressure_pa: f64::INFINITY,
                outward_normal: [0.0, 0.0, 1.0],
            },
        )
        .unwrap_err();
        assert!(format!("{err}").contains("finite"), "{err:?}");
    }

    fn test_volume_with_groups(groups: &[(&str, f64, [f64; 3], usize)]) -> StepVolumeMesh {
        let max_nodes = groups.iter().map(|g| g.3).max().unwrap_or(0);
        let mut node_sets = std::collections::HashMap::new();
        let mut surface_groups = BTreeMap::new();
        for (i, (name, area, centroid, nodes)) in groups.iter().enumerate() {
            node_sets.insert((*name).to_string(), (0..*nodes).collect::<Vec<usize>>());
            surface_groups.insert(
                (*name).to_string(),
                SurfaceGroup {
                    tag: i + 1,
                    area_m2: *area,
                    center_of_mass_m: *centroid,
                },
            );
        }
        StepVolumeMesh {
            mesh: StructMesh {
                nodes: vec![[0.0; 3]; max_nodes],
                elements: Vec::new(),
                node_sets,
                element_sets: std::collections::HashMap::new(),
            },
            gmsh_version: "test".into(),
            surface_groups,
            surface_triangles: BTreeMap::new(),
            surface_quads: BTreeMap::new(),
            msh_path: PathBuf::from("test.msh"),
        }
    }

    fn test_face(id: usize, area: f64, centroid: [f64; 3]) -> KernelFace {
        KernelFace {
            kernel_id: id,
            surface_type: "plane".into(),
            area_m2: area,
            centroid_m: centroid,
            normal: [0.0, 0.0, 1.0],
            edge_ids: Vec::new(),
            adjacent_face_ids: Vec::new(),
        }
    }

    #[test]
    fn association_policy_refuses_non_physical_tolerances_by_field_name() {
        let mut policy = FaceAssociationTolerance::for_length_tolerance(0.01);
        assert!(policy.validate().is_ok());
        for bad in [0.0, -0.1, 1.5, f64::NAN, f64::INFINITY] {
            policy.area_rel_tol = bad;
            let err = policy.validate().unwrap_err();
            assert!(format!("{err}").contains("area_rel_tol"), "{err:?}");
            policy.area_rel_tol = 0.05;
        }
        for bad in [0.0, -1e-3, f64::NAN, f64::INFINITY] {
            policy.centroid_tol_m = bad;
            let err = policy.validate().unwrap_err();
            assert!(format!("{err}").contains("centroid_tol_m"), "{err:?}");
            policy.centroid_tol_m = 0.01;
        }
        for bad in [0.0, -0.01, 1.2, f64::NAN] {
            policy.ambiguity_score_gap = bad;
            let err = policy.validate().unwrap_err();
            assert!(format!("{err}").contains("ambiguity_score_gap"), "{err:?}");
            policy.ambiguity_score_gap = 0.05;
        }
        // The convenience entry point validates its policy too.
        let volume = test_volume_with_groups(&[("face_a", 1.0, [0.0; 3], 4)]);
        let err =
            map_cad_faces_to_surface_groups(&[test_face(1, 1.0, [0.0; 3])], &volume, f64::NAN)
                .unwrap_err();
        assert!(format!("{err}").contains("centroid_tol_m"), "{err:?}");
    }

    #[test]
    fn association_binding_records_error_confidence_and_tolerance_provenance() {
        let volume = test_volume_with_groups(&[("face_bottom", 1.01, [0.0, 0.0, 0.001], 6)]);
        let face = test_face(7, 1.0, [0.0, 0.0, 0.0]);
        let policy = FaceAssociationTolerance::for_length_tolerance(0.01);
        let bindings =
            map_cad_faces_to_surface_groups_with_policy(&[face], &volume, &policy).unwrap();
        let binding = &bindings[&7];
        assert_eq!(binding.surface_group, "face_bottom");
        assert_eq!(binding.node_count, 6);
        let expected_area_rel = (1.0 - 1.01_f64).abs() / 1.01;
        assert!((binding.area_rel_error - expected_area_rel).abs() < 1e-12);
        assert!((binding.centroid_error_m - 0.001).abs() < 1e-12);
        let expected_conf = 1.0
            - 0.5 * (expected_area_rel / policy.area_rel_tol)
            - 0.5 * (0.001 / policy.centroid_tol_m);
        assert!(
            (binding.confidence - expected_conf).abs() < 1e-12,
            "{} vs {expected_conf}",
            binding.confidence
        );
        assert!((0.0..=1.0).contains(&binding.confidence));
        assert_eq!(binding.candidates_considered, 1);
        assert_eq!(binding.score_margin, None);
        assert_eq!(binding.tolerance, Some(policy));

        // Provenance round-trips through JSON with the same numbers.
        let json = serde_json::to_string(binding).unwrap();
        let back: FaceMeshBinding = serde_json::from_str(&json).unwrap();
        assert_eq!(&back, binding);
    }

    #[test]
    fn legacy_binding_json_without_provenance_parses_with_defaults() {
        let legacy = r#"{"kernel_face_id":3,"surface_group":"face_a","node_count":4}"#;
        let binding: FaceMeshBinding = serde_json::from_str(legacy).unwrap();
        assert_eq!(binding.kernel_face_id, 3);
        assert_eq!(binding.surface_group, "face_a");
        assert_eq!(binding.node_count, 4);
        assert_eq!(binding.confidence, 0.0);
        assert_eq!(binding.candidates_considered, 0);
        assert!(binding.score_margin.is_none());
        assert!(binding.tolerance.is_none());
    }

    #[test]
    fn association_confidence_falls_as_match_error_grows() {
        let face = test_face(1, 1.0, [0.0; 3]);
        let policy = FaceAssociationTolerance::for_length_tolerance(0.01);
        let exact_volume = test_volume_with_groups(&[("g", 1.0, [0.0; 3], 4)]);
        let near_volume = test_volume_with_groups(&[("g", 1.04, [0.0, 0.0, 0.009], 4)]);
        let exact =
            map_cad_faces_to_surface_groups_with_policy(std::slice::from_ref(&face), &exact_volume, &policy)
                .unwrap()[&1]
                .clone();
        let near = map_cad_faces_to_surface_groups_with_policy(&[face], &near_volume, &policy)
            .unwrap()[&1]
            .clone();
        assert!(
            (exact.confidence - 1.0).abs() < 1e-12,
            "{}",
            exact.confidence
        );
        assert!(
            near.confidence > 0.0 && near.confidence < 0.2,
            "{}",
            near.confidence
        );
        assert!(near.area_rel_error > exact.area_rel_error);
        assert!(near.centroid_error_m > exact.centroid_error_m);
    }

    #[test]
    fn association_refuses_unmatched_ambiguous_and_malformed_faces_by_name() {
        let policy = FaceAssociationTolerance::for_length_tolerance(0.01);

        // Unmatched (area far outside tolerance).
        let volume = test_volume_with_groups(&[("only_group", 2.0, [0.0; 3], 4)]);
        let err = map_cad_faces_to_surface_groups_with_policy(
            &[test_face(11, 1.0, [0.0; 3])],
            &volume,
            &policy,
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("CAD face 11"), "{msg}");
        assert!(msg.contains("no matching Gmsh surface group"), "{msg}");
        assert!(
            msg.contains("area_rel <=") && msg.contains("centroid <="),
            "{msg}"
        );
        assert!(msg.contains("only_group"), "{msg}");

        // Tightening the policy turns a matching face into a refusal.
        let close_volume = test_volume_with_groups(&[("g", 1.01, [0.0; 3], 4)]);
        assert!(map_cad_faces_to_surface_groups_with_policy(
            &[test_face(12, 1.0, [0.0; 3])],
            &close_volume,
            &policy
        )
        .is_ok());
        let mut tight = policy;
        tight.area_rel_tol = 1e-4;
        let err = map_cad_faces_to_surface_groups_with_policy(
            &[test_face(12, 1.0, [0.0; 3])],
            &close_volume,
            &tight,
        )
        .unwrap_err();
        assert!(format!("{err}").contains("CAD face 12"), "{err:?}");

        // Ambiguous: two identical surface groups score the same.
        let dup_volume =
            test_volume_with_groups(&[("g_a", 1.0, [0.0; 3], 4), ("g_b", 1.0, [0.0; 3], 4)]);
        let err = map_cad_faces_to_surface_groups_with_policy(
            &[test_face(13, 1.0, [0.0; 3])],
            &dup_volume,
            &policy,
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("CAD face 13"), "{msg}");
        assert!(msg.contains("matches more than one"), "{msg}");
        assert!(msg.contains("ambiguity_score_gap"), "{msg}");

        // Two distinct candidates where one is clearly better resolves with a
        // recorded positive margin.
        let two_volume = test_volume_with_groups(&[
            ("g_best", 1.0, [0.0; 3], 4),
            // area_rel 0.0431 + centroid term 0.008 = score 0.0511 > gap 0.05.
            ("g_other", 1.045, [0.008, 0.0, 0.0], 5),
        ]);
        let bindings = map_cad_faces_to_surface_groups_with_policy(
            &[test_face(14, 1.0, [0.0; 3])],
            &two_volume,
            &policy,
        )
        .unwrap();
        let binding = &bindings[&14];
        assert_eq!(binding.surface_group, "g_best");
        assert_eq!(binding.candidates_considered, 2);
        assert!(binding.score_margin.unwrap() > 0.0);

        // Non-finite face geometry is refused naming the face id.
        let err = map_cad_faces_to_surface_groups_with_policy(
            &[test_face(15, f64::NAN, [0.0; 3])],
            &volume,
            &policy,
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("CAD face 15"), "{msg}");
        assert!(msg.contains("non-finite"), "{msg}");

        // A matched group with no nodes is refused naming the group.
        let empty_volume = test_volume_with_groups(&[("g_empty", 1.0, [0.0; 3], 0)]);
        let err = map_cad_faces_to_surface_groups_with_policy(
            &[test_face(16, 1.0, [0.0; 3])],
            &empty_volume,
            &policy,
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("g_empty"), "{msg}");
        assert!(msg.contains("no nodes"), "{msg}");
    }
}
