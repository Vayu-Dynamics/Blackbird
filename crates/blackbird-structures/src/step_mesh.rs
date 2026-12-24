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

use crate::mesh::{ElementKind, ElementRecord, MeshError, StructMesh, parse_gmsh_msh2};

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
fn tri_area_vector(nodes: &[[f64; 3]], tri: [usize; 3], label: &str) -> Result<[f64; 3], MeshError> {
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
            let nv = tri_area_vector(
                nodes,
                sub,
                &format!("surface quad {qi} half-triangle {si}"),
            )?;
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
    UniformPressure { pressure_pa: f64, outward_normal: [f64; 3] },
    /// Uniform surface traction in pascals [Pa] (N/m²) in global axes. The
    /// integration is orientation-independent: `∫ N^T t dA`.
    Traction([f64; 3]),
}

fn nodal_from_traction(
    areas: &BTreeMap<usize, f64>,
    traction: [f64; 3],
) -> Vec<(usize, [f64; 3])> {
    areas
        .iter()
        .map(|(&node, &area)| {
            (
                node,
                [
                    traction[0] * area,
                    traction[1] * area,
                    traction[2] * area,
                ],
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
                add_sub([quad[0], quad[1], quad[2]], format!("surface quad {qi} half-triangle 0"))?;
                add_sub([quad[0], quad[2], quad[3]], format!("surface quad {qi} half-triangle 1"))?;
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
        cmd.stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null());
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
        assert!(started.elapsed() < Duration::from_secs(3), "timeout did not stop promptly");
        assert!(child.try_wait().unwrap().is_some(), "timed-out worker was not reaped");

        let mut cmd = sleeping_command();
        cmd.stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null());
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
        assert!(child.try_wait().unwrap().is_some(), "cancelled worker was not reaped");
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
            assert!((sum[d] - total[d]).abs() < 1e-12, "sum {sum:?} vs {total:?}");
        }
        // Resultant moment about z from the y-load: integral x*t_y dA =
        // xbar * F_y with xbar = (1*2/3 + 1.5*7/3)/2.5 = 5/3 m.
        let moment_z: f64 = loads
            .iter()
            .map(|(n, f)| nodes[*n][0] * f[1])
            .sum::<f64>();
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
}
