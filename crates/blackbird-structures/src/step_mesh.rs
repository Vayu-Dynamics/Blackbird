// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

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
use std::process::{Command};
#[cfg(test)]
use std::process::{Child, ExitStatus, Stdio};
use std::time::Duration;
#[cfg(test)]
use std::time::Instant;

use blackbird_cad::document_kernel::MESH_GROWTH_RATE_MAX;
use blackbird_cad::KernelFace;
use blackbird_core::cancel::CancelToken;
use serde::{Deserialize, Serialize};

use crate::mesh::{
    parse_gmsh_msh2, ElementKind, ElementRecord, MeshError, MeshResourceLimits, StructMesh,
};

pub const MESH_PROTOCOL: &str = "bb-mesh/1";

/// Default wall-clock bound for one external Gmsh worker run. A mesher that
/// hangs (broken OCC kernel, huge refinement) is killed and reported by name
/// instead of blocking the caller forever.
pub const DEFAULT_MESH_TIMEOUT: Duration = Duration::from_secs(600);

/// Poll interval for the worker's `try_wait` loop.
#[cfg(test)]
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
    /// Boundary Tri6 (order-2 quadratic triangle, Gmsh MSH2 type 9)
    /// connectivity per physical surface group. Consistent nodal loads use
    /// `element::tri6_consistent_nodal_weights` (0 at corners, A/3 at
    /// mid-edge nodes) for uniform traction/pressure on flat faces.
    pub surface_tri6: BTreeMap<String, Vec<[usize; 6]>>,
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
    /// element receives `-p * n_out * A_e`. The supplied CAD face normal is
    /// a hint for the whole face: every sub-triangle's area vector must lie
    /// on the same side of it (uniform sign of the dot product), in which
    /// case a uniformly reversed winding is flipped as one and does not
    /// change the physical load. A face wrapping past 90° from the hint (or
    /// inconsistently wound) has mixed signs and is refused by element
    /// name, as is an element exactly perpendicular to the hint, which the
    /// hint cannot orient.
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

/// Integrates one [SurfaceLoad] consistently over quadratic `Tri6` surface
/// elements (Gmsh MSH2 type 9) using `crate::element::tri6_consistent_nodal_weights`
/// (`0` at corner nodes `0..3`, `A/3` at mid-edge nodes `3..6`). Invalid inputs
/// (empty set, out-of-range node index, degenerate area, non-finite load, or
/// mixed orientation against the pressure normal hint) fail loudly.
pub fn integrate_tri6_surface_load(
    nodes: &[[f64; 3]],
    tri6: &[[usize; 6]],
    load: SurfaceLoad,
) -> Result<Vec<(usize, [f64; 3])>, MeshError> {
    if tri6.is_empty() {
        return Err(MeshError::InvalidMesh(
            "surface load face has no Tri6 elements to integrate over".into(),
        ));
    }
    #[allow(clippy::type_complexity)]
    let mut elem_areas: Vec<([usize; 6], [f64; 3], f64, [f64; 6], [[f64; 3]; 6])> = Vec::with_capacity(tri6.len());
    for (ti, t) in tri6.iter().enumerate() {
        for &nid in t {
            if nid >= nodes.len() {
                return Err(MeshError::InvalidMesh(format!(
                    "surface Tri6 {ti} references out-of-range node {nid} (node count {})",
                    nodes.len()
                )));
            }
        }
        let label = format!("surface Tri6 {ti}");
        let nv = tri_area_vector(nodes, [t[0], t[1], t[2]], &label)?;
        let pts: [[f64; 3]; 6] = std::array::from_fn(|i| nodes[t[i]]);
        let (scalar_w, vector_w, area) = crate::element::tri6_curved_nodal_weights(pts);
        if !area.is_finite() || area <= 0.0 {
            return Err(MeshError::InvalidMesh(format!(
                "{label} has degenerate area {area:.3e} m^2"
            )));
        }
        elem_areas.push((*t, nv, area, scalar_w, vector_w));
    }
    let mut forces: BTreeMap<usize, [f64; 3]> = BTreeMap::new();
    match load {
        SurfaceLoad::TotalForce(total) => {
            if total.iter().any(|v| !v.is_finite()) {
                return Err(MeshError::InvalidMesh(format!(
                    "total force load must be finite, got {total:?}"
                )));
            }
            let total_area: f64 = elem_areas.iter().map(|(_, _, a, _, _)| *a).sum();
            if !total_area.is_finite() || total_area <= 0.0 {
                return Err(MeshError::InvalidMesh(format!(
                    "Tri6 surface load face has non-positive total area {total_area:.3e} m^2"
                )));
            }
            for (t, _, _area, w, _) in elem_areas {
                for local in 0..6 {
                    let frac = w[local] / total_area;
                    if frac.abs() <= 1e-15 {
                        continue;
                    }
                    let f = forces.entry(t[local]).or_insert([0.0; 3]);
                    for d in 0..3 {
                        f[d] += total[d] * frac;
                    }
                }
            }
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
            let mut hint_sign: Option<f64> = None;
            for (ti, (t, _nv, _area, _w, _vw)) in elem_areas.iter().enumerate() {
                let pts: [[f64; 3]; 6] = std::array::from_fn(|i| nodes[t[i]]);
                let sign = crate::element::tri6_check_curved_orientation(pts, hint).map_err(
                    |err| MeshError::InvalidMesh(format!("surface Tri6 {ti}: {err}")),
                )?;
                match hint_sign {
                    None => hint_sign = Some(sign),
                    Some(first) if first != sign => {
                        return Err(MeshError::InvalidMesh(format!(
                            "surface Tri6 {ti} has mixed sign against the outward normal hint"
                        )));
                    }
                    Some(_) => {}
                }
            }
            let flip = if hint_sign == Some(-1.0) { -1.0 } else { 1.0 };
            for (t, _nv, area, _w, vector_w) in elem_areas {
                for local in 0..6 {
                    if vector_w[local].iter().all(|v| v.abs() <= 1e-15 * area) {
                        continue;
                    }
                    let f = forces.entry(t[local]).or_insert([0.0; 3]);
                    for d in 0..3 {
                        f[d] += -pressure_pa * flip * vector_w[local][d];
                    }
                }
            }
        }
        SurfaceLoad::Traction(traction) => {
            if traction.iter().any(|v| !v.is_finite()) {
                return Err(MeshError::InvalidMesh(format!(
                    "surface traction must be finite, got {traction:?}"
                )));
            }
            for (t, _, _area, w, _) in elem_areas {
                for local in 0..6 {
                    if w[local] == 0.0 {
                        continue;
                    }
                    let f = forces.entry(t[local]).or_insert([0.0; 3]);
                    for d in 0..3 {
                        f[d] += traction[d] * w[local];
                    }
                }
            }
        }
    }
    Ok(forces.into_iter().collect())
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
            // Collect every sub-triangle first: the hint orients the face
            // as a whole, so all area vectors must share one sign of
            // dot(area_vector, hint). Flipping elements independently
            // would turn a face wrapping past 90 degrees from the hint
            // (or an inconsistently wound group) into silently outward
            // pressure on the far side.
            let mut subs: Vec<([usize; 3], [f64; 3])> = Vec::new();
            let mut hint_sign: Option<f64> = None;
            let mut collect_sub = |sub: [usize; 3], label: String| -> Result<(), MeshError> {
                let nv = tri_area_vector(nodes, sub, &label)?;
                let dot = nv[0] * hint[0] + nv[1] * hint[1] + nv[2] * hint[2];
                if dot == 0.0 {
                    return Err(MeshError::InvalidMesh(format!(
                        "{label} is exactly perpendicular to the outward normal hint, \
                         so the hint cannot orient its pressure load; split the face \
                         or supply a hint for this element's own face"
                    )));
                }
                let sign = dot.signum();
                match hint_sign {
                    None => hint_sign = Some(sign),
                    Some(first) if first != sign => {
                        return Err(MeshError::InvalidMesh(format!(
                            "{label} has mixed sign against the outward normal hint \
                             compared with the preceding surface elements (the face \
                             wraps past 90 degrees from the hint or is inconsistently \
                             wound); split the face at the wrap or fix the winding"
                        )));
                    }
                    Some(_) => {}
                }
                subs.push((sub, nv));
                Ok(())
            };
            for (ti, tri) in triangles.iter().enumerate() {
                collect_sub(*tri, format!("surface triangle {ti}"))?;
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
                collect_sub(
                    [quad[0], quad[1], quad[2]],
                    format!("surface quad {qi} half-triangle 0"),
                )?;
                collect_sub(
                    [quad[0], quad[2], quad[3]],
                    format!("surface quad {qi} half-triangle 1"),
                )?;
            }
            // Uniform sign established above: flip the whole face once if
            // the winding is uniformly reversed against the hint.
            let flip = if hint_sign == Some(-1.0) { -1.0 } else { 1.0 };
            let mut forces: BTreeMap<usize, [f64; 3]> = BTreeMap::new();
            for (sub, nv) in subs {
                // Compressive pressure = -p * n_out; distribute A/3 to each vertex.
                for &nid in &sub {
                    let f = forces.entry(nid).or_insert([0.0; 3]);
                    for d in 0..3 {
                        f[d] += -pressure_pa * flip * nv[d] / 3.0;
                    }
                }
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
#[cfg(test)]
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

/// Make `path` absolute against the current directory without touching
/// the filesystem (no canonicalize, so no verbatim prefix on Windows and
/// not-yet-created outputs work). The Gmsh worker runs with its cwd set
/// to the job directory, so every path handed to it — script, request,
/// response, STEP input, mesh output — must be absolute, or a
/// repo-root-relative path resolves inside the job dir and Python dies
/// with "can't open file ... No such file or directory" (os error 2).
fn absolutize(path: &Path) -> PathBuf {
    if path.is_absolute() {
        return path.to_path_buf();
    }
    std::path::absolute(path).unwrap_or_else(|_| {
        std::env::current_dir()
            .map(|cwd| cwd.join(path))
            .unwrap_or_else(|_| path.to_path_buf())
    })
}

/// Last ~2000 chars of worker stderr, for a named failure that shows
/// what Python actually said instead of a bare I/O error.
fn stderr_tail(stderr: &[u8]) -> String {
    let text = String::from_utf8_lossy(stderr);
    let text = text.trim_end();
    let start = text
        .char_indices()
        .rev()
        .nth(1999)
        .map(|(i, _)| i)
        .unwrap_or(0);
    text[start..].to_string()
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

/// One local refinement already resolved to a Gmsh physical surface
/// group name (`face_<tag>`, as the worker names them). The persisted
/// CAD-face-name form lives in `blackbird_cad::document_kernel::
/// LocalMeshRefinement`; resolving a CAD face name to a group needs a
/// finished mesh's association, so this layer takes group names only and
/// the worker refuses an unknown group by name.
#[derive(Debug, Clone, PartialEq)]
pub struct LocalGroupRefinement {
    pub group_name: String,
    pub target_size_m: f64,
}

/// §10.3 mesh controls plus §10.6 resource limits for one Gmsh run.
///
/// Growth-rate semantics, honestly: Gmsh has no single global
/// growth-rate option. `growth_rate` is validated here and passed to the
/// worker, where it shapes the Distance+Threshold size fields built for
/// `local_refinements` (how fast the target size grades from the local
/// target back to the global size). With no local refinements it is
/// recorded in the request but does not change the mesh; it is never
/// faked into an unrelated Gmsh option.
#[derive(Debug, Clone, PartialEq)]
pub struct MeshControls {
    pub global_size_m: f64,
    pub min_size_m: Option<f64>,
    pub max_size_m: Option<f64>,
    /// Finite, `1.0 < growth_rate <= MESH_GROWTH_RATE_MAX` when set.
    pub growth_rate: Option<f64>,
    /// Gmsh `Mesh.MeshSizeFromCurvature` when true.
    pub curvature_refinement: bool,
    /// Gmsh mesh element order (`1` = Tet4/Tri3, `2` = Tet10/Tri6). Defaults to `1`.
    pub element_order: u8,
    pub local_refinements: Vec<LocalGroupRefinement>,
    pub limits: MeshResourceLimits,
}

impl MeshControls {
    /// Controls with only a global size: no min/max pinning beyond the
    /// worker's back-compatible defaults, no refinement controls, and
    /// the default §10.6 resource limits.
    pub fn new(global_size_m: f64) -> Self {
        Self {
            global_size_m,
            min_size_m: None,
            max_size_m: None,
            growth_rate: None,
            curvature_refinement: false,
            element_order: 1,
            local_refinements: Vec::new(),
            limits: MeshResourceLimits::default(),
        }
    }

    /// Refuses every invalid control by field name. This runs in Rust
    /// before any worker process is spawned, so a bad size ordering or
    /// growth rate never starts Gmsh.
    pub fn validate(&self) -> Result<(), MeshError> {
        let bad = |field: &str, reason: String| {
            MeshError::InvalidMesh(format!("mesh control field '{field}': {reason}"))
        };
        if !self.global_size_m.is_finite() || self.global_size_m <= 0.0 {
            return Err(bad(
                "global_size_m",
                format!("must be finite and positive, got {}", self.global_size_m),
            ));
        }
        for (name, value) in [
            ("min_size_m", self.min_size_m),
            ("max_size_m", self.max_size_m),
        ] {
            if let Some(v) = value {
                if !v.is_finite() || v <= 0.0 {
                    return Err(bad(name, format!("must be finite and positive, got {v}")));
                }
            }
        }
        if let (Some(min), Some(max)) = (self.min_size_m, self.max_size_m) {
            if min > max {
                return Err(bad(
                    "min_size_m",
                    format!("min_size_m {min} is larger than max_size_m {max}"),
                ));
            }
        }
        if let Some(min) = self.min_size_m {
            if self.global_size_m < min {
                return Err(bad(
                    "global_size_m",
                    format!(
                        "global_size_m {} is below min_size_m {min}",
                        self.global_size_m
                    ),
                ));
            }
        }
        if let Some(max) = self.max_size_m {
            if self.global_size_m > max {
                return Err(bad(
                    "global_size_m",
                    format!(
                        "global_size_m {} is above max_size_m {max}",
                        self.global_size_m
                    ),
                ));
            }
        }
        if !matches!(self.element_order, 1 | 2) {
            return Err(bad(
                "element_order",
                format!("must be 1 or 2, got {}", self.element_order),
            ));
        }
        if let Some(growth) = self.growth_rate {
            if !growth.is_finite() || growth <= 1.0 || growth > MESH_GROWTH_RATE_MAX {
                return Err(bad(
                    "growth_rate",
                    format!("must be finite and in (1.0, {MESH_GROWTH_RATE_MAX}], got {growth}"),
                ));
            }
        }
        for (index, refinement) in self.local_refinements.iter().enumerate() {
            let field = format!("local_refinements[{index}]");
            if refinement.group_name.trim().is_empty() {
                return Err(bad(
                    &format!("{field}.group_name"),
                    "surface group name must not be empty".into(),
                ));
            }
            if self.local_refinements[..index]
                .iter()
                .any(|earlier| earlier.group_name == refinement.group_name)
            {
                return Err(bad(
                    &format!("{field}.group_name"),
                    format!(
                        "duplicate local refinement for surface group '{}'; keep one target size per group",
                        refinement.group_name
                    ),
                ));
            }
            let target = refinement.target_size_m;
            if !target.is_finite() || target <= 0.0 {
                return Err(bad(
                    &format!("{field}.target_size_m"),
                    format!("must be finite and positive, got {target}"),
                ));
            }
            if let Some(min) = self.min_size_m {
                if target < min {
                    return Err(bad(
                        &format!("{field}.target_size_m"),
                        format!("target_size_m {target} is below min_size_m {min}"),
                    ));
                }
            }
            if let Some(max) = self.max_size_m {
                if target > max {
                    return Err(bad(
                        &format!("{field}.target_size_m"),
                        format!("target_size_m {target} is above max_size_m {max}"),
                    ));
                }
            }
        }
        self.limits.validate()
    }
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
/// [`MeshError::GmshCancelled`] / [`MeshError::GmshTimeout`]. The default
/// §10.6 resource limits apply; callers with persisted caps or §10.3
/// refinement controls use [`generate_volume_mesh_from_step_with_controls`].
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
    let controls = MeshControls {
        global_size_m,
        min_size_m,
        max_size_m,
        ..MeshControls::new(global_size_m)
    };
    generate_volume_mesh_from_step_with_controls(input_step, out_msh, &controls, cancel, timeout)
}

/// Runs the external Gmsh worker under explicit §10.3 controls and §10.6
/// resource limits. Controls are validated in Rust before any process is
/// spawned; the produced mesh's node/element counts are checked against
/// `controls.limits` immediately after parsing, before mesh validation.
pub fn generate_volume_mesh_from_step_with_controls(
    input_step: &Path,
    out_msh: &Path,
    controls: &MeshControls,
    cancel: &CancelToken,
    timeout: Option<Duration>,
) -> Result<StepVolumeMesh, MeshError> {
    controls.validate()?;
    let global_size_m = controls.global_size_m;
    let min_size_m = controls.min_size_m;
    let max_size_m = controls.max_size_m;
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
    // The worker's cwd is the job directory (see below), so absolutize
    // every path it receives before spawning; relative paths would
    // resolve inside the job dir, not the repo root.
    let input_step_abs = absolutize(input_step);
    let out_msh_abs = absolutize(out_msh);
    let worker = absolutize(&worker);
    // A relative interpreter path (e.g. .tools/venv/...) breaks the
    // same way under the job-dir cwd; a bare name stays a PATH lookup.
    let python = if Path::new(&python).components().count() > 1 {
        absolutize(Path::new(&python)).display().to_string()
    } else {
        python
    };
    let input_step = &input_step_abs;
    let out_msh = &out_msh_abs;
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
    // Additive bb-mesh/1 fields: an older worker ignores them, the
    // current worker validates and applies them. Local refinements are
    // keyed by Gmsh surface group name (`face_<tag>`); the worker
    // refuses an unknown group by name.
    let request = serde_json::json!({
        "protocol": MESH_PROTOCOL,
        "input_step": input_step.to_string_lossy().replace('\\', "/"),
        "output_msh": out_msh.to_string_lossy().replace('\\', "/"),
        "global_size_m": global_size_m,
        "min_size_m": min_size_m,
        "max_size_m": max_size_m,
        "growth_rate": controls.growth_rate,
        "curvature_refinement": controls.curvature_refinement,
        "element_order": controls.element_order,
        "local_refinements": controls.local_refinements.iter().map(|r| serde_json::json!({
            "group_name": r.group_name,
            "target_size_m": r.target_size_m,
        })).collect::<Vec<_>>(),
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
    let worker_workdir = out_msh
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    let args = vec![
        worker.display().to_string(),
        request_path.display().to_string(),
        response_path.display().to_string(),
    ];
    let outcome = blackbird_core::job_runner::run_subprocess_managed(
        "gmsh-worker",
        Path::new(&python),
        &args,
        worker_workdir,
        cancel,
        timeout,
    )
    .map_err(|err| match err {
        blackbird_core::job_runner::JobRunnerError::Cancelled { .. } => MeshError::GmshCancelled {
            path: input_step.display().to_string(),
        },
        blackbird_core::job_runner::JobRunnerError::TimedOut { timeout_ms, .. } => {
            MeshError::GmshTimeout {
                path: input_step.display().to_string(),
                timeout_s: timeout_ms as f64 / 1000.0,
            }
        }
        other => MeshError::GmshUnavailable(format!(
            "could not run Gmsh worker '{python}': {other}"
        )),
    })?;
    let response_text = match std::fs::read_to_string(&response_path) {
        Ok(text) => text,
        Err(e) => {
            // No response file: the worker died before writing one
            // (e.g. Python could not open the script). Name it as a
            // Gmsh failure with the stderr tail, not a bare I/O error.
            return Err(MeshError::GmshFailed {
                code: outcome.exit_code.unwrap_or(-1),
                stderr: format!(
                    "Gmsh worker wrote no response at '{}' ({e}); worker stderr tail:\n{}",
                    response_path.display(),
                    stderr_tail(&outcome.stderr)
                ),
            });
        }
    };
    let response: WorkerResponse = serde_json::from_str(&response_text)
        .map_err(|e| MeshError::MshParse(format!("Gmsh worker response is not valid JSON: {e}")))?;
    if response.protocol != MESH_PROTOCOL {
        return Err(MeshError::MshParse(format!(
            "Gmsh worker protocol '{}' does not match '{MESH_PROTOCOL}'",
            response.protocol
        )));
    }
    if !response.ok || outcome.exit_code != Some(0) {
        let detail = response
            .error
            .clone()
            .unwrap_or_else(|| {
                format!(
                    "worker exited with code {:?} without reporting success",
                    outcome.exit_code
                )
            });
        let traceback = response.traceback.clone().unwrap_or_default();
        return Err(MeshError::GmshFailed {
            code: outcome.exit_code.unwrap_or(-1),
            stderr: format!(
                "{detail}\n{traceback}\nworker stderr tail:\n{}",
                stderr_tail(&outcome.stderr)
            ),
        });
    }
    let raw = std::fs::read_to_string(out_msh).map_err(|source| MeshError::Io {
        path: out_msh.display().to_string(),
        source,
    })?;
    let parsed = parse_gmsh_msh2(&raw)?;

    // Split the mixed Gmsh output: Tet4/Tet10 -> volume elements,
    // Tri3/Quad4/Tri6 -> node sets named by their physical surface group.
    let mut volume_elements: Vec<ElementRecord> = Vec::new();
    let mut surface_nodes: BTreeMap<String, Vec<usize>> = BTreeMap::new();
    let mut surface_triangles: BTreeMap<String, Vec<[usize; 3]>> = BTreeMap::new();
    let mut surface_quads: BTreeMap<String, Vec<[usize; 4]>> = BTreeMap::new();
    let mut surface_tri6: BTreeMap<String, Vec<[usize; 6]>> = BTreeMap::new();
    for element in parsed.elements {
        match element.kind {
            ElementKind::Tet4 | ElementKind::Tet10 => {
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
            ElementKind::Tri6 => {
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
                surface_tri6.entry(group).or_default().push([
                    element.nodes[0],
                    element.nodes[1],
                    element.nodes[2],
                    element.nodes[3],
                    element.nodes[4],
                    element.nodes[5],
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
                    "Gmsh volume mesh contains unsupported element kind {other:?}; only Tet4/Tet10 volume elements and Tri3/Tri6/Quad4 boundary surfaces are accepted"
                )));
            }
        }
    }
    if volume_elements.is_empty() {
        return Err(MeshError::InvalidMesh(
            "Gmsh produced no Tet4/Tet10 volume elements for the STEP solid".into(),
        ));
    }
    // §10.6: enforce the resource caps on the actual counts (all nodes,
    // Tet4 volume elements) before mesh validation spends work on an
    // oversized mesh.
    controls
        .limits
        .check(parsed.nodes.len(), volume_elements.len())?;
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
        surface_tri6,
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

/// Auditable CAD-face -> mesh-surface mapping: policy plus deterministic
/// (BTreeMap-ordered) bindings. Missing/stale/legacy bindings fail closed in
/// [`FaceMeshMapping::validate_against`]; loads integrate only through a
/// bound group via [`FaceMeshMapping::integrate_bound_load`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FaceMeshMapping {
    pub policy: FaceAssociationTolerance,
    pub bindings: BTreeMap<usize, FaceMeshBinding>,
}

impl FaceMeshMapping {
    pub fn binding_for(&self, kernel_face_id: usize) -> Result<&FaceMeshBinding, MeshError> {
        self.bindings.get(&kernel_face_id).ok_or_else(|| {
            MeshError::InvalidMesh(format!(
                "CAD face {kernel_face_id} has no mesh surface binding in this mapping (bound faces: {:?})",
                self.bindings.keys().collect::<Vec<_>>()
            ))
        })
    }

    /// Revalidates every binding against current faces/volume. Legacy
    /// bindings without tolerance provenance, missing/stale faces, renamed
    /// or resized groups, and tampered error/confidence values are refused
    /// by name. Extra unbound surface groups are allowed.
    pub fn validate_against(
        &self,
        faces: &[KernelFace],
        volume: &StepVolumeMesh,
    ) -> Result<(), MeshError> {
        self.policy.validate()?;
        if faces.is_empty() {
            return Err(MeshError::InvalidMesh(
                "cannot validate a face mapping against an empty CAD face list".into(),
            ));
        }
        let mut seen_faces = std::collections::BTreeSet::new();
        for face in faces {
            if !seen_faces.insert(face.kernel_id) {
                return Err(MeshError::InvalidMesh(format!(
                    "duplicate CAD face id {} in face list",
                    face.kernel_id
                )));
            }
            self.binding_for(face.kernel_id)?;
        }
        let mut claimed: BTreeMap<&str, usize> = BTreeMap::new();
        for (key, binding) in &self.bindings {
            if *key != binding.kernel_face_id {
                return Err(MeshError::InvalidMesh(format!(
                    "stale binding: map key {key} != kernel_face_id {}",
                    binding.kernel_face_id
                )));
            }
            let face = faces.iter().find(|f| f.kernel_id == *key).ok_or_else(|| {
                MeshError::InvalidMesh(format!(
                    "stale binding for CAD face {key}: face absent from current topology"
                ))
            })?;
            if binding.tolerance != Some(self.policy) {
                return Err(MeshError::InvalidMesh(format!(
                    "binding for CAD face {key} has missing/mismatched tolerance provenance (legacy or stale); re-map before use"
                )));
            }
            if let Some(other) = claimed.insert(binding.surface_group.as_str(), *key) {
                return Err(MeshError::InvalidMesh(format!(
                    "surface group '{}' already bound to CAD face {other}; cannot also bind CAD face {key}",
                    binding.surface_group
                )));
            }
            let group = volume
                .surface_groups
                .get(&binding.surface_group)
                .ok_or_else(|| {
                    MeshError::InvalidMesh(format!(
                        "binding for CAD face {key} names missing surface group '{}'",
                        binding.surface_group
                    ))
                })?;
            let nodes = volume
                .mesh
                .node_sets
                .get(&binding.surface_group)
                .ok_or_else(|| {
                    MeshError::InvalidMesh(format!(
                        "surface group '{}' has no node set in the volume mesh",
                        binding.surface_group
                    ))
                })?;
            if nodes.is_empty() || binding.node_count != nodes.len() {
                return Err(MeshError::InvalidMesh(format!(
                    "stale binding for CAD face {key}: recorded node_count {} != actual {} for group '{}'",
                    binding.node_count, nodes.len(), binding.surface_group
                )));
            }
            if !group.area_m2.is_finite()
                || group.area_m2 <= 0.0
                || group.center_of_mass_m.iter().any(|v| !v.is_finite())
                || !face.area_m2.is_finite()
                || face.area_m2 <= 0.0
                || face.centroid_m.iter().any(|v| !v.is_finite())
            {
                return Err(MeshError::InvalidMesh(format!(
                    "corrupt geometry for CAD face {key} / surface group '{}'",
                    binding.surface_group
                )));
            }
            let area_rel = (face.area_m2 - group.area_m2).abs() / face.area_m2.max(group.area_m2);
            let dist = centroid_distance(face.centroid_m, group.center_of_mass_m);
            if area_rel > self.policy.area_rel_tol || dist > self.policy.centroid_tol_m {
                return Err(MeshError::InvalidMesh(format!(
                    "stale binding for CAD face {key}: recomputed area_rel {area_rel:.6} / centroid {dist:.6} m outside policy",
                )));
            }
            if (binding.area_rel_error - area_rel).abs() > 1e-12
                || (binding.centroid_error_m - dist).abs() > 1e-12
            {
                return Err(MeshError::InvalidMesh(format!(
                    "tampered/stale binding for CAD face {key}: recorded errors do not match recomputed values"
                )));
            }
            let normalized = 0.5 * (area_rel / self.policy.area_rel_tol)
                + 0.5 * (dist / self.policy.centroid_tol_m);
            let confidence = (1.0 - normalized).clamp(0.0, 1.0);
            if !(0.0..=1.0).contains(&binding.confidence)
                || (binding.confidence - confidence).abs() > 1e-12
                || binding.candidates_considered == 0
                || (binding.candidates_considered == 1) != binding.score_margin.is_none()
                || binding
                    .score_margin
                    .is_some_and(|m| !m.is_finite() || m < self.policy.ambiguity_score_gap)
            {
                return Err(MeshError::InvalidMesh(format!(
                    "tampered/stale binding provenance for CAD face {key}: confidence/candidates/margin inconsistent"
                )));
            }
        }
        Ok(())
    }

    /// Integrates a load only over the bound group's Tri3/Quad4 connectivity,
    /// in canonical element order so shuffled connectivity gives identical
    /// nodal loads. Missing binding/connectivity fails closed by name.
    pub fn integrate_bound_load(
        &self,
        kernel_face_id: usize,
        volume: &StepVolumeMesh,
        load: SurfaceLoad,
    ) -> Result<Vec<(usize, [f64; 3])>, MeshError> {
        let binding = self.binding_for(kernel_face_id)?;
        let mut tris = volume
            .surface_triangles
            .get(&binding.surface_group)
            .cloned()
            .unwrap_or_default();
        let mut quads = volume
            .surface_quads
            .get(&binding.surface_group)
            .cloned()
            .unwrap_or_default();
        let mut tri6 = volume
            .surface_tri6
            .get(&binding.surface_group)
            .cloned()
            .unwrap_or_default();
        if !tri6.is_empty() && tris.is_empty() && quads.is_empty() {
            tri6.sort_unstable();
            return integrate_tri6_surface_load(&volume.mesh.nodes, &tri6, load);
        }
        if tris.is_empty() && quads.is_empty() {
            return Err(MeshError::InvalidMesh(format!(
                "bound surface group '{}' for CAD face {kernel_face_id} has no Tri3/Tri6/Quad4 connectivity to integrate over",
                binding.surface_group
            )));
        }
        tris.sort_unstable();
        quads.sort_unstable();
        integrate_surface_load(&volume.mesh.nodes, &tris, &quads, load)
    }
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
    Ok(map_cad_faces_to_surface_mapping(faces, volume, policy)?.bindings)
}

/// Maps CAD faces to an auditable [`FaceMeshMapping`]. Empty/duplicate face
/// lists, duplicate surface-group claims and corrupt surface groups are
/// refused by name; nothing is silently overwritten or filtered out.
pub fn map_cad_faces_to_surface_mapping(
    faces: &[KernelFace],
    volume: &StepVolumeMesh,
    policy: &FaceAssociationTolerance,
) -> Result<FaceMeshMapping, MeshError> {
    policy.validate()?;
    if faces.is_empty() {
        return Err(MeshError::InvalidMesh(
            "cannot map an empty CAD face list to surface groups".into(),
        ));
    }
    for (name, group) in &volume.surface_groups {
        if !group.area_m2.is_finite()
            || group.area_m2 <= 0.0
            || group.center_of_mass_m.iter().any(|v| !v.is_finite())
        {
            return Err(MeshError::InvalidMesh(format!(
                "corrupt Gmsh surface group '{name}': non-finite or non-positive area/centroid (area {}, centroid {:?})",
                group.area_m2, group.center_of_mass_m
            )));
        }
    }
    let mut seen_faces = std::collections::BTreeSet::new();
    for face in faces {
        if !seen_faces.insert(face.kernel_id) {
            return Err(MeshError::InvalidMesh(format!(
                "duplicate CAD face id {} in face list; refusing to overwrite its binding",
                face.kernel_id
            )));
        }
    }
    let mut claimed_groups: BTreeMap<String, usize> = BTreeMap::new();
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
                if let Some(other) = claimed_groups.get(*name) {
                    return Err(MeshError::InvalidMesh(format!(
                        "Gmsh surface group '{name}' already bound to CAD face {other}; cannot also bind CAD face {}",
                        face.kernel_id
                    )));
                }
                claimed_groups.insert((*name).clone(), face.kernel_id);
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
    Ok(FaceMeshMapping {
        policy: *policy,
        bindings,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn protocol_constant_matches_worker() {
        assert_eq!(MESH_PROTOCOL, "bb-mesh/1");
    }

    #[test]
    fn absolutize_makes_worker_paths_absolute() {
        // Regression: worker cwd is the job dir, so repo-root-relative
        // script/request/response/input/output paths must be absolutized
        // before spawn or Python cannot find bb_gmsh_worker.py.
        for rel in [
            "scripts/bb_gmsh_worker.py",
            "target/structural/l_bracket/jobs/1/mesh.mesh-request.json",
            "target/structural/l_bracket/jobs/1/mesh.mesh-response.json",
            "target/structural/l_bracket/jobs/1/input.step",
            "target/structural/l_bracket/jobs/1/mesh.msh",
        ] {
            let abs = absolutize(Path::new(rel));
            assert!(abs.is_absolute(), "{rel} -> {}", abs.display());
            assert!(abs.ends_with(rel), "{rel} -> {}", abs.display());
        }
        // Already-absolute paths pass through unchanged. The fixture must
        // be absolute on the host platform: "/tmp/..." has no drive letter
        // on Windows, so it is not absolute there (CI windows core).
        #[cfg(windows)]
        let already_abs = r"C:\tmp\x\mesh.msh";
        #[cfg(not(windows))]
        let already_abs = "/tmp/x/mesh.msh";
        let already = absolutize(Path::new(already_abs));
        assert_eq!(already, PathBuf::from(already_abs));
    }

    #[test]
    fn stderr_tail_keeps_the_end_and_trims() {
        assert_eq!(stderr_tail(b"boom\n"), "boom");
        let long = vec![b'a'; 5000];
        assert_eq!(stderr_tail(&long).len(), 2000);
        assert_eq!(stderr_tail(b""), "");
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

    #[test]
    fn invalid_mesh_controls_are_refused_by_field_before_any_process() {
        // Every case uses a nonexistent STEP input: a controls refusal
        // (InvalidMesh naming the field) instead of the missing-file Io
        // error proves validation runs before the worker is spawned.
        let cases: Vec<(MeshControls, &str)> = vec![
            (
                MeshControls {
                    min_size_m: Some(0.02),
                    max_size_m: Some(0.01),
                    ..MeshControls::new(0.015)
                },
                "min_size_m",
            ),
            (
                MeshControls {
                    min_size_m: Some(0.02),
                    ..MeshControls::new(0.01)
                },
                "global_size_m",
            ),
            (
                MeshControls {
                    max_size_m: Some(0.005),
                    ..MeshControls::new(0.01)
                },
                "global_size_m",
            ),
            (
                MeshControls {
                    growth_rate: Some(1.0),
                    ..MeshControls::new(0.01)
                },
                "growth_rate",
            ),
            (
                MeshControls {
                    growth_rate: Some(3.5),
                    ..MeshControls::new(0.01)
                },
                "growth_rate",
            ),
            (
                MeshControls {
                    local_refinements: vec![LocalGroupRefinement {
                        group_name: " ".into(),
                        target_size_m: 0.002,
                    }],
                    ..MeshControls::new(0.01)
                },
                "group_name",
            ),
            (
                MeshControls {
                    min_size_m: Some(0.004),
                    local_refinements: vec![LocalGroupRefinement {
                        group_name: "face_1".into(),
                        target_size_m: 0.002,
                    }],
                    ..MeshControls::new(0.01)
                },
                "target_size_m",
            ),
            (
                MeshControls {
                    limits: MeshResourceLimits::with_overrides(Some(0), None),
                    ..MeshControls::new(0.01)
                },
                "max_elements",
            ),
        ];
        for (controls, field) in cases {
            let err = generate_volume_mesh_from_step_with_controls(
                Path::new("no-such-input.step"),
                Path::new("out.msh"),
                &controls,
                &CancelToken::never(),
                Some(DEFAULT_MESH_TIMEOUT),
            )
            .unwrap_err();
            match &err {
                MeshError::InvalidMesh(message) => {
                    assert!(message.contains(field), "{message} should name {field}");
                }
                other => panic!("expected InvalidMesh naming {field}, got {other:?}"),
            }
        }
        // Valid controls reach the input check (Io), proving the order.
        let err = generate_volume_mesh_from_step_with_controls(
            Path::new("no-such-input.step"),
            Path::new("out.msh"),
            &MeshControls::new(0.01),
            &CancelToken::never(),
            Some(DEFAULT_MESH_TIMEOUT),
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
    fn uniform_pressure_refuses_mixed_sign_and_perpendicular_hint() {
        // One planar tri (normal +z) plus one tri in the xz-plane whose
        // normal is -y: dot with hint +z is exactly 0 (perpendicular).
        let nodes = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        let load = SurfaceLoad::UniformPressure {
            pressure_pa: 10.0,
            outward_normal: [0.0, 0.0, 1.0],
        };
        let err = integrate_surface_load(&nodes, &[[0, 1, 2], [0, 1, 3]], &[], load).unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("surface triangle 1"), "{msg}");
        assert!(msg.contains("perpendicular"), "{msg}");
        // Mixed sign: second tri wound opposite (normal -z) while first +z.
        let err = integrate_surface_load(&nodes, &[[0, 1, 2], [0, 2, 1]], &[], load).unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("surface triangle 1"), "{msg}");
        assert!(msg.contains("mixed"), "{msg}");
        // Curved wrap >90 deg: tri normal has negative z while hint +z and
        // the other tri positive -> mixed, named.
        let curved = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, -1.0],
        ];
        let err = integrate_surface_load(&curved, &[[0, 1, 2], [1, 2, 3]], &[], load).unwrap_err();
        assert!(format!("{err}").contains("mixed"), "{err}");
        // All-negative (uniform reversed winding) still integrates, flipped.
        let loads = integrate_surface_load(&nodes, &[[0, 2, 1]], &[], load).unwrap();
        let sum_z: f64 = loads.iter().map(|(_, f)| f[2]).sum();
        assert!((sum_z + 5.0).abs() < 1e-12, "sum_z {sum_z}");
    }

    #[test]
    fn uniform_pressure_refuses_mixed_sign_wrap_against_hint() {
        // First triangle's area vector is +z, second is -z, hint is +z: the
        // face wraps past 90 degrees (or is inconsistently wound). Flipping
        // the second element independently would silently apply outward
        // pressure there, so the whole load is refused naming that element.
        let nodes = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 2.0, 0.0],
            [0.0, 2.0, 0.0],
        ];
        let tris = [[0usize, 1, 2], [0, 3, 2]];
        let err = integrate_surface_load(
            &nodes,
            &tris,
            &[],
            SurfaceLoad::UniformPressure {
                pressure_pa: 100.0,
                outward_normal: [0.0, 0.0, 1.0],
            },
        )
        .unwrap_err();
        assert!(matches!(err, MeshError::InvalidMesh(_)), "{err:?}");
        let msg = format!("{err}");
        assert!(msg.contains("surface triangle 1"), "{msg}");
    }

    #[test]
    fn uniform_pressure_refuses_quad_halves_straddling_hint() {
        // Quad half-triangle 0 has a +z area vector, half-triangle 1 a -z
        // one; the mixed sign must refuse naming the second half.
        let nodes = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [2.0, 0.0, 0.0],
        ];
        let err = integrate_surface_load(
            &nodes,
            &[],
            &[[0usize, 1, 2, 3]],
            SurfaceLoad::UniformPressure {
                pressure_pa: 100.0,
                outward_normal: [0.0, 0.0, 1.0],
            },
        )
        .unwrap_err();
        assert!(matches!(err, MeshError::InvalidMesh(_)), "{err:?}");
        let msg = format!("{err}");
        assert!(msg.contains("surface quad 0 half-triangle 1"), "{msg}");
    }

    #[test]
    fn uniform_pressure_refuses_element_perpendicular_to_hint() {
        // Triangle in the xz-plane: its area vector is -y, exactly
        // perpendicular to the +z hint, so the hint cannot orient it.
        let nodes = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
        let err = integrate_surface_load(
            &nodes,
            &[[0usize, 1, 2]],
            &[],
            SurfaceLoad::UniformPressure {
                pressure_pa: 100.0,
                outward_normal: [0.0, 0.0, 1.0],
            },
        )
        .unwrap_err();
        assert!(matches!(err, MeshError::InvalidMesh(_)), "{err:?}");
        let msg = format!("{err}");
        assert!(msg.contains("surface triangle 0"), "{msg}");
        assert!(msg.contains("perpendicular"), "{msg}");
    }

    #[test]
    fn uniform_pressure_curved_face_within_90_degrees_is_exact() {
        // Two triangles whose area vectors sit at +45 and -45 degrees from
        // the +z hint (each 0.5 * (sin45, 0, cos45) mirrored in x), so the
        // vector area is exactly (0, 0, cos45) and the resultant is
        // -p * vector-area. Reversing both windings (uniform negative sign)
        // must give the identical resultant.
        let c = std::f64::consts::FRAC_1_SQRT_2;
        let nodes = [
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [-c, 0.0, c],
            [2.0, 0.0, 0.0],
            [2.0, 1.0, 0.0],
            [2.0 - c, 0.0, -c],
        ];
        let load = SurfaceLoad::UniformPressure {
            pressure_pa: 100.0,
            outward_normal: [0.0, 0.0, 1.0],
        };
        for tris in [[[0usize, 1, 2], [3, 4, 5]], [[0usize, 2, 1], [3, 5, 4]]] {
            let loads = integrate_surface_load(&nodes, &tris, &[], load).unwrap();
            let sum = [
                loads.iter().map(|(_, f)| f[0]).sum::<f64>(),
                loads.iter().map(|(_, f)| f[1]).sum::<f64>(),
                loads.iter().map(|(_, f)| f[2]).sum::<f64>(),
            ];
            assert!(sum[0].abs() < 1e-12, "sum {sum:?}");
            assert!(sum[1].abs() < 1e-12, "sum {sum:?}");
            assert!((sum[2] + 100.0 * c).abs() < 1e-12, "sum {sum:?}");
        }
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
            surface_tri6: BTreeMap::new(),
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
        let exact = map_cad_faces_to_surface_groups_with_policy(
            std::slice::from_ref(&face),
            &exact_volume,
            &policy,
        )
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

    #[test]
    fn face_mesh_mapping_refuses_duplicate_face_duplicate_group_empty_and_corrupt() {
        let policy = FaceAssociationTolerance::for_length_tolerance(0.01);
        let volume = test_volume_with_groups(&[("g", 1.0, [0.0; 3], 4)]);
        // duplicate kernel_id
        let err = map_cad_faces_to_surface_mapping(
            &[test_face(1, 1.0, [0.0; 3]), test_face(1, 1.0, [0.0; 3])],
            &volume,
            &policy,
        )
        .unwrap_err();
        assert!(format!("{err}").contains("duplicate"), "{err:?}");
        // duplicate group claim: two faces same signature one group
        let err = map_cad_faces_to_surface_mapping(
            &[test_face(1, 1.0, [0.0; 3]), test_face(2, 1.0, [0.0; 3])],
            &volume,
            &policy,
        )
        .unwrap_err();
        assert!(format!("{err}").contains("already bound"), "{err:?}");
        // empty
        assert!(map_cad_faces_to_surface_mapping(&[], &volume, &policy).is_err());
        // corrupt group beside valid
        let mut v2 =
            test_volume_with_groups(&[("g", 1.0, [0.0; 3], 4), ("bad", f64::NAN, [0.0; 3], 4)]);
        let err = map_cad_faces_to_surface_mapping(&[test_face(1, 1.0, [0.0; 3])], &v2, &policy)
            .unwrap_err();
        assert!(format!("{err}").contains("bad"), "{err:?}");
        v2.surface_groups.get_mut("bad").unwrap().area_m2 = 2.0;
        assert!(
            map_cad_faces_to_surface_mapping(&[test_face(1, 1.0, [0.0; 3])], &v2, &policy).is_ok()
        );
    }

    #[test]
    fn face_mesh_mapping_deterministic_resultant_moment_and_stale_validation() {
        let policy = FaceAssociationTolerance::for_length_tolerance(0.01);
        let mut volume = test_volume_with_groups(&[("face_top", 12.0, [2.0, 1.5, 0.0], 4)]);
        volume.mesh.nodes = vec![
            [0.0, 0.0, 0.0],
            [4.0, 0.0, 0.0],
            [4.0, 3.0, 0.0],
            [0.0, 3.0, 0.0],
        ];
        volume
            .surface_triangles
            .insert("face_top".into(), vec![[0, 2, 3], [0, 1, 2]]);
        let face = test_face(9, 12.0, [2.0, 1.5, 0.0]);
        let mapping =
            map_cad_faces_to_surface_mapping(std::slice::from_ref(&face), &volume, &policy)
                .unwrap();
        mapping
            .validate_against(std::slice::from_ref(&face), &volume)
            .unwrap();
        let loads = mapping
            .integrate_bound_load(9, &volume, SurfaceLoad::TotalForce([12.0, -6.0, 3.0]))
            .unwrap();
        let resultant: [f64; 3] = loads.iter().fold([0.0; 3], |mut a, (_, f)| {
            for d in 0..3 {
                a[d] += f[d];
            }
            a
        });
        assert!(
            (resultant[0] - 12.0).abs() < 1e-12
                && (resultant[1] + 6.0).abs() < 1e-12
                && (resultant[2] - 3.0).abs() < 1e-12,
            "{resultant:?}"
        );
        let mz: f64 = loads
            .iter()
            .map(|(n, f)| volume.mesh.nodes[*n][0] * f[1] - volume.mesh.nodes[*n][1] * f[0])
            .sum();
        assert!((mz - (-30.0)).abs() < 1e-12, "mz {mz}");
        // shuffled triangles identical loads
        volume
            .surface_triangles
            .insert("face_top".into(), vec![[0, 1, 2], [0, 2, 3]]);
        let loads2 = mapping
            .integrate_bound_load(9, &volume, SurfaceLoad::TotalForce([12.0, -6.0, 3.0]))
            .unwrap();
        assert_eq!(loads, loads2);
        // missing binding / stale / legacy
        assert!(mapping.binding_for(99).is_err());
        assert!(mapping
            .integrate_bound_load(99, &volume, SurfaceLoad::TotalForce([1.0, 0.0, 0.0]))
            .is_err());
        let mut stale = mapping.clone();
        stale.bindings.get_mut(&9).unwrap().node_count = 99;
        assert!(stale
            .validate_against(std::slice::from_ref(&face), &volume)
            .is_err());
        let mut legacy = mapping.clone();
        legacy.bindings.get_mut(&9).unwrap().tolerance = None;
        assert!(legacy
            .validate_against(std::slice::from_ref(&face), &volume)
            .is_err());
        // bound group no connectivity
        volume.surface_triangles.clear();
        assert!(mapping
            .integrate_bound_load(9, &volume, SurfaceLoad::TotalForce([1.0, 0.0, 0.0]))
            .is_err());
    }

    #[test]
    fn tri6_msh2_parsing_preserves_physical_surface_groups() {
        let msh = "\
$MeshFormat
2.2 0 8
$EndMeshFormat
$PhysicalNames
1
2 7 \"face_top\"
$EndPhysicalNames
$Nodes
6
1 0 0 0
2 2 0 0
3 0 3 0
4 1 0 0
5 1 1.5 0
6 0 1.5 0
$EndNodes
$Elements
1
1 9 2 7 1 1 2 3 4 5 6
$EndElements
";
        let parsed = parse_gmsh_msh2(msh).expect("parse Tri6 MSH2");
        assert_eq!(parsed.elements.len(), 1);
        assert_eq!(parsed.elements[0].kind, ElementKind::Tri6);
        assert_eq!(parsed.elements[0].nodes, vec![0, 1, 2, 3, 4, 5]);
        assert_eq!(parsed.elements[0].physical_tag.as_deref(), Some("face_top"));
    }

    #[test]
    fn tri6_uniform_pressure_conserves_resultant_force() {
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 3.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.5, 0.0],
            [0.0, 1.5, 0.0],
        ];
        let tri6 = vec![[0, 1, 2, 3, 4, 5]];
        let pressure_pa = 100.0;
        let loads = integrate_tri6_surface_load(
            &nodes,
            &tri6,
            SurfaceLoad::UniformPressure {
                pressure_pa,
                outward_normal: [0.0, 0.0, 1.0],
            },
        )
        .expect("integrate Tri6 uniform pressure");
        // Area = 0.5 * 2 * 3 = 3.0 m^2 -> resultant Fz = -300.0 N, all at mid-edge nodes 3,4,5 (-100 N each).
        assert_eq!(loads.len(), 3);
        let mut sum_fz = 0.0;
        for (nid, f) in loads {
            assert!((3..=5).contains(&nid), "unexpected corner load on node {nid}");
            assert!((f[2] - (-100.0)).abs() < 1e-12);
            sum_fz += f[2];
        }
        assert!((sum_fz - (-300.0)).abs() < 1e-12);
    }

    #[test]
    fn tri6_rejects_degenerate_or_oob_element() {
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.5, 0.0, 0.0],
            [1.5, 0.0, 0.0],
            [1.0, 0.0, 0.0],
        ];
        assert!(integrate_tri6_surface_load(
            &nodes,
            &[[0, 1, 2, 3, 4, 5]],
            SurfaceLoad::TotalForce([1.0, 0.0, 0.0]),
        )
        .is_err());
        assert!(integrate_tri6_surface_load(
            &nodes,
            &[[0, 1, 2, 3, 4, 99]],
            SurfaceLoad::TotalForce([1.0, 0.0, 0.0]),
        )
        .is_err());
        assert!(integrate_tri6_surface_load(
            &nodes,
            &[],
            SurfaceLoad::TotalForce([1.0, 0.0, 0.0]),
        )
        .is_err());
    }

    #[test]
    fn mesh_controls_validates_element_order() {
        let def = MeshControls::new(0.01);
        assert_eq!(def.element_order, 1);
        assert!(def.validate().is_ok());

        let order2 = MeshControls {
            element_order: 2,
            ..MeshControls::new(0.01)
        };
        assert!(order2.validate().is_ok());

        for bad_order in [0u8, 3u8, 4u8] {
            let bad = MeshControls {
                element_order: bad_order,
                ..MeshControls::new(0.01)
            };
            let err = bad.validate().expect_err("invalid element_order must fail");
            assert!(err.to_string().contains("element_order"), "got: {err}");
        }
    }

    #[test]
    fn tri6_micro_scale_pressure_conserves_force_and_refuses_fold() {
        let s = 1e-6_f64;
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [2.0 * s, 0.0, 0.0],
            [0.0, 3.0 * s, 0.0],
            [s, 0.0, 0.0],
            [s, 1.5 * s, 0.1 * s], // slight curvature on micro element
            [0.0, 1.5 * s, 0.0],
        ];
        let pressure_pa = 1.0e5;
        let loads = integrate_tri6_surface_load(
            &nodes,
            &[[0, 1, 2, 3, 4, 5]],
            SurfaceLoad::UniformPressure {
                pressure_pa,
                outward_normal: [0.0, 0.0, 1.0],
            },
        )
        .expect("micro curved Tri6 pressure");
        let pts: [[f64; 3]; 6] = std::array::from_fn(|i| nodes[i]);
        let (_, v_exact, _) = crate::element::tri6_curved_nodal_weights(pts);
        let mut exact_sum = [0.0_f64; 3];
        for vw in v_exact {
            for d in 0..3 {
                exact_sum[d] += -pressure_pa * vw[d];
            }
        }
        let mut got_sum = [0.0_f64; 3];
        for (_, f) in loads {
            for d in 0..3 {
                got_sum[d] += f[d];
            }
        }
        let mag = (exact_sum[0].powi(2) + exact_sum[1].powi(2) + exact_sum[2].powi(2)).sqrt();
        let diff = ((got_sum[0] - exact_sum[0]).powi(2)
            + (got_sum[1] - exact_sum[1]).powi(2)
            + (got_sum[2] - exact_sum[2]).powi(2))
        .sqrt();
        assert!(diff / mag < 1e-12, "micro force conservation diff/mag = {}", diff / mag);

        // Folded Tri6 must be refused.
        let mut folded = nodes;
        folded[3] = [s, 2.8 * s, 0.0];
        assert!(integrate_tri6_surface_load(
            &folded,
            &[[0, 1, 2, 3, 4, 5]],
            SurfaceLoad::UniformPressure {
                pressure_pa,
                outward_normal: [0.0, 0.0, 1.0],
            },
        )
        .is_err());
    }
}
