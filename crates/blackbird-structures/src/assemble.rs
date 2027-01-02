// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Global stiffness assembly, generalized constraints, and multi-physics loads
//! (point, distributed beam, face pressure, gravity, centrifugal, and mapped aero pressure).

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::element::{
    bar2_stiffness_3d, beam2_stiffness_3d, hex8_stiffness_c3d8i, hex8_volume,
    quad4_shell_stiffness_mitc4, tet10_stiffness_3d, tet10_volume, tet4_stiffness_and_b,
    tet4_volume, tri3_local_frame, tri3_shell_stiffness, tri6_shell_stiffness, BeamSection,
    ElementError,
};
use crate::material::{IsotropicElastic, MaterialError, MaterialRecord};
use crate::mesh::{ElementKind, ElementRecord, StructMesh};
use crate::solve_opt::CsrMatrix;

#[derive(Debug, Error)]
pub enum AssembleError {
    #[error(transparent)]
    Element(#[from] ElementError),
    /// An element formulation refused its own geometry (inverted or
    /// degenerate Tet4/Hex8). The element id is named because the bare
    /// formulation error ("Hex8 Jacobian determinant must be positive")
    /// does not say which of a mesh's elements to fix; a locally
    /// inverted Hex8 can pass `StructMesh::validate`'s approximate
    /// signed-volume measure and only be caught here, at assembly.
    #[error("element {element_id} ({kind:?}): {source}")]
    ElementGeometry {
        element_id: usize,
        kind: ElementKind,
        #[source]
        source: ElementError,
    },
    #[error(transparent)]
    Material(#[from] MaterialError),
    #[error("unsupported element kind in assembly: {0:?}")]
    UnsupportedElement(ElementKind),
    #[error("node index {0} out of bounds")]
    NodeOutOfBounds(usize),
    #[error("no element with id {0} in the mesh (loads name elements by id, not by position)")]
    ElementOutOfBounds(usize),
    #[error("load targets element {element_id}, which is {kind:?}, not a {expected} element")]
    LoadOnWrongElement {
        element_id: usize,
        kind: ElementKind,
        expected: &'static str,
    },
    #[error("invalid load: {0}")]
    InvalidLoad(String),
    #[error("local DOF index {0} out of bounds (max {1})")]
    DofOutOfBounds(usize, usize),
    #[error("missing section/thickness for {0}")]
    MissingSection(&'static str),
    #[error(
        "symmetry constraint preset axis = {axis}; use 0 (x), 1 (y) or 2 (z) \
         (refusing instead of clamping to a different axis than named)"
    )]
    BadSymmetryAxis { axis: usize },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct DirichletBc {
    pub node: usize,
    /// Local DOF index: 0=ux, 1=uy, 2=uz (and 3=rx, 4=ry, 5=rz for 6-DOF elements).
    pub dof: usize,
    pub value: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
// deny_unknown_fields works on internally-tagged enums in current serde:
// a typo beside `nodes`/`axis` is refused naming the field, not dropped.
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum ConstraintPreset {
    Fixed { nodes: Vec<usize> },
    Pinned { nodes: Vec<usize> },
    Symmetry { nodes: Vec<usize>, axis: usize },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PointLoad {
    pub node: usize,
    pub force: [f64; 3],
    #[serde(default)]
    pub moment: [f64; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct DistributedBeamLoad {
    pub element_id: usize,
    /// Uniform force per unit length [fx, fy, fz] in global N/m.
    pub force_per_m: [f64; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct FacePressureLoad {
    pub element_id: usize,
    /// Pressure in Pa applied along the outward Tri3 surface normal.
    pub pressure_pa: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AeroPressurePoint {
    pub position_m: [f64; 3],
    pub pressure_pa: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AeroPressureField {
    /// Dynamic pressure q_inf (Pa) used if mapping Cp, or direct pressure_pa points.
    pub points: Vec<AeroPressurePoint>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct CentrifugalLoad {
    pub omega_rad_s: [f64; 3],
    pub origin_m: [f64; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
#[serde(deny_unknown_fields)]
pub struct SectionConfig {
    #[serde(default)]
    pub bar_area_m2: Option<f64>,
    #[serde(default)]
    pub beam_section: Option<BeamSection>,
    #[serde(default)]
    pub shell_thickness_m: Option<f64>,
}

#[derive(Debug, Clone)]
pub struct AssembledSystem {
    pub n_dof: usize,
    pub dof_per_node: usize,
    pub k_global: Vec<f64>,
    pub f_global: Vec<f64>,
    pub dirichlet: Vec<DirichletBc>,
}

/// Sparse triplet-assembled static system (`O(nnz)` memory, no dense `n x n`
/// buffer). Shared with [`assemble_multimaterial_solid_sparse`] and
/// [`crate::solve::solve_linear_system_sparse`].
#[derive(Debug, Clone)]
pub struct SparseAssembledSystem {
    pub n_dof: usize,
    pub dof_per_node: usize,
    pub triplets: Vec<(usize, usize, f64)>,
    pub f_global: Vec<f64>,
    pub dirichlet: Vec<DirichletBc>,
}

/// Expand constraint presets into Dirichlet BCs. A symmetry axis above 2
/// names no translational DOF, so it is refused by name
/// ([`AssembleError::BadSymmetryAxis`]) rather than clamped onto the z axis,
/// which would silently constrain a different plane than the scene named.
pub fn expand_constraint_presets(
    presets: &[ConstraintPreset],
    dof_per_node: usize,
) -> Result<Vec<DirichletBc>, AssembleError> {
    let mut out = Vec::new();
    for p in presets {
        match p {
            ConstraintPreset::Fixed { nodes } => {
                for &node in nodes {
                    for dof in 0..dof_per_node {
                        out.push(DirichletBc {
                            node,
                            dof,
                            value: 0.0,
                        });
                    }
                }
            }
            ConstraintPreset::Pinned { nodes } => {
                for &node in nodes {
                    for dof in 0..3 {
                        out.push(DirichletBc {
                            node,
                            dof,
                            value: 0.0,
                        });
                    }
                }
            }
            ConstraintPreset::Symmetry { nodes, axis } => {
                if *axis > 2 {
                    return Err(AssembleError::BadSymmetryAxis { axis: *axis });
                }
                let ax = *axis;
                for &node in nodes {
                    out.push(DirichletBc {
                        node,
                        dof: ax,
                        value: 0.0,
                    });
                    if dof_per_node == 6 {
                        for r in 0..3 {
                            if r != ax {
                                out.push(DirichletBc {
                                    node,
                                    dof: 3 + r,
                                    value: 0.0,
                                });
                            }
                        }
                    }
                }
            }
        }
    }
    Ok(out)
}

/// Loads name their target by element `id` — the same id results report —
/// never by position in `mesh.elements`. (Position lookup meant a scene
/// whose ids were offset or shuffled either failed on a load whose element
/// existed or, worse, loaded a different element silently.)
pub fn element_by_id(
    mesh: &StructMesh,
    element_id: usize,
) -> Result<&crate::mesh::ElementRecord, AssembleError> {
    mesh.elements
        .iter()
        .find(|e| e.id == element_id)
        .ok_or(AssembleError::ElementOutOfBounds(element_id))
}

pub fn mesh_dof_per_node(mesh: &StructMesh) -> usize {
    if mesh.elements.iter().any(|e| {
        matches!(
            e.kind,
            ElementKind::Beam2 | ElementKind::Tri3 | ElementKind::Quad4 | ElementKind::Tri6
        )
    }) {
        6
    } else {
        3
    }
}

/// Element volume exactly as stiffness assembly derives it (Bar2/Beam2
/// section area x length, Tri3 area x thickness, Tet4 signed det/6,
/// Hex8 Gauss-point Jacobian sum), with the same degenerate/section
/// refusals. One definition for assembly and preflight body forces.
fn element_volume(
    mesh: &StructMesh,
    elem: &crate::mesh::ElementRecord,
    sections: &SectionConfig,
) -> Result<f64, AssembleError> {
    let expected = elem.kind.expected_node_count();
    if elem.nodes.len() != expected {
        return Err(AssembleError::InvalidLoad(format!(
            "element {} ({:?}) has {} nodes, expected {expected}",
            elem.id,
            elem.kind,
            elem.nodes.len()
        )));
    }
    let mut pts = Vec::with_capacity(expected);
    for &nid in &elem.nodes {
        pts.push(
            *mesh
                .nodes
                .get(nid)
                .ok_or(AssembleError::NodeOutOfBounds(nid))?,
        );
    }
    let length = |p0: [f64; 3], p1: [f64; 3]| -> Result<f64, AssembleError> {
        let d = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
        let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if !len.is_finite() || len <= 1e-12 {
            return Err(ElementError::DegenerateGeometry(format!(
                "element {} length too small ({len})",
                elem.id
            ))
            .into());
        }
        Ok(len)
    };
    match elem.kind {
        ElementKind::Bar2 => {
            let area = sections
                .bar_area_m2
                .ok_or(AssembleError::MissingSection("bar_area_m2"))?;
            if !area.is_finite() || area <= 0.0 {
                return Err(ElementError::InvalidProperty(format!(
                    "bar area_m2 must be positive, got {area}"
                ))
                .into());
            }
            Ok(area * length(pts[0], pts[1])?)
        }
        ElementKind::Beam2 => {
            let sec = sections
                .beam_section
                .ok_or(AssembleError::MissingSection("beam_section"))?;
            sec.validate()?;
            Ok(sec.area_m2 * length(pts[0], pts[1])?)
        }
        ElementKind::Tri3 => {
            let thickness = sections
                .shell_thickness_m
                .ok_or(AssembleError::MissingSection("shell_thickness_m"))?;
            if thickness <= 0.0 || !thickness.is_finite() {
                return Err(ElementError::InvalidProperty(
                    "shell thickness must be positive".into(),
                )
                .into());
            }
            Ok(tri3_local_frame(pts[0], pts[1], pts[2])?.area * thickness)
        }
        ElementKind::Tet4 => Ok(tet4_volume([pts[0], pts[1], pts[2], pts[3]])?),
        ElementKind::Tet10 => {
            let mut p10 = [[0.0_f64; 3]; 10];
            for (a, &p) in pts.iter().enumerate() {
                p10[a] = p;
            }
            Ok(tet10_volume(p10)?)
        }
        ElementKind::Hex8 => Ok(hex8_volume([
            pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7],
        ])?),
        ElementKind::Quad4 => {
            let thickness = sections
                .shell_thickness_m
                .ok_or(AssembleError::MissingSection("shell_thickness_m"))?;
            if thickness <= 0.0 || !thickness.is_finite() {
                return Err(ElementError::InvalidProperty(
                    "shell thickness must be positive".into(),
                )
                .into());
            }
            let a1 = tri3_local_frame(pts[0], pts[1], pts[2])?.area;
            let a2 = tri3_local_frame(pts[0], pts[2], pts[3])?.area;
            Ok((a1 + a2) * thickness)
        }
        ElementKind::Tri6 => {
            let thickness = sections
                .shell_thickness_m
                .ok_or(AssembleError::MissingSection("shell_thickness_m"))?;
            if thickness <= 0.0 || !thickness.is_finite() {
                return Err(ElementError::InvalidProperty(
                    "shell thickness must be positive".into(),
                )
                .into());
            }
            let mut p6 = [[0.0_f64; 3]; 6];
            for (a, &p) in pts.iter().enumerate() {
                p6[a] = p;
            }
            let (_s, _v, area) = crate::element::tri6_curved_nodal_weights(p6);
            Ok(area * thickness)
        }
    }
}

/// Exact per-element-node body-force contributions assembly applies:
/// lumped equal split, `m_node = rho * V_elem / nodes.len()` per node
/// occurrence (repeated nodes count per occurrence), translational
/// gravity `m_node * g` plus centrifugal `m_node * (|w|^2 r - (w.r) w)`
/// with `r` from the origin at the node. Assembly scatters these into
/// `f_global`; preflight aggregates the same list with the other loads,
/// so a body force cancelled per node is seen by both. Non-finite
/// density/acceleration or an overflowing contribution is refused by
/// name instead of entering the load vector as inf/NaN.
pub(crate) fn body_force_contributions(
    mesh: &StructMesh,
    rho_kg_m3: f64,
    sections: &SectionConfig,
    gravity_mps2: Option<[f64; 3]>,
    centrifugal: Option<&CentrifugalLoad>,
) -> Result<Vec<(usize, [f64; 3])>, AssembleError> {
    if !rho_kg_m3.is_finite() || rho_kg_m3 <= 0.0 {
        return Err(AssembleError::InvalidLoad(format!(
            "material rho_kg_m3 must be finite and positive for body forces, got {rho_kg_m3}"
        )));
    }
    if let Some(g) = gravity_mps2 {
        if !g.iter().all(|v| v.is_finite()) {
            return Err(AssembleError::InvalidLoad(format!(
                "gravity_mps2 must be finite, got {g:?}"
            )));
        }
    }
    if let Some(cent) = centrifugal {
        if !cent
            .omega_rad_s
            .iter()
            .chain(cent.origin_m.iter())
            .all(|v| v.is_finite())
        {
            return Err(AssembleError::InvalidLoad(format!(
                "centrifugal omega_rad_s/origin_m must be finite, got {:?} about {:?}",
                cent.omega_rad_s, cent.origin_m
            )));
        }
    }
    let mut out = Vec::new();
    for elem in &mesh.elements {
        let volume = element_volume(mesh, elem, sections)?;
        let m_node = rho_kg_m3 * volume / (elem.nodes.len() as f64);
        for &nid in &elem.nodes {
            // Gravity and centrifugal stay separate entries so preflight
            // raw magnitudes count each kind before aggregation (they can
            // cancel each other), and assembly scatter order is unchanged.
            let mut push = |force: [f64; 3]| -> Result<(), AssembleError> {
                if !force.iter().all(|v| v.is_finite()) {
                    return Err(AssembleError::InvalidLoad(format!(
                        "body force on node {nid} (element {}) is not finite: {force:?}",
                        elem.id
                    )));
                }
                out.push((nid, force));
                Ok(())
            };
            if let Some(g) = gravity_mps2 {
                push([m_node * g[0], m_node * g[1], m_node * g[2]])?;
            }
            if let Some(cent) = centrifugal {
                let node = mesh.nodes[nid];
                let r = [
                    node[0] - cent.origin_m[0],
                    node[1] - cent.origin_m[1],
                    node[2] - cent.origin_m[2],
                ];
                let w = cent.omega_rad_s;
                // -omega x (omega x r) = (omega . r) omega - |omega|^2 r,
                // so the acceleration is |w|^2 r - (w.r) w.
                let w2 = w[0] * w[0] + w[1] * w[1] + w[2] * w[2];
                let wr = w[0] * r[0] + w[1] * r[1] + w[2] * r[2];
                push([
                    m_node * (w2 * r[0] - wr * w[0]),
                    m_node * (w2 * r[1] - wr * w[1]),
                    m_node * (w2 * r[2] - wr * w[2]),
                ])?;
            }
        }
    }
    Ok(out)
}

#[allow(clippy::too_many_arguments)]
pub fn assemble_static_system(
    mesh: &StructMesh,
    material: &MaterialRecord,
    sections: &SectionConfig,
    dirichlet: &[DirichletBc],
    constraint_presets: &[ConstraintPreset],
    point_loads: &[PointLoad],
    beam_loads: &[DistributedBeamLoad],
    face_pressures: &[FacePressureLoad],
    aero_field: Option<&AeroPressureField>,
    gravity_mps2: Option<[f64; 3]>,
    centrifugal: Option<&CentrifugalLoad>,
) -> Result<AssembledSystem, AssembleError> {
    let el = material.require_isotropic_elastic()?;
    let dof_per_node = mesh_dof_per_node(mesh);
    let n_dof = mesh.nodes.len() * dof_per_node;
    let mut k_global = vec![0.0_f64; n_dof * n_dof];
    let mut f_global = vec![0.0_f64; n_dof];

    {
        let mut sink = DenseSink {
            k_global: &mut k_global,
            n_dof,
        };
        assemble_element_stiffness(mesh, el, sections, dof_per_node, &mut sink)?;
    }

    // Point loads
    for load in point_loads {
        if load.node >= mesh.nodes.len() {
            return Err(AssembleError::NodeOutOfBounds(load.node));
        }
        if !load
            .force
            .iter()
            .chain(load.moment.iter())
            .all(|v| v.is_finite())
        {
            return Err(AssembleError::InvalidLoad(format!(
                "point load on node {} must be finite, got force {:?} moment {:?}",
                load.node, load.force, load.moment
            )));
        }
        // A moment on a translational (3-DOF) mesh has nowhere to go; dropping
        // it silently would report a solve of a different load case.
        if dof_per_node != 6 && load.moment.iter().any(|m| *m != 0.0) {
            return Err(AssembleError::InvalidLoad(format!(
                "point load on node {} carries moment {:?} but this mesh has {dof_per_node} \
                 DOFs per node (no rotational DOFs); use Beam2/Tri3 elements or drop the moment",
                load.node, load.moment
            )));
        }
        for d in 0..3 {
            f_global[load.node * dof_per_node + d] += load.force[d];
            if dof_per_node == 6 {
                f_global[load.node * dof_per_node + 3 + d] += load.moment[d];
            }
        }
    }

    // Distributed beam loads: consistent nodal loads for a uniform load.
    // In the local frame a uniform load q gives [qL/2, qL^2/12, qL/2, -qL^2/12]
    // on (uy, rz) and [qL/2, -qL^2/12, qL/2, qL^2/12] on (uz, ry) for the
    // bending planes, plus qL/2 on each axial node. The end moments matter:
    // lumping the load without them gives the wrong deflection on coarse
    // meshes (and zero mid-span deflection for a one-element simply supported
    // beam). The local vector is rotated back to global with the element frame.
    for bl in beam_loads {
        let elem = element_by_id(mesh, bl.element_id)?;
        if elem.kind != ElementKind::Beam2 {
            return Err(AssembleError::LoadOnWrongElement {
                element_id: bl.element_id,
                kind: elem.kind,
                expected: "Beam2",
            });
        }
        if !bl.force_per_m.iter().all(|f| f.is_finite()) {
            return Err(AssembleError::InvalidLoad(format!(
                "beam_loads force_per_m for element {} must be finite",
                bl.element_id
            )));
        }
        let sec = sections
            .beam_section
            .ok_or(AssembleError::MissingSection("beam_section"))?;
        let n0 = elem.nodes[0];
        let n1 = elem.nodes[1];
        let (_, len, frame) =
            beam2_stiffness_3d(mesh.nodes[n0], mesh.nodes[n1], el.e_pa, el.nu, sec)?;
        // Global -> local load components (frame rows are the local axes).
        let q = [0, 1, 2].map(|k| {
            frame[k][0] * bl.force_per_m[0]
                + frame[k][1] * bl.force_per_m[1]
                + frame[k][2] * bl.force_per_m[2]
        });
        let moment = q.map(|v| v * len * len / 12.0);
        let mut f_local = [0.0_f64; 12];
        // Axial
        f_local[0] = q[0] * len / 2.0;
        f_local[6] = q[0] * len / 2.0;
        // Local x-y bending (uy, rz)
        f_local[1] = q[1] * len / 2.0;
        f_local[7] = q[1] * len / 2.0;
        f_local[5] = moment[1];
        f_local[11] = -moment[1];
        // Local x-z bending (uz, ry); `ry` is positive from +z toward +x.
        f_local[2] = q[2] * len / 2.0;
        f_local[8] = q[2] * len / 2.0;
        f_local[4] = -moment[2];
        f_local[10] = moment[2];

        for (node_offset, node) in [(0_usize, n0), (6, n1)] {
            for blk in 0..2 {
                let off = node_offset + blk * 3;
                let f3 = [f_local[off], f_local[off + 1], f_local[off + 2]];
                for i in 0..3 {
                    let g = frame[0][i] * f3[0] + frame[1][i] * f3[1] + frame[2][i] * f3[2];
                    f_global[node * dof_per_node + blk * 3 + i] += g;
                }
            }
        }
    }

    // Face pressure loads on Tri3 shells. A pressure naming a non-Tri3
    // element used to be dropped silently by apply_tri3_pressure, so the
    // run completed with zero load and a zero-displacement "result".
    for fp in face_pressures {
        let elem = element_by_id(mesh, fp.element_id)?;
        if elem.kind != ElementKind::Tri3 {
            return Err(AssembleError::LoadOnWrongElement {
                element_id: fp.element_id,
                kind: elem.kind,
                expected: "Tri3",
            });
        }
        if !fp.pressure_pa.is_finite() {
            return Err(AssembleError::InvalidLoad(format!(
                "face_pressures pressure_pa for element {} must be finite, got {}",
                fp.element_id, fp.pressure_pa
            )));
        }
        apply_tri3_pressure(
            &mesh.nodes,
            elem,
            fp.pressure_pa,
            dof_per_node,
            &mut f_global,
        );
    }

    // One-way mapped aero pressure field onto Tri3 shells
    if let Some(aero) = aero_field {
        if aero.points.is_empty() {
            return Err(AssembleError::InvalidLoad(
                "aero_field is present but carries no points, so it would apply zero pressure \
                 to every shell; drop the field or supply its mapped pressures"
                    .to_string(),
            ));
        }
        if let Some(bad) = aero.points.iter().position(|pt| {
            !pt.pressure_pa.is_finite() || !pt.position_m.iter().all(|c| c.is_finite())
        }) {
            return Err(AssembleError::InvalidLoad(format!(
                "aero_field point {bad} is not finite (position {:?}, pressure {} Pa)",
                aero.points[bad].position_m, aero.points[bad].pressure_pa
            )));
        }
        let mut shells_seen = 0usize;
        for elem in &mesh.elements {
            if elem.kind == ElementKind::Tri3 {
                shells_seen += 1;
                let p0 = mesh.nodes[elem.nodes[0]];
                let p1 = mesh.nodes[elem.nodes[1]];
                let p2 = mesh.nodes[elem.nodes[2]];
                let c = [
                    (p0[0] + p1[0] + p2[0]) / 3.0,
                    (p0[1] + p1[1] + p2[1]) / 3.0,
                    (p0[2] + p1[2] + p2[2]) / 3.0,
                ];
                // The empty case is refused above, so a nearest point always
                // exists; `map_or` with an error would be dead code, but a
                // silent 0.0 here used to look like a real pressure.
                let nearest_p = aero
                    .points
                    .iter()
                    .min_by(|a, b| {
                        let da = (a.position_m[0] - c[0]).powi(2)
                            + (a.position_m[1] - c[1]).powi(2)
                            + (a.position_m[2] - c[2]).powi(2);
                        let db = (b.position_m[0] - c[0]).powi(2)
                            + (b.position_m[1] - c[1]).powi(2)
                            + (b.position_m[2] - c[2]).powi(2);
                        da.total_cmp(&db)
                    })
                    .ok_or_else(|| {
                        AssembleError::InvalidLoad(
                            "aero_field emptied between the guard and the shell loop".to_string(),
                        )
                    })?
                    .pressure_pa;
                apply_tri3_pressure(&mesh.nodes, elem, nearest_p, dof_per_node, &mut f_global);
            }
        }
        if shells_seen == 0 {
            return Err(AssembleError::InvalidLoad(format!(
                "aero_field maps onto Tri3 shell elements, but this mesh has no Tri3 elements \
                 ({} element(s) of other kinds); the pressure would be silently dropped",
                mesh.elements.len()
            )));
        }
    }

    // Body forces: gravity & centrifugal, via the one shared helper
    // preflight aggregates, so both see identical nodal contributions.
    if gravity_mps2.is_some() || centrifugal.is_some() {
        for (nid, force) in body_force_contributions(
            mesh,
            material.rho_kg_m3,
            sections,
            gravity_mps2,
            centrifugal,
        )? {
            for d in 0..3 {
                f_global[nid * dof_per_node + d] += force[d];
            }
        }
    }

    let mut all_bcs = dirichlet.to_vec();
    all_bcs.extend(expand_constraint_presets(constraint_presets, dof_per_node)?);

    for bc in &all_bcs {
        if bc.node >= mesh.nodes.len() {
            return Err(AssembleError::NodeOutOfBounds(bc.node));
        }
        if bc.dof >= dof_per_node {
            return Err(AssembleError::DofOutOfBounds(bc.dof, dof_per_node - 1));
        }
    }

    Ok(AssembledSystem {
        n_dof,
        dof_per_node,
        k_global,
        f_global,
        dirichlet: all_bcs,
    })
}

/// Destination for one element stiffness matrix `ke` and its global DOF
/// map. The dense assembler and the direct CSR assembler share the element
/// loop through this seam, so both scatter exactly the same `ke` values in
/// exactly the same element order (per-entry sums are bit-identical).
trait KeSink {
    fn scatter<const M: usize>(&mut self, map: &[usize; M], ke: &[[f64; M]; M]);
}

struct DenseSink<'a> {
    k_global: &'a mut [f64],
    n_dof: usize,
}

impl KeSink for DenseSink<'_> {
    fn scatter<const M: usize>(&mut self, map: &[usize; M], ke: &[[f64; M]; M]) {
        scatter_ke(self.k_global, self.n_dof, map, ke);
    }
}

struct CsrSink<'a> {
    row_ptr: &'a [usize],
    col_idx: &'a [usize],
    values: &'a mut [f64],
}

impl KeSink for CsrSink<'_> {
    fn scatter<const M: usize>(&mut self, map: &[usize; M], ke: &[[f64; M]; M]) {
        for i in 0..M {
            let row = map[i];
            let cols = &self.col_idx[self.row_ptr[row]..self.row_ptr[row + 1]];
            for j in 0..M {
                // The symbolic pattern is built from these same maps, so
                // every (row, col) pair has a slot; a miss is an internal
                // invariant break, not user input, and must not be dropped.
                let slot = cols
                    .binary_search(&map[j])
                    .expect("CSR symbolic pattern missing an element DOF pair");
                self.values[self.row_ptr[row] + slot] += ke[i][j];
            }
        }
    }
}

/// Global DOF map for one element: Beam2/Tri3 carry 6 DOFs per node, every
/// other supported kind carries the 3 translational DOFs, strided by the
/// mesh-wide `dof_per_node`. Returns the map and its live length (max
/// Tet10: 10 nodes x 3 = 30).
fn element_dof_map(elem: &ElementRecord, dof_per_node: usize) -> ([usize; 36], usize) {
    let local = match elem.kind {
        ElementKind::Beam2 | ElementKind::Tri3 | ElementKind::Quad4 | ElementKind::Tri6 => 6,
        _ => 3,
    };
    let mut map = [0_usize; 36];
    for (a, &nid) in elem.nodes.iter().enumerate() {
        for d in 0..local {
            map[a * local + d] = nid * dof_per_node + d;
        }
    }
    (map, elem.nodes.len() * local)
}

/// Node-count and node-index validation shared by both assemblers. The
/// dense loop used to index `mesh.nodes[nid]` / `elem.nodes[7]` directly,
/// so a malformed mesh panicked instead of refusing by name.
fn validate_element_nodes(mesh: &StructMesh, elem: &ElementRecord) -> Result<(), AssembleError> {
    let expected = elem.kind.expected_node_count();
    if elem.nodes.len() != expected {
        return Err(AssembleError::InvalidLoad(format!(
            "element {} ({:?}) has {} nodes, expected {expected}",
            elem.id,
            elem.kind,
            elem.nodes.len()
        )));
    }
    for &nid in &elem.nodes {
        if nid >= mesh.nodes.len() {
            return Err(AssembleError::NodeOutOfBounds(nid));
        }
    }
    Ok(())
}

/// Compute every element stiffness matrix and scatter it into `sink`, in
/// mesh element order. This is the one element loop behind both
/// [`assemble_static_system`] (dense) and [`assemble_csr_stiffness`].
fn assemble_element_stiffness<S: KeSink>(
    mesh: &StructMesh,
    el: IsotropicElastic,
    sections: &SectionConfig,
    dof_per_node: usize,
    sink: &mut S,
) -> Result<(), AssembleError> {
    for elem in mesh.elements.iter() {
        validate_element_nodes(mesh, elem)?;
        let (map, _) = element_dof_map(elem, dof_per_node);
        match elem.kind {
            ElementKind::Bar2 => {
                let area = sections
                    .bar_area_m2
                    .ok_or(AssembleError::MissingSection("bar_area_m2"))?;
                let (ke, _, _) = bar2_stiffness_3d(
                    mesh.nodes[elem.nodes[0]],
                    mesh.nodes[elem.nodes[1]],
                    el.e_pa,
                    area,
                )?;
                sink.scatter(map[..6].try_into().unwrap(), &ke);
            }
            ElementKind::Beam2 => {
                let sec = sections
                    .beam_section
                    .ok_or(AssembleError::MissingSection("beam_section"))?;
                let (ke, _, _) = beam2_stiffness_3d(
                    mesh.nodes[elem.nodes[0]],
                    mesh.nodes[elem.nodes[1]],
                    el.e_pa,
                    el.nu,
                    sec,
                )?;
                sink.scatter(map[..12].try_into().unwrap(), &ke);
            }
            ElementKind::Tri3 => {
                let t = sections
                    .shell_thickness_m
                    .ok_or(AssembleError::MissingSection("shell_thickness_m"))?;
                let (ke, _area) = tri3_shell_stiffness(
                    mesh.nodes[elem.nodes[0]],
                    mesh.nodes[elem.nodes[1]],
                    mesh.nodes[elem.nodes[2]],
                    el.e_pa,
                    el.nu,
                    t,
                )?;
                sink.scatter(map[..18].try_into().unwrap(), &ke);
            }
            ElementKind::Tet4 => {
                let pts = [
                    mesh.nodes[elem.nodes[0]],
                    mesh.nodes[elem.nodes[1]],
                    mesh.nodes[elem.nodes[2]],
                    mesh.nodes[elem.nodes[3]],
                ];
                let (ke, _b, _vol) =
                    tet4_stiffness_and_b(pts, el.e_pa, el.nu).map_err(|source| {
                        AssembleError::ElementGeometry {
                            element_id: elem.id,
                            kind: elem.kind,
                            source,
                        }
                    })?;
                sink.scatter(map[..12].try_into().unwrap(), &ke);
            }
            ElementKind::Tet10 => {
                let mut pts = [[0.0_f64; 3]; 10];
                for (a, &nid) in elem.nodes.iter().enumerate() {
                    pts[a] = mesh.nodes[nid];
                }
                let (ke, _vol) = tet10_stiffness_3d(pts, el.e_pa, el.nu).map_err(|source| {
                    AssembleError::ElementGeometry {
                        element_id: elem.id,
                        kind: elem.kind,
                        source,
                    }
                })?;
                sink.scatter(map[..30].try_into().unwrap(), &ke);
            }
            ElementKind::Hex8 => {
                let mut pts = [[0.0_f64; 3]; 8];
                for (a, &nid) in elem.nodes.iter().enumerate() {
                    pts[a] = mesh.nodes[nid];
                }
                let (ke, _vol) = hex8_stiffness_c3d8i(pts, el.e_pa, el.nu).map_err(|source| {
                    AssembleError::ElementGeometry {
                        element_id: elem.id,
                        kind: elem.kind,
                        source,
                    }
                })?;
                sink.scatter(map[..24].try_into().unwrap(), &ke);
            }
            ElementKind::Quad4 => {
                let t = sections
                    .shell_thickness_m
                    .ok_or(AssembleError::MissingSection("shell_thickness_m"))?;
                let mut pts = [[0.0_f64; 3]; 4];
                for (a, &nid) in elem.nodes.iter().enumerate() {
                    pts[a] = mesh.nodes[nid];
                }
                let (ke, _area) =
                    quad4_shell_stiffness_mitc4(pts, el.e_pa, el.nu, t).map_err(|source| {
                        AssembleError::ElementGeometry {
                            element_id: elem.id,
                            kind: elem.kind,
                            source,
                        }
                    })?;
                sink.scatter(map[..24].try_into().unwrap(), &ke);
            }
            ElementKind::Tri6 => {
                let t = sections
                    .shell_thickness_m
                    .ok_or(AssembleError::MissingSection("shell_thickness_m"))?;
                let mut pts = [[0.0_f64; 3]; 6];
                for (a, &nid) in elem.nodes.iter().enumerate() {
                    pts[a] = mesh.nodes[nid];
                }
                let (ke, _area) =
                    tri6_shell_stiffness(pts, el.e_pa, el.nu, t).map_err(|source| {
                        AssembleError::ElementGeometry {
                            element_id: elem.id,
                            kind: elem.kind,
                            source,
                        }
                    })?;
                sink.scatter(map[..36].try_into().unwrap(), &ke);
            }
        }
    }
    Ok(())
}

/// Assemble the global stiffness matrix directly into CSR, without ever
/// materialising the dense `n_dof x n_dof` matrix that
/// [`assemble_static_system`] builds (136 MB at 4131 DOF, 7.2 GB at
/// 30k DOF) and that [`CsrMatrix::from_dense`] then scans in O(n_dof^2).
///
/// Two passes over element connectivity: a symbolic pass builds the sorted
/// sparsity pattern from the element DOF maps, then the shared element
/// loop scatters each `ke` into its CSR slots (binary search per entry).
/// The pattern is structural: entries whose assembled value is exactly
/// zero are kept, unlike `from_dense`, which drops them. Values are
/// bit-identical to the dense `k_global` entry for entry, because both
/// paths add the same `ke` values in the same element order.
///
/// Memory is O(nnz + sum over elements of map_len^2) for the transient
/// adjacency lists; the result is O(nnz). Loads and BCs are not part of
/// this function: it returns stiffness only, for the CSR solvers in
/// [`crate::solve_opt`] (PCG/SSOR/ILU0, sparse direct).
pub fn assemble_csr_stiffness(
    mesh: &StructMesh,
    material: &MaterialRecord,
    sections: &SectionConfig,
) -> Result<CsrMatrix, AssembleError> {
    let el = material.require_isotropic_elastic()?;
    let dof_per_node = mesh_dof_per_node(mesh);
    let n_dof = mesh.nodes.len() * dof_per_node;

    // Symbolic pass: DOF adjacency from element maps.
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n_dof];
    for elem in &mesh.elements {
        validate_element_nodes(mesh, elem)?;

        let (map, m) = element_dof_map(elem, dof_per_node);
        for &gi in &map[..m] {
            adj[gi].extend_from_slice(&map[..m]);
        }
    }
    let mut row_ptr = Vec::with_capacity(n_dof + 1);
    let mut col_idx: Vec<usize> = Vec::new();
    row_ptr.push(0);
    for row in adj.iter_mut() {
        row.sort_unstable();
        row.dedup();
        col_idx.extend_from_slice(row);
        row_ptr.push(col_idx.len());
    }
    drop(adj);

    // Numeric pass: the shared element loop into CSR slots.
    let mut values = vec![0.0_f64; col_idx.len()];
    {
        let mut sink = CsrSink {
            row_ptr: &row_ptr,
            col_idx: &col_idx,
            values: &mut values,
        };
        assemble_element_stiffness(mesh, el, sections, dof_per_node, &mut sink)?;
    }

    Ok(CsrMatrix {
        n: n_dof,
        row_ptr,
        col_idx,
        values,
    })
}

fn apply_tri3_pressure(
    nodes: &[[f64; 3]],
    elem: &crate::mesh::ElementRecord,
    pressure_pa: f64,
    dof_per_node: usize,
    f_global: &mut [f64],
) {
    if elem.kind != ElementKind::Tri3 {
        return;
    }
    let p0 = nodes[elem.nodes[0]];
    let p1 = nodes[elem.nodes[1]];
    let p2 = nodes[elem.nodes[2]];
    let v01 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let v02 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let n = [
        v01[1] * v02[2] - v01[2] * v02[1],
        v01[2] * v02[0] - v01[0] * v02[2],
        v01[0] * v02[1] - v01[1] * v02[0],
    ];
    // 0.5 * n = area * unit_normal; split equally among 3 vertices
    for &nid in &elem.nodes {
        for d in 0..3 {
            f_global[nid * dof_per_node + d] += (pressure_pa * 0.5 * n[d]) / 3.0;
        }
    }
}

fn scatter_ke<const M: usize>(
    k_global: &mut [f64],
    n_dof: usize,
    map: &[usize; M],
    ke: &[[f64; M]; M],
) {
    for i in 0..M {
        let gi = map[i];
        for j in 0..M {
            k_global[gi * n_dof + map[j]] += ke[i][j];
        }
    }
}

/// Multi-material sparse solid assembly supporting both isotropic and full
/// 3D orthotropic `[[f64; 6]; 6]` constitutive matrices keyed by `element_set`
/// name (so steel bolts, aluminium brackets, and CFRP spars coexist in ONE
/// mesh without duplicate workarounds).
#[allow(clippy::too_many_arguments)]
pub fn assemble_multimaterial_solid_sparse(
    mesh: &StructMesh,
    element_set_d_matrices: &std::collections::BTreeMap<String, [[f64; 6]; 6]>,
    default_d_matrix: [[f64; 6]; 6],
    dirichlet: &[DirichletBc],
    point_loads: &[PointLoad],
) -> Result<SparseAssembledSystem, AssembleError> {
    let dof_per_node = 3_usize;
    let n_dof = mesh.nodes.len() * dof_per_node;
    let mut triplets = Vec::with_capacity(mesh.elements.len().saturating_mul(64));
    struct TripletSink<'a>(&'a mut Vec<(usize, usize, f64)>);
    impl KeSink for TripletSink<'_> {
        fn scatter<const M: usize>(&mut self, map: &[usize; M], ke: &[[f64; M]; M]) {
            for (i, &gi) in map.iter().enumerate() {
                for (j, &gj) in map.iter().enumerate() {
                    let v = ke[i][j];
                    if v != 0.0 {
                        self.0.push((gi, gj, v));
                    }
                }
            }
        }
    }
    let mut sink = TripletSink(&mut triplets);

    // Map each element id to its assigned constitutive matrix (first matching set wins).
    let mut elem_d = std::collections::BTreeMap::<usize, [[f64; 6]; 6]>::new();
    for (set_name, d_mat) in element_set_d_matrices {
        if let Some(ids) = mesh.element_sets.get(set_name) {
            for &eid in ids {
                elem_d.insert(eid, *d_mat);
            }
        }
    }

    for elem in &mesh.elements {
        let d = elem_d.get(&elem.id).copied().unwrap_or(default_d_matrix);
        match elem.kind {
            ElementKind::Hex8 => {
                let mut pts = [[0.0_f64; 3]; 8];
                for (a, &nid) in elem.nodes.iter().enumerate() {
                    pts[a] = mesh.nodes[nid];
                }
                let (ke, _vol) = crate::element::hex8_stiffness_c3d8i_with_d(pts, d).map_err(
                    |source| AssembleError::ElementGeometry {
                        element_id: elem.id,
                        kind: elem.kind,
                        source,
                    },
                )?;
                let mut map = [0_usize; 24];
                for (a, &nid) in elem.nodes.iter().enumerate() {
                    for k in 0..3 {
                        map[a * 3 + k] = nid * 3 + k;
                    }
                }
                sink.scatter(&map, &ke);
            }
            ElementKind::Tet10 => {
                let mut pts = [[0.0_f64; 3]; 10];
                for (a, &nid) in elem.nodes.iter().enumerate() {
                    pts[a] = mesh.nodes[nid];
                }
                let (ke, _vol) = crate::element::tet10_stiffness_3d_with_d(pts, d).map_err(
                    |source| AssembleError::ElementGeometry {
                        element_id: elem.id,
                        kind: elem.kind,
                        source,
                    },
                )?;
                let mut map = [0_usize; 30];
                for (a, &nid) in elem.nodes.iter().enumerate() {
                    for k in 0..3 {
                        map[a * 3 + k] = nid * 3 + k;
                    }
                }
                sink.scatter(&map, &ke);
            }
            other => return Err(AssembleError::UnsupportedElement(other)),
        }
    }

    let mut f_global = vec![0.0_f64; n_dof];
    for pl in point_loads {
        let base = pl.node * dof_per_node;
        if base + 2 >= n_dof {
            return Err(AssembleError::NodeOutOfBounds(pl.node));
        }
        f_global[base] += pl.force[0];
        f_global[base + 1] += pl.force[1];
        f_global[base + 2] += pl.force[2];
    }
    Ok(SparseAssembledSystem {
        n_dof,
        dof_per_node,
        triplets,
        f_global,
        dirichlet: dirichlet.to_vec(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    use crate::mesh::ElementRecord;
    use crate::solve::solve_linear_system;

    /// Global DOF offset of the tip node (node 1, six DOFs per node).
    const TIP: usize = 6;

    fn material() -> MaterialRecord {
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("materials");
        crate::material::load_material("Steel 4340", Some(&dir)).unwrap()
    }

    fn cantilever(beam_loads: Vec<DistributedBeamLoad>) -> Vec<f64> {
        let mesh = StructMesh {
            nodes: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Beam2,
                nodes: vec![0, 1],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let sec = BeamSection::rectangular(0.1, 0.1);
        let sections = SectionConfig {
            bar_area_m2: None,
            beam_section: Some(sec),
            shell_thickness_m: None,
        };
        let bcs: Vec<DirichletBc> = (0..6)
            .map(|dof| DirichletBc {
                node: 0,
                dof,
                value: 0.0,
            })
            .collect();
        let sys = assemble_static_system(
            &mesh,
            &material(),
            &sections,
            &bcs,
            &[],
            &[],
            &beam_loads,
            &[],
            None,
            None,
            None,
        )
        .unwrap();
        solve_linear_system(&sys).unwrap().displacements
    }
    /// A uniform transverse load with consistent nodal moments reproduces the
    /// closed-form cantilever tip deflection `q L^4 / (8 E I)` on a single
    /// element. Lumping the load (no end moments) does not.
    #[test]
    fn uniform_transverse_load_matches_the_cantilever_closed_form() {
        let q = -1000.0_f64;
        let disp = cantilever(vec![DistributedBeamLoad {
            element_id: 0,
            force_per_m: [0.0, q, 0.0],
        }]);
        let e_pa = material().require_isotropic_elastic().unwrap().e_pa;
        let sec = BeamSection::rectangular(0.1, 0.1);
        let expected = q / (8.0 * e_pa * sec.iz_m4);
        let got = disp[TIP + 1];
        assert!(
            (got - expected).abs() / expected.abs() < 1e-6,
            "tip uy = {got} vs {expected}"
        );
        // No axial motion from a purely transverse load.
        assert!(disp[TIP].abs() < 1e-15);
    }

    /// Same check in the x-z bending plane, which exercises the `ry` moment
    /// signs (the opposite sign convention to `rz`).
    #[test]
    fn uniform_z_load_matches_the_cantilever_closed_form() {
        let q = -1000.0_f64;
        let disp = cantilever(vec![DistributedBeamLoad {
            element_id: 0,
            force_per_m: [0.0, 0.0, q],
        }]);
        let e_pa = material().require_isotropic_elastic().unwrap().e_pa;
        let sec = BeamSection::rectangular(0.1, 0.1);
        let expected = q / (8.0 * e_pa * sec.iy_m4);
        let got = disp[TIP + 2];
        assert!(
            (got - expected).abs() / expected.abs() < 1e-6,
            "tip uz = {got} vs {expected}"
        );
        assert!(disp[TIP + 1].abs() < 1e-15);
    }

    /// A uniform axial load splits qL/2 per node and gives `q L^2 / (2 E A)`.
    #[test]
    fn uniform_axial_load_matches_the_bar_closed_form() {
        let q = 1000.0_f64;
        let disp = cantilever(vec![DistributedBeamLoad {
            element_id: 0,
            force_per_m: [q, 0.0, 0.0],
        }]);
        let e_pa = material().require_isotropic_elastic().unwrap().e_pa;
        let sec = BeamSection::rectangular(0.1, 0.1);
        let expected = q / (2.0 * e_pa * sec.area_m2);
        let got = disp[TIP];
        assert!(
            (got - expected).abs() / expected.abs() < 1e-6,
            "tip ux = {got} vs {expected}"
        );
        assert!(disp[TIP + 1].abs() < 1e-15);
    }

    /// PLAN_55 P3 analytical torsion benchmark: tip couple about the beam
    /// axis, theta = T L / (G J). J is hardcoded from the rectangular
    /// torsion formula for 0.05x0.10 (not read back from the section, so
    /// the J formula itself is pinned); root reaction couple must cancel.
    #[test]
    fn tip_torsion_matches_theta_equals_tl_over_gj() {
        let mesh = StructMesh {
            nodes: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Beam2,
                nodes: vec![0, 1],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let sections = SectionConfig {
            bar_area_m2: None,
            beam_section: Some(BeamSection::rectangular(0.05, 0.10)),
            shell_thickness_m: None,
        };
        let bcs: Vec<DirichletBc> = (0..6)
            .map(|dof| DirichletBc {
                node: 0,
                dof,
                value: 0.0,
            })
            .collect();
        let torque = 1000.0_f64;
        let loads = vec![PointLoad {
            node: 1,
            force: [0.0; 3],
            moment: [torque, 0.0, 0.0],
        }];
        let sys = assemble_static_system(
            &mesh,
            &material(),
            &sections,
            &bcs,
            &[],
            &loads,
            &[],
            &[],
            None,
            None,
            None,
        )
        .unwrap();
        let sol = solve_linear_system(&sys).unwrap();
        let el = material().require_isotropic_elastic().unwrap();
        let g_pa = el.e_pa / (2.0 * (1.0 + el.nu));
        let j_m4 = 2.8610e-6_f64;
        let expected = torque / (g_pa * j_m4);
        let got = sol.displacements[TIP + 3];
        assert!(
            (got - expected).abs() / expected < 1e-4,
            "tip twist {got:e} rad vs TL/(GJ) {expected:e}"
        );
        for d in [0, 1, 2, 4, 5] {
            assert!(sol.displacements[TIP + d].abs() < 1e-15, "dof {d}");
        }
        assert!(
            (sol.reactions[3] + torque).abs() < 1e-6,
            "root reaction couple {} vs -{torque}",
            sol.reactions[3]
        );
        for d in 0..3 {
            assert!(sol.reactions[d].abs() < 1e-9, "force reaction dof {d}");
        }
    }

    /// A uniform mapped aero pressure puts `p * A` on the shell, along the
    /// element normal, split equally between the three corners. This is the
    /// one-way CFD-to-structure coupling used for panel/VLM loads, so a
    /// missing factor of the area or a wrong normal would scale every aero
    /// load in the project.
    #[test]
    fn aero_pressure_maps_to_p_times_area_on_the_shell() {
        let p = 1200.0_f64;
        // A right triangle in the z = 0 plane with legs 0.4 and 0.3 (area 0.06).
        let mesh = StructMesh {
            nodes: vec![[0.0, 0.0, 0.0], [0.4, 0.0, 0.0], [0.0, 0.3, 0.0]],
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Tri3,
                nodes: vec![0, 1, 2],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let sec = SectionConfig {
            shell_thickness_m: Some(0.005),
            ..SectionConfig::default()
        };
        let bcs: Vec<DirichletBc> = (0..3)
            .map(|dof| DirichletBc {
                node: 0,
                dof,
                value: 0.0,
            })
            .collect();
        let aero = AeroPressureField {
            points: vec![
                AeroPressurePoint {
                    position_m: [0.1, 0.1, 0.0],
                    pressure_pa: p,
                },
                // A far-away point at a different pressure must not be chosen.
                AeroPressurePoint {
                    position_m: [50.0, 50.0, 50.0],
                    pressure_pa: -p,
                },
            ],
        };
        let sys = assemble_static_system(
            &mesh,
            &material(),
            &sec,
            &bcs,
            &[],
            &[],
            &[],
            &[],
            Some(&aero),
            None,
            None,
        )
        .expect("aero load assembles");
        let dof = sys.dof_per_node;
        let mut total = [0.0_f64; 3];
        for node in 0..3 {
            for (d, slot) in total.iter_mut().enumerate() {
                *slot += sys.f_global[node * dof + d];
            }
        }
        // Normal is +z, magnitude 0.4 * 0.3 = 0.12 (twice the area 0.06).
        assert!(
            (total[0]).abs() < 1e-12,
            "no in-plane force, got {}",
            total[0]
        );
        assert!(
            (total[1]).abs() < 1e-12,
            "no in-plane force, got {}",
            total[1]
        );
        let expected = p * 0.06;
        assert!(
            (total[2] - expected).abs() / expected < 1e-12,
            "shell force {} N vs p*A = {} N",
            total[2],
            expected
        );
        // Equal thirds, so no artificial moment about the centroid direction.
        for node in 0..3 {
            assert!((sys.f_global[node * dof + 2] - expected / 3.0).abs() < 1e-12);
        }
    }

    /// An aero field that cannot reach anything is refused rather than
    /// silently contributing no load: an empty point list, a non-finite
    /// sample, or a mesh with no shells.
    #[test]
    fn unusable_aero_fields_are_refused() {
        let tri_mesh = StructMesh {
            nodes: vec![[0.0; 3], [0.1, 0.0, 0.0], [0.0, 0.1, 0.0]],
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Tri3,
                nodes: vec![0, 1, 2],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let tet_mesh = StructMesh {
            nodes: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Tet4,
                nodes: vec![0, 1, 2, 3],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let bcs = vec![DirichletBc {
            node: 0,
            dof: 0,
            value: 0.0,
        }];
        let run = |mesh: &StructMesh, aero: &AeroPressureField| {
            assemble_static_system(
                mesh,
                &material(),
                &SectionConfig {
                    shell_thickness_m: Some(0.01),
                    ..SectionConfig::default()
                },
                &bcs,
                &[],
                &[],
                &[],
                &[],
                Some(aero),
                None,
                None,
            )
            .unwrap_err()
        };

        let empty = AeroPressureField { points: vec![] };
        let err = run(&tri_mesh, &empty);
        assert!(matches!(err, AssembleError::InvalidLoad(_)), "{err}");
        assert!(err.to_string().contains("no points"), "{err}");

        let nan = AeroPressureField {
            points: vec![AeroPressurePoint {
                position_m: [0.0; 3],
                pressure_pa: f64::NAN,
            }],
        };
        let err = run(&tri_mesh, &nan);
        assert!(err.to_string().contains("point 0"), "{err}");

        let ok_points = AeroPressureField {
            points: vec![AeroPressurePoint {
                position_m: [0.0; 3],
                pressure_pa: 10.0,
            }],
        };
        let err = run(&tet_mesh, &ok_points);
        assert!(err.to_string().contains("no Tri3"), "{err}");
        assert!(err.to_string().contains("silently dropped"), "{err}");
    }

    /// A distributed load on a non-beam element is an error, not a silent no-op.
    #[test]
    fn beam_load_on_a_solid_is_refused() {
        let mesh = StructMesh {
            nodes: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Tet4,
                nodes: vec![0, 1, 2, 3],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let bcs: Vec<DirichletBc> = (0..3)
            .map(|dof| DirichletBc {
                node: 0,
                dof,
                value: 0.0,
            })
            .collect();
        let err = assemble_static_system(
            &mesh,
            &material(),
            &SectionConfig::default(),
            &bcs,
            &[],
            &[],
            &[DistributedBeamLoad {
                element_id: 0,
                force_per_m: [0.0, -1.0, 0.0],
            }],
            &[],
            None,
            None,
            None,
        )
        .unwrap_err();
        assert!(matches!(err, AssembleError::LoadOnWrongElement { .. }));
    }

    /// Loads name elements by `id`, not by position: with ids offset by 100
    /// a beam load on id 101 must land on the second element, and the same
    /// scene with sequential ids must give the identical force vector.
    /// Position lookup failed the offset scene ("element index 101 out of
    /// bounds") and would have loaded the wrong element for shuffled ids.
    #[test]
    fn beam_load_resolves_element_by_id_not_position() {
        let build = |ids: [usize; 2]| {
            let mesh = StructMesh {
                nodes: vec![[0.0, 0.0, 0.0], [0.5, 0.0, 0.0], [1.0, 0.0, 0.0]],
                elements: vec![
                    ElementRecord {
                        id: ids[0],
                        kind: ElementKind::Beam2,
                        nodes: vec![0, 1],
                        physical_tag: None,
                    },
                    ElementRecord {
                        id: ids[1],
                        kind: ElementKind::Beam2,
                        nodes: vec![1, 2],
                        physical_tag: None,
                    },
                ],
                node_sets: Default::default(),
                element_sets: Default::default(),
            };
            let sections = SectionConfig {
                bar_area_m2: None,
                beam_section: Some(BeamSection::rectangular(0.05, 0.1)),
                shell_thickness_m: None,
            };
            assemble_static_system(
                &mesh,
                &material(),
                &sections,
                &[],
                &[ConstraintPreset::Fixed { nodes: vec![0] }],
                &[],
                &[DistributedBeamLoad {
                    element_id: ids[1],
                    force_per_m: [0.0, 0.0, -100.0],
                }],
                &[],
                None,
                None,
                None,
            )
            .unwrap()
            .f_global
        };
        let sequential = build([0, 1]);
        let offset = build([100, 101]);
        assert_eq!(sequential, offset);
        // Total applied z force: -100 N/m over the 0.5 m element.
        let fz: f64 = (0..3).map(|n| sequential[n * 6 + 2]).sum();
        assert!((fz + 50.0).abs() < 1e-9, "fz={fz}");
    }

    /// A face pressure on a non-Tri3 element and a moment on a
    /// translational mesh are errors, not silent drops.
    #[test]
    fn face_pressure_on_a_beam_and_moment_on_a_bar_are_refused() {
        let beam_mesh = StructMesh {
            nodes: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Beam2,
                nodes: vec![0, 1],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let sections = SectionConfig {
            bar_area_m2: None,
            beam_section: Some(BeamSection::rectangular(0.05, 0.1)),
            shell_thickness_m: None,
        };
        let err = assemble_static_system(
            &beam_mesh,
            &material(),
            &sections,
            &[],
            &[ConstraintPreset::Fixed { nodes: vec![0] }],
            &[],
            &[],
            &[FacePressureLoad {
                element_id: 0,
                pressure_pa: 1000.0,
            }],
            None,
            None,
            None,
        )
        .unwrap_err();
        assert!(
            matches!(err, AssembleError::LoadOnWrongElement { .. }),
            "{err}"
        );

        let bar_mesh = StructMesh {
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Bar2,
                nodes: vec![0, 1],
                physical_tag: None,
            }],
            ..beam_mesh
        };
        let err = assemble_static_system(
            &bar_mesh,
            &material(),
            &SectionConfig {
                bar_area_m2: Some(1.0e-4),
                ..Default::default()
            },
            &[],
            &[ConstraintPreset::Fixed { nodes: vec![0] }],
            &[PointLoad {
                node: 1,
                force: [0.0; 3],
                moment: [0.0, 0.0, 10.0],
            }],
            &[],
            &[],
            None,
            None,
            None,
        )
        .unwrap_err();
        assert!(matches!(err, AssembleError::InvalidLoad(_)), "{err}");
        assert!(err.to_string().contains("no rotational DOFs"), "{err}");
    }

    /// A symmetry axis above 2 names no translational DOF. It used to be
    /// clamped with `.min(2)`, silently constraining the z plane instead of
    /// the plane the scene named; it is now refused by name, both from
    /// `expand_constraint_presets` and through `assemble_static_system`,
    /// while the valid axes 0/1/2 expand exactly as before.
    #[test]
    fn symmetry_axis_above_two_is_refused_by_name_not_clamped() {
        for dof_per_node in [3, 6] {
            let err = expand_constraint_presets(
                &[ConstraintPreset::Symmetry {
                    nodes: vec![0],
                    axis: 3,
                }],
                dof_per_node,
            )
            .unwrap_err();
            assert!(
                matches!(err, AssembleError::BadSymmetryAxis { axis: 3 }),
                "{err}"
            );
            let msg = err.to_string();
            assert!(msg.contains("symmetry"), "{msg}");
            assert!(msg.contains("axis = 3"), "{msg}");
            assert!(msg.contains("0 (x), 1 (y) or 2 (z)"), "{msg}");
        }

        // Valid axes still work: translational DOF = axis on a 3-DOF mesh,
        // plus the two rotations about the in-plane axes on a 6-DOF mesh.
        for axis in 0..=2 {
            let bcs = expand_constraint_presets(
                &[ConstraintPreset::Symmetry {
                    nodes: vec![4, 5],
                    axis,
                }],
                3,
            )
            .unwrap();
            assert_eq!(
                bcs.iter().map(|bc| (bc.node, bc.dof)).collect::<Vec<_>>(),
                vec![(4, axis), (5, axis)]
            );
            assert!(bcs.iter().all(|bc| bc.value == 0.0));

            let bcs6 = expand_constraint_presets(
                &[ConstraintPreset::Symmetry {
                    nodes: vec![4],
                    axis,
                }],
                6,
            )
            .unwrap();
            let mut dofs: Vec<usize> = bcs6.iter().map(|bc| bc.dof).collect();
            dofs.sort_unstable();
            let mut expected = vec![axis];
            expected.extend((0..3).filter(|r| *r != axis).map(|r| 3 + r));
            expected.sort_unstable();
            assert_eq!(dofs, expected, "axis {axis} on a 6-DOF mesh");
        }

        // The refusal also propagates through assembly, so a scene carrying
        // axis 3 cannot reach the solver as a z-symmetry solve.
        let mesh = StructMesh {
            nodes: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Bar2,
                nodes: vec![0, 1],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let err = assemble_static_system(
            &mesh,
            &material(),
            &SectionConfig {
                bar_area_m2: Some(1.0e-4),
                ..Default::default()
            },
            &[],
            &[ConstraintPreset::Symmetry {
                nodes: vec![0],
                axis: 3,
            }],
            &[],
            &[],
            &[],
            None,
            None,
            None,
        )
        .unwrap_err();
        assert!(
            matches!(err, AssembleError::BadSymmetryAxis { axis: 3 }),
            "{err}"
        );
    }

    fn hex8_grid(nx: usize, ny: usize, nz: usize) -> StructMesh {
        let node = |i: usize, j: usize, k: usize| (k * (ny + 1) + j) * (nx + 1) + i;
        let mut nodes = Vec::new();
        for k in 0..=nz {
            for j in 0..=ny {
                for i in 0..=nx {
                    nodes.push([
                        i as f64 / nx as f64,
                        j as f64 / ny as f64,
                        k as f64 / nz as f64,
                    ]);
                }
            }
        }
        let mut elements = Vec::new();
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    elements.push(ElementRecord {
                        id: elements.len(),
                        kind: ElementKind::Hex8,
                        nodes: vec![
                            node(i, j, k),
                            node(i + 1, j, k),
                            node(i + 1, j + 1, k),
                            node(i, j + 1, k),
                            node(i, j, k + 1),
                            node(i + 1, j, k + 1),
                            node(i + 1, j + 1, k + 1),
                            node(i, j + 1, k + 1),
                        ],
                        physical_tag: None,
                    });
                }
            }
        }
        StructMesh {
            nodes,
            elements,
            node_sets: Default::default(),
            element_sets: Default::default(),
        }
    }

    /// Direct CSR assembly must reproduce the dense `k_global` entry for
    /// entry, bit for bit: both paths scatter the same element matrices in
    /// the same order, so any difference is a pattern or slot bug.
    #[test]
    fn csr_stiffness_matches_dense_bit_for_bit_on_hex8_grid() {
        let mesh = hex8_grid(8, 4, 4);
        let sections = SectionConfig::default();
        let dense = assemble_static_system(
            &mesh,
            &material(),
            &sections,
            &[],
            &[],
            &[],
            &[],
            &[],
            None,
            None,
            None,
        )
        .unwrap();
        let csr = assemble_csr_stiffness(&mesh, &material(), &sections).unwrap();
        assert_eq!(csr.n, dense.n_dof);
        // Pattern is sorted, deduplicated, and covers the diagonal.
        let mut recon = vec![0.0_f64; dense.n_dof * dense.n_dof];
        for i in 0..csr.n {
            let cols = &csr.col_idx[csr.row_ptr[i]..csr.row_ptr[i + 1]];
            assert!(cols.windows(2).all(|w| w[0] < w[1]), "row {i} not sorted");
            assert!(cols.contains(&i), "row {i} missing diagonal");
            for (slot, &j) in cols.iter().enumerate() {
                recon[i * dense.n_dof + j] = csr.values[csr.row_ptr[i] + slot];
            }
        }
        assert_eq!(recon, dense.k_global);
        // And it is actually sparse: well under the dense entry count.
        assert!(csr.nnz() * 4 < dense.n_dof * dense.n_dof);
    }

    /// Mixed 6-DOF mesh: Beam2 (6 DOF/node) beside Bar2 (translational
    /// only, strided by 6). The Bar2 rows must not gain rotational entries.
    #[test]
    fn csr_stiffness_matches_dense_on_mixed_beam_bar_mesh() {
        let mesh = StructMesh {
            nodes: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
            elements: vec![
                ElementRecord {
                    id: 0,
                    kind: ElementKind::Beam2,
                    nodes: vec![0, 1],
                    physical_tag: None,
                },
                ElementRecord {
                    id: 1,
                    kind: ElementKind::Bar2,
                    nodes: vec![1, 2],
                    physical_tag: None,
                },
            ],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let sections = SectionConfig {
            bar_area_m2: Some(1.0e-4),
            beam_section: Some(BeamSection::rectangular(0.1, 0.1)),
            shell_thickness_m: None,
        };
        let dense = assemble_static_system(
            &mesh,
            &material(),
            &sections,
            &[],
            &[],
            &[],
            &[],
            &[],
            None,
            None,
            None,
        )
        .unwrap();
        let csr = assemble_csr_stiffness(&mesh, &material(), &sections).unwrap();
        assert_eq!(csr.n, 18);
        let mut recon = vec![0.0_f64; 18 * 18];
        for i in 0..csr.n {
            for slot in csr.row_ptr[i]..csr.row_ptr[i + 1] {
                recon[i * 18 + csr.col_idx[slot]] = csr.values[slot];
            }
        }
        assert_eq!(recon, dense.k_global);
    }

    /// Malformed meshes refuse by name on both paths instead of panicking
    /// on an out-of-bounds index, and unsupported kinds refuse in CSR too.
    #[test]
    fn csr_and_dense_assembly_refuse_bad_meshes_by_name() {
        let sections = SectionConfig::default();
        let oob = StructMesh {
            nodes: vec![[0.0, 0.0, 0.0]],
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Tet4,
                nodes: vec![0, 0, 0, 9],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        assert!(matches!(
            assemble_csr_stiffness(&oob, &material(), &sections),
            Err(AssembleError::NodeOutOfBounds(9))
        ));
        assert!(matches!(
            assemble_static_system(
                &oob,
                &material(),
                &sections,
                &[],
                &[],
                &[],
                &[],
                &[],
                None,
                None,
                None,
            ),
            Err(AssembleError::NodeOutOfBounds(9))
        ));
        let quad = StructMesh {
            nodes: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Quad4,
                nodes: vec![0, 1, 2, 3],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        assert!(matches!(
            assemble_csr_stiffness(&quad, &material(), &sections),
            Err(AssembleError::MissingSection("shell_thickness_m"))
        ));
        let shell_sections = SectionConfig {
            shell_thickness_m: Some(0.01),
            ..sections
        };
        assert!(assemble_csr_stiffness(&quad, &material(), &shell_sections).is_ok());
    }

    #[test]
    fn multimaterial_steel_al_series_bar_matches_exact_axial_deflection() {
        use std::collections::BTreeMap;
        // Two 1 m^3 Hex8 cubes in series along X: [0,1] steel (E=200 GPa), [1,2] Al (E=70 GPa).
        // With nu=0, exact tip deflection under F=1 MN total tension is:
        //   u_tip = F * L / (E_steel * A) + F * L / (E_al * A).
        let e_steel = 200e9_f64;
        let e_al = 70e9_f64;
        let nodes = vec![
            [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
            [2.0, 0.0, 0.0], [2.0, 1.0, 0.0], [2.0, 0.0, 1.0], [2.0, 1.0, 1.0],
        ];
        let mut element_sets = std::collections::HashMap::new();
        element_sets.insert("steel".into(), vec![1]);
        element_sets.insert("al".into(), vec![2]);
        let mesh = StructMesh {
            nodes,
            elements: vec![
                ElementRecord {
                    id: 1,
                    kind: ElementKind::Hex8,
                    nodes: vec![0, 1, 2, 3, 4, 5, 6, 7],
                    physical_tag: Some("steel".into()),
                },
                ElementRecord {
                    id: 2,
                    kind: ElementKind::Hex8,
                    nodes: vec![1, 8, 9, 2, 5, 10, 11, 6],
                    physical_tag: Some("al".into()),
                },
            ],
            node_sets: Default::default(),
            element_sets,
        };
        let d_steel = crate::element::orthotropic_d_matrix_3d(
            e_steel, e_steel, e_steel, e_steel / 2.0, e_steel / 2.0, e_steel / 2.0, 0.0, 0.0, 0.0,
        )
        .unwrap();
        let d_al = crate::element::orthotropic_d_matrix_3d(
            e_al, e_al, e_al, e_al / 2.0, e_al / 2.0, e_al / 2.0, 0.0, 0.0, 0.0,
        )
        .unwrap();
        let mut map = BTreeMap::new();
        map.insert("steel".into(), d_steel);
        map.insert("al".into(), d_al);
        let mut bcs = Vec::new();
        for &n in &[0_usize, 3, 4, 7] {
            bcs.push(DirichletBc { node: n, dof: 0, value: 0.0 });
        }
        bcs.push(DirichletBc { node: 0, dof: 1, value: 0.0 });
        bcs.push(DirichletBc { node: 0, dof: 2, value: 0.0 });
        bcs.push(DirichletBc { node: 4, dof: 1, value: 0.0 });
        bcs.push(DirichletBc { node: 3, dof: 2, value: 0.0 });
        let f_total = 1.0e6_f64;
        let loads: Vec<PointLoad> = [8_usize, 9, 10, 11]
            .into_iter()
            .map(|node| PointLoad { node, force: [0.25 * f_total, 0.0, 0.0], moment: [0.0; 3] })
            .collect();
        let sys = assemble_multimaterial_solid_sparse(&mesh, &map, d_steel, &bcs, &loads).unwrap();
        let sol = crate::solve::solve_linear_system_sparse(&sys).unwrap();
        let u_mid = 0.25 * (sol.displacements[3] + sol.displacements[2 * 3] + sol.displacements[5 * 3] + sol.displacements[6 * 3]);
        let u_tip = 0.25 * (sol.displacements[8 * 3] + sol.displacements[9 * 3] + sol.displacements[10 * 3] + sol.displacements[11 * 3]);
        let exact_mid = f_total / e_steel;
        let exact_tip = f_total / e_steel + f_total / e_al;
        assert!(((u_mid - exact_mid) / exact_mid).abs() < 1e-10, "u_mid={u_mid} vs {exact_mid}");
        assert!(((u_tip - exact_tip) / exact_tip).abs() < 1e-10, "u_tip={u_tip} vs {exact_tip}");
    }
}
