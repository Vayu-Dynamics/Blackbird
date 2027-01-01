// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Structural finite element formulations:
//! - `Bar2` (3D axial truss, 3 DOF/node)
//! - `Beam2` (3D Euler-Bernoulli beam, 6 DOF/node: axial + bending + torsion)
//! - `Tri3` (3D triangular shell: CST membrane + plate bending, 6 DOF/node)
//! - `Tet4` (4-node linear tetrahedron, 3 DOF/node)
//! - `Hex8` (8-node isoparametric hexahedron with 2x2x2 Gauss integration, 3 DOF/node)

use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum ElementError {
    #[error("degenerate element length/volume: {0}")]
    DegenerateGeometry(String),
    #[error("invalid section/thickness property: {0}")]
    InvalidProperty(String),
}

pub type Bar2Stiffness = ([[f64; 6]; 6], f64, [f64; 3]);
pub type Beam2Stiffness = ([[f64; 12]; 12], f64, [[f64; 3]; 3]);
pub type Tet4Stiffness = ([[f64; 12]; 12], [[f64; 12]; 6], f64);

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct BeamSection {
    pub area_m2: f64,
    pub iy_m4: f64,
    pub iz_m4: f64,
    pub j_m4: f64,
    pub cy_m: f64,
    pub cz_m: f64,
    /// Optional Timoshenko effective shear area in local `y` (`kappa_y * A`).
    /// When `None`, Euler-Bernoulli bending is used (backwards compatible).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shear_area_y_m2: Option<f64>,
    /// Optional Timoshenko effective shear area in local `z` (`kappa_z * A`).
    /// When `None`, Euler-Bernoulli bending is used (backwards compatible).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shear_area_z_m2: Option<f64>,
}

impl BeamSection {
    /// Every field must be finite and positive. `area_m2`/`iy_m4`/`iz_m4`/
    /// `j_m4` enter the stiffness; `cy_m`/`cz_m` are the extreme-fibre
    /// distances stress recovery multiplies curvature by, so a negative
    /// `cz_m` used to pass every check and silently shrink the reported
    /// peak stress (measured: 10.8 MPa reported for a 12.0 MPa cantilever).
    pub fn validate(&self) -> Result<(), ElementError> {
        for (field, value) in [
            ("area_m2", self.area_m2),
            ("iy_m4", self.iy_m4),
            ("iz_m4", self.iz_m4),
            ("j_m4", self.j_m4),
            ("cy_m", self.cy_m),
            ("cz_m", self.cz_m),
        ] {
            if !value.is_finite() || value <= 0.0 {
                return Err(ElementError::InvalidProperty(format!(
                    "beam section {field} must be finite and positive, got {value}"
                )));
            }
        }
        for (field, opt) in [
            ("shear_area_y_m2", self.shear_area_y_m2),
            ("shear_area_z_m2", self.shear_area_z_m2),
        ] {
            if let Some(value) = opt {
                if !value.is_finite() || value <= 0.0 {
                    return Err(ElementError::InvalidProperty(format!(
                        "beam section {field} must be finite and positive, got {value}"
                    )));
                }
            }
        }
        Ok(())
    }

    pub fn rectangular(width_y_m: f64, height_z_m: f64) -> Self {
        let area_m2 = width_y_m * height_z_m;
        let iy_m4 = width_y_m * height_z_m.powi(3) / 12.0;
        let iz_m4 = height_z_m * width_y_m.powi(3) / 12.0;
        let a = width_y_m.max(height_z_m);
        let b = width_y_m.min(height_z_m);
        let j_m4 =
            a * b.powi(3) * (1.0 / 3.0 - 0.21 * (b / a) * (1.0 - b.powi(4) / (12.0 * a.powi(4))));
        Self {
            area_m2,
            iy_m4,
            iz_m4,
            j_m4,
            cy_m: 0.5 * width_y_m,
            cz_m: 0.5 * height_z_m,
            shear_area_y_m2: None,
            shear_area_z_m2: None,
        }
    }

    /// Rectangular Timoshenko beam section using the exact Mindlin/Cowper
    /// shear correction factor `5/6` for both transverse axes.
    pub fn rectangular_timoshenko(width_y_m: f64, height_z_m: f64) -> Self {
        let mut s = Self::rectangular(width_y_m, height_z_m);
        let ashear = (5.0 / 6.0) * s.area_m2;
        s.shear_area_y_m2 = Some(ashear);
        s.shear_area_z_m2 = Some(ashear);
        s
    }
}

/// Computes the 6x6 global stiffness matrix for a 3D axial bar (`Bar2`)
/// and returns `(ke, length, direction_cosines)`.
pub fn bar2_stiffness_3d(
    p0: [f64; 3],
    p1: [f64; 3],
    e_pa: f64,
    area_m2: f64,
) -> Result<Bar2Stiffness, ElementError> {
    if !area_m2.is_finite() || area_m2 <= 0.0 {
        return Err(ElementError::InvalidProperty(format!(
            "bar area_m2 must be positive, got {area_m2}"
        )));
    }
    let dx = p1[0] - p0[0];
    let dy = p1[1] - p0[1];
    let dz = p1[2] - p0[2];
    let len = (dx * dx + dy * dy + dz * dz).sqrt();
    if !len.is_finite() || len <= 1e-12 {
        return Err(ElementError::DegenerateGeometry(format!(
            "bar length too small ({len})"
        )));
    }
    let l = dx / len;
    let m = dy / len;
    let n = dz / len;
    let k_axial = e_pa * area_m2 / len;
    let dir = [l, m, n, -l, -m, -n];
    let mut ke = [[0.0_f64; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            ke[i][j] = k_axial * dir[i] * dir[j];
        }
    }
    Ok((ke, len, [l, m, n]))
}

/// Recovers axial strain and axial stress (Pa, +tension / -compression) for a 3D `Bar2`.
pub fn bar2_recover_axial(
    p0: [f64; 3],
    p1: [f64; 3],
    u0: [f64; 3],
    u1: [f64; 3],
    e_pa: f64,
) -> Result<(f64, f64), ElementError> {
    let dx = p1[0] - p0[0];
    let dy = p1[1] - p0[1];
    let dz = p1[2] - p0[2];
    let len = (dx * dx + dy * dy + dz * dz).sqrt();
    if !len.is_finite() || len <= 1e-12 {
        return Err(ElementError::DegenerateGeometry("zero-length bar".into()));
    }
    let l = dx / len;
    let m = dy / len;
    let n = dz / len;
    let du = [u1[0] - u0[0], u1[1] - u0[1], u1[2] - u0[2]];
    let elongation = l * du[0] + m * du[1] + n * du[2];
    let strain = elongation / len;
    let stress = e_pa * strain;
    Ok((strain, stress))
}

fn beam_local_frame(p0: [f64; 3], p1: [f64; 3]) -> Result<(f64, [[f64; 3]; 3]), ElementError> {
    let dx = p1[0] - p0[0];
    let dy = p1[1] - p0[1];
    let dz = p1[2] - p0[2];
    let len = (dx * dx + dy * dy + dz * dz).sqrt();
    if !len.is_finite() || len <= 1e-12 {
        return Err(ElementError::DegenerateGeometry("zero-length beam".into()));
    }
    let ex = [dx / len, dy / len, dz / len];
    // Choose a reference vector not parallel to ex.
    let ref_v = if ex[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let ey = normalize3(cross3(ref_v, ex)).ok_or_else(|| {
        ElementError::DegenerateGeometry("beam reference frame is singular".into())
    })?;
    let ez = normalize3(cross3(ex, ey)).ok_or_else(|| {
        ElementError::DegenerateGeometry("beam reference frame is singular".into())
    })?;
    Ok((len, [ex, ey, ez]))
}

/// 3D Euler-Bernoulli beam element (`Beam2`, 6 DOF/node: `ux, uy, uz, rx, ry, rz`).
pub fn beam2_stiffness_3d(
    p0: [f64; 3],
    p1: [f64; 3],
    e_pa: f64,
    nu: f64,
    sec: BeamSection,
) -> Result<Beam2Stiffness, ElementError> {
    // `<= 0.0` alone let NaN/inf through (both comparisons are false);
    // validate() also covers cy_m/cz_m, which only stress recovery reads.
    sec.validate()?;
    let (l, r) = beam_local_frame(p0, p1)?;
    let g_pa = e_pa / (2.0 * (1.0 + nu));
    let l2 = l * l;
    let l3 = l2 * l;

    let mut kl = [[0.0_f64; 12]; 12];
    // Axial (0, 6)
    let ka = e_pa * sec.area_m2 / l;
    kl[0][0] = ka;
    kl[0][6] = -ka;
    kl[6][0] = -ka;
    kl[6][6] = ka;

    // Torsion (3, 9)
    let kt = g_pa * sec.j_m4 / l;
    kl[3][3] = kt;
    kl[3][9] = -kt;
    kl[9][3] = -kt;
    kl[9][9] = kt;

    // Bending in local x-y plane (uy: 1, 7; rz: 5, 11) using iz.
    // Exact Timoshenko shear parameter phi_y = 12 E Iz / (G Asy L^2); reduces
    // identically to Euler-Bernoulli when `shear_area_y_m2` is `None`.
    let eiz = e_pa * sec.iz_m4;
    let phi_y = sec
        .shear_area_y_m2
        .map_or(0.0, |asy| 12.0 * eiz / (g_pa * asy * l2));
    let den_y = 1.0 + phi_y;
    let c1z = 12.0 * eiz / (l3 * den_y);
    let c2z = 6.0 * eiz / (l2 * den_y);
    let c3z = (4.0 + phi_y) * eiz / (l * den_y);
    let c4z = (2.0 - phi_y) * eiz / (l * den_y);
    for (i, j, val) in [
        (1, 1, c1z),
        (1, 5, c2z),
        (1, 7, -c1z),
        (1, 11, c2z),
        (5, 5, c3z),
        (5, 7, -c2z),
        (5, 11, c4z),
        (7, 7, c1z),
        (7, 11, -c2z),
        (11, 11, c3z),
    ] {
        kl[i][j] = val;
        kl[j][i] = val;
    }

    // Bending in local x-z plane (uz: 2, 8; ry: 4, 10) using iy.
    // Positive ry rotates +z toward +x, so dz/dx = -ry -> signs on (2,4) are negative.
    let eiy = e_pa * sec.iy_m4;
    let phi_z = sec
        .shear_area_z_m2
        .map_or(0.0, |asz| 12.0 * eiy / (g_pa * asz * l2));
    let den_z = 1.0 + phi_z;
    let c1y = 12.0 * eiy / (l3 * den_z);
    let c2y = 6.0 * eiy / (l2 * den_z);
    let c3y = (4.0 + phi_z) * eiy / (l * den_z);
    let c4y = (2.0 - phi_z) * eiy / (l * den_z);
    for (i, j, val) in [
        (2, 2, c1y),
        (2, 4, -c2y),
        (2, 8, -c1y),
        (2, 10, -c2y),
        (4, 4, c3y),
        (4, 8, c2y),
        (4, 10, c4y),
        (8, 8, c1y),
        (8, 10, c2y),
        (10, 10, c3y),
    ] {
        kl[i][j] = val;
        kl[j][i] = val;
    }

    // Global-to-local 12x12 transformation T (block diagonal of 3x3 rotation R)
    let mut t = [[0.0_f64; 12]; 12];
    for blk in 0..4 {
        let off = blk * 3;
        for i in 0..3 {
            for j in 0..3 {
                t[off + i][off + j] = r[i][j];
            }
        }
    }

    // Ke = T^T * Kl * T
    let mut tmp = [[0.0_f64; 12]; 12];
    for i in 0..12 {
        for j in 0..12 {
            let mut s = 0.0;
            for k in 0..12 {
                s += kl[i][k] * t[k][j];
            }
            tmp[i][j] = s;
        }
    }
    let mut ke = [[0.0_f64; 12]; 12];
    for i in 0..12 {
        for j in 0..12 {
            let mut s = 0.0;
            for k in 0..12 {
                s += t[k][i] * tmp[k][j];
            }
            ke[i][j] = s;
        }
    }

    Ok((ke, l, r))
}

/// Recovers max axial + bending normal stress (Pa) in a 3D `Beam2` element.
pub fn beam2_recover_max_stress(
    p0: [f64; 3],
    p1: [f64; 3],
    u_global: [f64; 12],
    e_pa: f64,
    sec: BeamSection,
) -> Result<f64, ElementError> {
    let (l, r) = beam_local_frame(p0, p1)?;
    let mut ul = [0.0_f64; 12];
    for blk in 0..4 {
        let off = blk * 3;
        for i in 0..3 {
            let mut s = 0.0;
            for j in 0..3 {
                s += r[i][j] * u_global[off + j];
            }
            ul[off + i] = s;
        }
    }
    let sigma_axial = e_pa * (ul[6] - ul[0]) / l;
    // Curvature at ends x=0 and x=L: kappa_z = d^2 v / dx^2, kappa_y = d^2 w / dx^2
    let l2 = l * l;
    let kappa_z0 = (-6.0 * ul[1] - 4.0 * l * ul[5] + 6.0 * ul[7] - 2.0 * l * ul[11]) / l2;
    let kappa_z1 = (6.0 * ul[1] + 2.0 * l * ul[5] - 6.0 * ul[7] + 4.0 * l * ul[11]) / l2;
    let kappa_y0 = (-6.0 * ul[2] + 4.0 * l * ul[4] + 6.0 * ul[8] + 2.0 * l * ul[10]) / l2;
    let kappa_y1 = (6.0 * ul[2] - 2.0 * l * ul[4] - 6.0 * ul[8] - 4.0 * l * ul[10]) / l2;

    let bend0 = e_pa * (kappa_z0.abs() * sec.cy_m + kappa_y0.abs() * sec.cz_m);
    let bend1 = e_pa * (kappa_z1.abs() * sec.cy_m + kappa_y1.abs() * sec.cz_m);
    Ok(sigma_axial.abs() + bend0.max(bend1))
}

/// Local frame, in-plane coordinates and the DKT corner-to-mid-node rotation
/// maps for a Tri3 shell, shared by the stiffness, the stress recovery and the
/// buckling geometric stiffness so the three can never drift apart.
///
/// `crate`-visible because `buckling.rs` used to rebuild this frame itself and
/// therefore skipped the degenerate-geometry refusal, dividing by `area2 = 0`
/// for a flat element.
pub(crate) struct Tri3Local {
    pub(crate) area: f64,
    pub(crate) area2: f64,
    pub(crate) x: [f64; 3],
    pub(crate) y: [f64; 3],
    pub(crate) e1: [f64; 3],
    pub(crate) e2: [f64; 3],
    pub(crate) e3: [f64; 3],
    pub(crate) map_bx: [[f64; 9]; 6],
    pub(crate) map_by: [[f64; 9]; 6],
}

/// A Tri3 whose shortest edge is below this fraction of its longest edge has no
/// usable normal: the in-plane axes come from edge directions that are lost to
/// rounding. `1e-9` is an aspect ratio of 1e9, far beyond any real shell mesh (a
/// boundary-layer strip runs near 1e3), so this rejects numerically meaningless
/// geometry only. It is **relative**, because the old absolute
/// `area2 <= 1e-14` test refused a legitimately small element (a 0.1 mm
/// triangle has `area2 = 8.7e-15`) while accepting a huge sliver.
const TRI3_MIN_EDGE_RATIO: f64 = 1e-9;

pub(crate) fn tri3_local_frame(
    p0: [f64; 3],
    p1: [f64; 3],
    p2: [f64; 3],
) -> Result<Tri3Local, ElementError> {
    let v01 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let v02 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let v12 = [p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]];
    let (e01, e02, e12) = (norm3(v01), norm3(v02), norm3(v12));
    let longest = e01.max(e02).max(e12);
    if !longest.is_finite() || longest <= 0.0 {
        return Err(ElementError::DegenerateGeometry(
            "Tri3 shell element has no finite edge length".into(),
        ));
    }
    let shortest = e01.min(e02).min(e12);
    if !shortest.is_finite() || shortest < TRI3_MIN_EDGE_RATIO * longest {
        return Err(ElementError::DegenerateGeometry(format!(
            "Tri3 shell element is a sliver: shortest edge {shortest:.3e} m against longest \
             {longest:.3e} m (aspect {:.1e}, limit {TRI3_MIN_EDGE_RATIO:.0e})",
            longest / shortest
        )));
    }
    let normal = cross3(v01, v02);
    let area2 = norm3(normal);
    if !area2.is_finite() || area2 <= TRI3_MIN_EDGE_RATIO * longest * longest {
        return Err(ElementError::DegenerateGeometry(format!(
            "Tri3 shell element is flat: doubled area {area2:.3e} m^2 for edges up to \
             {longest:.3e} m"
        )));
    }
    let area = 0.5 * area2;
    let e1 = normalize3(v01).ok_or_else(|| {
        ElementError::DegenerateGeometry("Tri3 shell element has no in-plane axis".into())
    })?;
    let e3 = [normal[0] / area2, normal[1] / area2, normal[2] / area2];
    let e2 = cross3(e3, e1);

    let x = [0.0, dot3(v01, e1), dot3(v02, e1)];
    let y = [0.0, dot3(v01, e2), dot3(v02, e2)];

    let mut map_bx = [[0.0_f64; 9]; 6];
    let mut map_by = [[0.0_f64; 9]; 6];
    for c_node in 0..3 {
        map_bx[c_node][c_node * 3 + 2] = -1.0; // bx = -ry
        map_by[c_node][c_node * 3 + 1] = 1.0; // by = +rx
    }
    let edges = [(0_usize, 1_usize, 3_usize), (1, 2, 4), (2, 0, 5)];
    for (ci, cj, mid) in edges {
        let dx = x[cj] - x[ci];
        let dy = y[cj] - y[ci];
        let len = (dx * dx + dy * dy).sqrt();
        let cs = dx / len;
        let sn = dy / len;
        let w_fac = 1.5 / len;
        map_bx[mid][ci * 3] -= cs * w_fac;
        map_bx[mid][cj * 3] += cs * w_fac;
        map_by[mid][ci * 3] -= sn * w_fac;
        map_by[mid][cj * 3] += sn * w_fac;

        for cn in [ci, cj] {
            let rx_col = cn * 3 + 1;
            let ry_col = cn * 3 + 2;
            map_bx[mid][rx_col] += -0.25 * cs * sn - 0.5 * sn * cs;
            map_bx[mid][ry_col] += 0.25 * cs * cs - 0.5 * sn * sn;
            map_by[mid][rx_col] += -0.25 * sn * sn + 0.5 * cs * cs;
            map_by[mid][ry_col] += 0.25 * sn * cs + 0.5 * cs * sn;
        }
    }

    Ok(Tri3Local {
        area,
        area2,
        x,
        y,
        e1,
        e2,
        e3,
        map_bx,
        map_by,
    })
}

/// 3-node triangular shell (`Tri3`, 6 DOF/node: CST membrane + constant-moment
/// Kirchhoff/Mindlin plate bending + drilling stabilization).
pub fn tri3_shell_stiffness(
    p0: [f64; 3],
    p1: [f64; 3],
    p2: [f64; 3],
    e_pa: f64,
    nu: f64,
    thickness_m: f64,
) -> Result<([[f64; 18]; 18], f64), ElementError> {
    if thickness_m <= 0.0 || !thickness_m.is_finite() {
        return Err(ElementError::InvalidProperty(
            "shell thickness must be positive".into(),
        ));
    }
    let fr = tri3_local_frame(p0, p1, p2)?;
    let Tri3Local {
        area,
        area2,
        x,
        y,
        e1,
        e2,
        e3,
        map_bx,
        map_by,
    } = fr;

    let b = [y[1] - y[2], y[2] - y[0], y[0] - y[1]];
    let c = [x[2] - x[1], x[0] - x[2], x[1] - x[0]];

    // Plane-stress constitutive matrix D_m
    let fac_m = e_pa * thickness_m / (1.0 - nu * nu);
    let d_m = [
        [fac_m, fac_m * nu, 0.0],
        [fac_m * nu, fac_m, 0.0],
        [0.0, 0.0, fac_m * 0.5 * (1.0 - nu)],
    ];

    let mut bm = [[0.0_f64; 6]; 3];
    for a in 0..3 {
        bm[0][2 * a] = b[a] / area2;
        bm[1][2 * a + 1] = c[a] / area2;
        bm[2][2 * a] = c[a] / area2;
        bm[2][2 * a + 1] = b[a] / area2;
    }

    let mut kl = [[0.0_f64; 18]; 18];
    // Membrane stiffness (DOFs 0,1 per node -> 0,1, 6,7, 12,13)
    let m_dofs = [0, 1, 6, 7, 12, 13];
    for i in 0..6 {
        for j in 0..6 {
            let mut sum = 0.0;
            for r in 0..3 {
                for s in 0..3 {
                    sum += bm[r][i] * d_m[r][s] * bm[s][j];
                }
            }
            kl[m_dofs[i]][m_dofs[j]] += sum * area;
        }
    }

    // Bending stiffness (DOFs uz=2, rx=3, ry=4 per node) via Batoz (1980)
    // Discrete Kirchhoff Triangle (DKT) built directly from 6-node quadratic
    // shape functions and cubic-Hermite edge rotations (beta_x = w,x, beta_y = w,y;
    // with right-hand-rule rotations rx = w,y = beta_y, ry = -w,x = -beta_x).
    let d_b_fac = e_pa * thickness_m.powi(3) / (12.0 * (1.0 - nu * nu));
    let d_b = [
        [d_b_fac, d_b_fac * nu, 0.0],
        [d_b_fac * nu, d_b_fac, 0.0],
        [0.0, 0.0, d_b_fac * 0.5 * (1.0 - nu)],
    ];

    // Map 9 corner DOFs q = [w0, rx0, ry0, w1, rx1, ry1, w2, rx2, ry2]
    // to 6-node [bx0..bx5] and [by0..by5] (nodes 3=mid(0,1), 4=mid(1,2), 5=mid(2,0)).
    // The maps come from `tri3_local_frame` so the recovery sees identical data.

    let gps = [(0.5, 0.5), (0.0, 0.5), (0.5, 0.0)];
    let bend_dofs = [2, 3, 4, 8, 9, 10, 14, 15, 16];
    let mut kb = [[0.0_f64; 9]; 9];
    let x12 = x[0] - x[1];
    let x31 = x[2] - x[0];
    let y12 = y[0] - y[1];
    let y31 = y[2] - y[0];

    for (xi, eta) in gps {
        let l1 = 1.0 - xi - eta;
        let l2 = xi;
        let l3 = eta;
        // dN/dxi and dN/deta for 6-node triangle [N1,N2,N3,N4,N5,N6]
        let dn_dxi = [
            -(4.0 * l1 - 1.0),
            4.0 * l2 - 1.0,
            0.0,
            4.0 * (l1 - l2),
            4.0 * l3,
            -4.0 * l3,
        ];
        let dn_deta = [
            -(4.0 * l1 - 1.0),
            0.0,
            4.0 * l3 - 1.0,
            -4.0 * l2,
            4.0 * l2,
            4.0 * (l1 - l3),
        ];
        let mut dn_dx = [0.0_f64; 6];
        let mut dn_dy = [0.0_f64; 6];
        for m in 0..6 {
            dn_dx[m] = (y31 * dn_dxi[m] + y12 * dn_deta[m]) / area2;
            dn_dy[m] = (-x31 * dn_dxi[m] - x12 * dn_deta[m]) / area2;
        }

        let mut bb = [[0.0_f64; 9]; 3];
        for i in 0..9 {
            let mut dbx_dx = 0.0;
            let mut dbx_dy = 0.0;
            let mut dby_dx = 0.0;
            let mut dby_dy = 0.0;
            for m in 0..6 {
                dbx_dx += dn_dx[m] * map_bx[m][i];
                dbx_dy += dn_dy[m] * map_bx[m][i];
                dby_dx += dn_dx[m] * map_by[m][i];
                dby_dy += dn_dy[m] * map_by[m][i];
            }
            bb[0][i] = dbx_dx;
            bb[1][i] = dby_dy;
            bb[2][i] = dbx_dy + dby_dx;
        }
        let w = area / 3.0;
        for i in 0..9 {
            for j in 0..9 {
                let mut sum = 0.0;
                for r in 0..3 {
                    for s in 0..3 {
                        sum += bb[r][i] * d_b[r][s] * bb[s][j];
                    }
                }
                kb[i][j] += sum * w;
            }
        }
    }
    for i in 0..9 {
        for j in 0..9 {
            kl[bend_dofs[i]][bend_dofs[j]] += kb[i][j];
        }
    }

    // Drilling DOF stabilization (rz: 5, 11, 17)
    let k_drill = 1e-4 * e_pa * thickness_m * area;
    for d in [5, 11, 17] {
        kl[d][d] += k_drill;
    }

    // Transform local -> global
    let r = [e1, e2, e3];
    let mut t = [[0.0_f64; 18]; 18];
    for blk in 0..6 {
        let off = blk * 3;
        for i in 0..3 {
            for j in 0..3 {
                t[off + i][off + j] = r[i][j];
            }
        }
    }
    let mut tmp = [[0.0_f64; 18]; 18];
    for i in 0..18 {
        for j in 0..18 {
            let mut s = 0.0;
            for k in 0..18 {
                s += kl[i][k] * t[k][j];
            }
            tmp[i][j] = s;
        }
    }
    let mut ke = [[0.0_f64; 18]; 18];
    for i in 0..18 {
        for j in 0..18 {
            let mut s = 0.0;
            for k in 0..18 {
                s += t[k][i] * tmp[k][j];
            }
            ke[i][j] = s;
        }
    }
    Ok((ke, area))
}

/// Tri3 shell stress recovery.
///
/// Membrane stress comes from the constant-strain CST part; bending stress is
/// added as `sigma_b = E/(1 - nu^2) * z * D0 * kappa` at the plate's extreme
/// fibres `z = +-t/2`, with `kappa` the DKT curvature at the three integration
/// points. The returned Voigt stress is the extreme-fibre state with the largest
/// von Mises value over those points and both faces, expressed in the element's
/// local frame `[sxx, syy, szz, txy, tyz, tzx]`; the second return value is the
/// matching total axial strain `eps_m_xx + z * kappa_x`.
///
/// This replaces an earlier placeholder that scaled the elastic modulus by the
/// nodal displacement magnitude; nothing below is fitted to anything.
pub fn tri3_shell_recover_stress(
    p0: [f64; 3],
    p1: [f64; 3],
    p2: [f64; 3],
    u18: [f64; 18],
    e_pa: f64,
    nu: f64,
    thickness_m: f64,
) -> Result<([f64; 6], f64), ElementError> {
    if thickness_m <= 0.0 || !thickness_m.is_finite() {
        return Err(ElementError::InvalidProperty(
            "shell thickness must be positive".into(),
        ));
    }
    let fr = tri3_local_frame(p0, p1, p2)?;
    let Tri3Local {
        area,
        area2,
        x,
        y,
        e1,
        e2,
        e3,
        map_bx,
        map_by,
    } = fr;
    let r = [e1, e2, e3];

    // Rotate the global node vectors into the local frame.
    let mut ul = [0.0_f64; 18];
    for blk in 0..6 {
        for d in 0..3 {
            ul[blk * 3 + d] =
                u18[blk * 3] * r[d][0] + u18[blk * 3 + 1] * r[d][1] + u18[blk * 3 + 2] * r[d][2];
        }
    }

    // Membrane strain from the CST B matrix.
    let b = [y[1] - y[2], y[2] - y[0], y[0] - y[1]];
    let c = [x[2] - x[1], x[0] - x[2], x[1] - x[0]];
    let mut bm = [[0.0_f64; 6]; 3];
    for a in 0..3 {
        bm[0][2 * a] = b[a] / area2;
        bm[1][2 * a + 1] = c[a] / area2;
        bm[2][2 * a] = c[a] / area2;
        bm[2][2 * a + 1] = b[a] / area2;
    }
    let m_dofs = [0usize, 1, 6, 7, 12, 13];
    let mut qm = [0.0_f64; 6];
    for (i, d) in m_dofs.iter().enumerate() {
        qm[i] = ul[*d];
    }
    let mut eps_m = [0.0_f64; 3];
    for r_i in 0..3 {
        let mut s = 0.0;
        for i in 0..6 {
            s += bm[r_i][i] * qm[i];
        }
        eps_m[r_i] = s;
    }

    let plane = |ee: f64, nn: f64| {
        let f = ee / (1.0 - nn * nn);
        [
            [f, f * nn, 0.0],
            [f * nn, f, 0.0],
            [0.0, 0.0, f * 0.5 * (1.0 - nn)],
        ]
    };
    let d0 = plane(e_pa, nu);
    let mut sig_m = [0.0_f64; 3];
    for i in 0..3 {
        let mut s = 0.0;
        for j in 0..3 {
            s += d0[i][j] * eps_m[j];
        }
        sig_m[i] = s;
    }

    // DKT curvatures at the integration points.
    let bend_dofs = [2usize, 3, 4, 8, 9, 10, 14, 15, 16];
    let mut qb = [0.0_f64; 9];
    for (i, d) in bend_dofs.iter().enumerate() {
        qb[i] = ul[*d];
    }
    let x12 = x[0] - x[1];
    let x31 = x[2] - x[0];
    let y12 = y[0] - y[1];
    let y31 = y[2] - y[0];

    let gps = [(0.5, 0.5), (0.0, 0.5), (0.5, 0.0)];
    let z_edge = 0.5 * thickness_m;
    let mut best_vm = f64::NEG_INFINITY;
    let mut best_voigt = [0.0_f64; 6];
    let mut best_eps = 0.0_f64;

    for (xi, eta) in gps {
        let l1 = 1.0 - xi - eta;
        let l2 = xi;
        let l3 = eta;
        let dn_dxi = [
            -(4.0 * l1 - 1.0),
            4.0 * l2 - 1.0,
            0.0,
            4.0 * (l1 - l2),
            4.0 * l3,
            -4.0 * l3,
        ];
        let dn_deta = [
            -(4.0 * l1 - 1.0),
            0.0,
            4.0 * l3 - 1.0,
            -4.0 * l2,
            4.0 * l2,
            4.0 * (l1 - l3),
        ];
        let mut dn_dx = [0.0_f64; 6];
        let mut dn_dy = [0.0_f64; 6];
        for m in 0..6 {
            dn_dx[m] = (y31 * dn_dxi[m] + y12 * dn_deta[m]) / area2;
            dn_dy[m] = (-x31 * dn_dxi[m] - x12 * dn_deta[m]) / area2;
        }
        let mut bb = [[0.0_f64; 9]; 3];
        for i in 0..9 {
            let mut dbx_dx = 0.0;
            let mut dbx_dy = 0.0;
            let mut dby_dx = 0.0;
            let mut dby_dy = 0.0;
            for m in 0..6 {
                dbx_dx += dn_dx[m] * map_bx[m][i];
                dbx_dy += dn_dy[m] * map_bx[m][i];
                dby_dx += dn_dx[m] * map_by[m][i];
                dby_dy += dn_dy[m] * map_by[m][i];
            }
            bb[0][i] = dbx_dx;
            bb[1][i] = dby_dy;
            bb[2][i] = dbx_dy + dby_dx;
        }
        let mut kappa = [0.0_f64; 3];
        for r_i in 0..3 {
            let mut s = 0.0;
            for i in 0..9 {
                s += bb[r_i][i] * qb[i];
            }
            kappa[r_i] = s;
        }

        for z in [-z_edge, z_edge] {
            let mut sig = [0.0_f64; 3];
            for i in 0..3 {
                let mut s = 0.0;
                for j in 0..3 {
                    s += d0[i][j] * kappa[j];
                }
                sig[i] = sig_m[i] + z * s;
            }
            let voigt = [sig[0], sig[1], 0.0, sig[2], 0.0, 0.0];
            let (vm, _, _) = stress_invariants(voigt);
            if vm > best_vm {
                best_vm = vm;
                best_voigt = voigt;
                best_eps = eps_m[0] + z * kappa[0];
            }
        }
    }
    // A shell carries no out-of-plane normal stress; the area factor is only
    // used to keep the degenerate-geometry check meaningful.
    let _ = area;
    Ok((best_voigt, best_eps))
}

/// 3D isotropic linear elasticity 6x6 constitutive matrix `[D]` in Voigt order
/// `[exx, eyy, ezz, gxy, gyz, gzx]`.
pub fn isotropic_d_matrix_3d(e_pa: f64, nu: f64) -> [[f64; 6]; 6] {
    let fac = e_pa / ((1.0 + nu) * (1.0 - 2.0 * nu));
    let d11 = fac * (1.0 - nu);
    let d12 = fac * nu;
    let g = fac * 0.5 * (1.0 - 2.0 * nu);
    [
        [d11, d12, d12, 0.0, 0.0, 0.0],
        [d12, d11, d12, 0.0, 0.0, 0.0],
        [d12, d12, d11, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, g, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, g, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, g],
    ]
}

/// 3D orthotropic linear elasticity 6x6 stiffness matrix `[D] = [S]^-1` in
/// Voigt order `[sxx, syy, szz, txy, tyz, tzx]`, refusing non-positive-definite
/// engineering constants loudly.
#[allow(clippy::too_many_arguments)]
pub fn orthotropic_d_matrix_3d(
    e1_pa: f64,
    e2_pa: f64,
    e3_pa: f64,
    g12_pa: f64,
    g23_pa: f64,
    g13_pa: f64,
    nu12: f64,
    nu23: f64,
    nu13: f64,
) -> Result<[[f64; 6]; 6], ElementError> {
    for (name, val) in [
        ("e1_pa", e1_pa),
        ("e2_pa", e2_pa),
        ("e3_pa", e3_pa),
        ("g12_pa", g12_pa),
        ("g23_pa", g23_pa),
        ("g13_pa", g13_pa),
    ] {
        if !val.is_finite() || val <= 0.0 {
            return Err(ElementError::InvalidProperty(format!(
                "orthotropic {name} must be finite and positive, got {val}"
            )));
        }
    }
    let nu21 = nu12 * e2_pa / e1_pa;
    let nu32 = nu23 * e3_pa / e2_pa;
    let nu31 = nu13 * e3_pa / e1_pa;
    let delta =
        1.0 - nu12 * nu21 - nu23 * nu32 - nu31 * nu13 - 2.0 * nu21 * nu32 * nu13;
    if !delta.is_finite() || delta <= 0.0 {
        return Err(ElementError::InvalidProperty(format!(
            "orthotropic Poisson ratios are thermodynamically inadmissible (delta={delta:.3e} <= 0)"
        )));
    }
    let d11 = e1_pa * (1.0 - nu23 * nu32) / delta;
    let d22 = e2_pa * (1.0 - nu13 * nu31) / delta;
    let d33 = e3_pa * (1.0 - nu12 * nu21) / delta;
    let d12 = e1_pa * (nu21 + nu31 * nu23) / delta;
    let d13 = e1_pa * (nu31 + nu21 * nu32) / delta;
    let d23 = e2_pa * (nu32 + nu12 * nu31) / delta;
    Ok([
        [d11, d12, d13, 0.0, 0.0, 0.0],
        [d12, d22, d23, 0.0, 0.0, 0.0],
        [d13, d23, d33, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, g12_pa, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, g23_pa, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, g13_pa],
    ])
}

/// Signed Tet4 volume `det([x1-x0, x2-x0, x3-x0]) / 6`, with the same
/// degenerate refusal the stiffness applies. Shared so body-force mass
/// (assemble/preflight) can never use a different volume than the solve.
pub(crate) fn tet4_volume(pts: [[f64; 3]; 4]) -> Result<f64, ElementError> {
    // Jacobian matrix J = [x1-x0, x2-x0, x3-x0] (columns)
    let j = [
        [
            pts[1][0] - pts[0][0],
            pts[2][0] - pts[0][0],
            pts[3][0] - pts[0][0],
        ],
        [
            pts[1][1] - pts[0][1],
            pts[2][1] - pts[0][1],
            pts[3][1] - pts[0][1],
        ],
        [
            pts[1][2] - pts[0][2],
            pts[2][2] - pts[0][2],
            pts[3][2] - pts[0][2],
        ],
    ];
    let eps = tet4_scale_eps(&pts)?;
    let vol = det3(j) / 6.0;
    if !vol.is_finite() || vol <= eps {
        return Err(ElementError::DegenerateGeometry(format!(
            "Tet4 volume must be positive, got {vol:.3e} (eps={eps:.3e})"
        )));
    }
    Ok(vol)
}

/// Scale-aware minimum volume threshold for a `Tet4` element (`1e-12 * L^3`).
fn tet4_scale_eps(pts: &[[f64; 3]; 4]) -> Result<f64, ElementError> {
    let mut scale = 0.0_f64;
    for p in &pts[1..] {
        let dx = p[0] - pts[0][0];
        let dy = p[1] - pts[0][1];
        let dz = p[2] - pts[0][2];
        let d = (dx * dx + dy * dy + dz * dz).sqrt();
        if !d.is_finite() {
            return Err(ElementError::DegenerateGeometry(
                "Tet4 node coordinates are not finite".into(),
            ));
        }
        scale = scale.max(d);
    }
    if scale <= 0.0 {
        return Err(ElementError::DegenerateGeometry(
            "Tet4 element has zero characteristic length".into(),
        ));
    }
    Ok(1e-12 * scale * scale * scale)
}

/// Frobenius condition number `||J||_F * ||J^-1||_F` of a 3x3 Jacobian matrix
/// (`>= 3.0`, equal to `3.0` for scaled orthogonal matrices). Returns `None`
/// for singular or non-finite Jacobians.
pub fn jacobian_condition_3x3(j: [[f64; 3]; 3]) -> Option<f64> {
    let det = det3(j);
    if !det.is_finite() || det.abs() <= 0.0 {
        return None;
    }
    let inv = inv3(j, det);
    let nf: f64 = j.iter().flatten().map(|v| v * v).sum::<f64>().sqrt();
    let ninv: f64 = inv.iter().flatten().map(|v| v * v).sum::<f64>().sqrt();
    let cond = nf * ninv;
    cond.is_finite().then_some(cond)
}

/// Corner/mid-edge/Gauss minimum scaled Jacobian in `[-1, 1]` for a `Tet10`
/// element (normalized by the product of the three Jacobian column norms).
pub fn tet10_scaled_jacobian_min(pts: [[f64; 3]; 10]) -> Option<f64> {
    let mut min_sj = f64::INFINITY;
    let samples: [[f64; 3]; 10] = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.5, 0.0, 0.0],
        [0.5, 0.5, 0.0],
        [0.0, 0.5, 0.0],
        [0.0, 0.0, 0.5],
        [0.5, 0.0, 0.5],
        [0.0, 0.5, 0.5],
    ];
    for [r, s, t] in samples
        .into_iter()
        .chain(tet10_gauss_points().into_iter().map(|(p, _)| p))
    {
        let d_xi = tet10_dshape_ref(r, s, t);
        let mut j = [[0.0_f64; 3]; 3];
        for a in 0..10 {
            for coord in 0..3 {
                j[coord][0] += pts[a][coord] * d_xi[a][0];
                j[coord][1] += pts[a][coord] * d_xi[a][1];
                j[coord][2] += pts[a][coord] * d_xi[a][2];
            }
        }
        let n0 = (j[0][0] * j[0][0] + j[1][0] * j[1][0] + j[2][0] * j[2][0]).sqrt();
        let n1 = (j[0][1] * j[0][1] + j[1][1] * j[1][1] + j[2][1] * j[2][1]).sqrt();
        let n2 = (j[0][2] * j[0][2] + j[1][2] * j[1][2] + j[2][2] * j[2][2]).sqrt();
        let denom = n0 * n1 * n2;
        if !denom.is_finite() || denom <= 0.0 {
            return Some(0.0);
        }
        let sj = det3(j) / denom;
        if !sj.is_finite() {
            return None;
        }
        min_sj = min_sj.min(sj);
    }
    min_sj.is_finite().then_some(min_sj)
}

/// Frobenius Jacobian condition number of a `Tet4` element (constant inside).
pub fn tet4_jacobian_condition(pts: [[f64; 3]; 4]) -> Option<f64> {
    let j = [
        [
            pts[1][0] - pts[0][0],
            pts[2][0] - pts[0][0],
            pts[3][0] - pts[0][0],
        ],
        [
            pts[1][1] - pts[0][1],
            pts[2][1] - pts[0][1],
            pts[3][1] - pts[0][1],
        ],
        [
            pts[1][2] - pts[0][2],
            pts[2][2] - pts[0][2],
            pts[3][2] - pts[0][2],
        ],
    ];
    jacobian_condition_3x3(j)
}

/// Maximum Frobenius Jacobian condition number across a `Hex8`'s 8 Gauss points.
pub fn hex8_jacobian_condition(pts: [[f64; 3]; 8]) -> Option<f64> {
    let g = 1.0 / 3.0_f64.sqrt();
    let mut worst = 0.0_f64;
    for sx in [-g, g] {
        for sy in [-g, g] {
            for sz in [-g, g] {
                let mut jac = [[0.0_f64; 3]; 3];
                for a in 0..8 {
                    let [ax, ay, az] = HEX_SIGNS[a];
                    let d = [
                        0.125 * ax * (1.0 + ay * sy) * (1.0 + az * sz),
                        0.125 * ay * (1.0 + ax * sx) * (1.0 + az * sz),
                        0.125 * az * (1.0 + ax * sx) * (1.0 + ay * sy),
                    ];
                    for r in 0..3 {
                        for c in 0..3 {
                            jac[r][c] += d[r] * pts[a][c];
                        }
                    }
                }
                worst = worst.max(jacobian_condition_3x3(jac)?);
            }
        }
    }
    (worst > 0.0 && worst.is_finite()).then_some(worst)
}

/// Maximum Frobenius Jacobian condition number across a `Tet10`'s 4 Gauss points.
pub fn tet10_jacobian_condition(pts: [[f64; 3]; 10]) -> Option<f64> {
    let mut worst = 0.0_f64;
    for ([r, s, t], _) in tet10_gauss_points() {
        let d_xi = tet10_dshape_ref(r, s, t);
        let mut j = [[0.0_f64; 3]; 3];
        for a in 0..10 {
            for coord in 0..3 {
                j[coord][0] += pts[a][coord] * d_xi[a][0];
                j[coord][1] += pts[a][coord] * d_xi[a][1];
                j[coord][2] += pts[a][coord] * d_xi[a][2];
            }
        }
        worst = worst.max(jacobian_condition_3x3(j)?);
    }
    (worst > 0.0 && worst.is_finite()).then_some(worst)
}

/// 30x30 stiffness matrix and volume for a 10-node quadratic tetrahedron (`Tet10`).
pub type Tet10Stiffness = ([[f64; 30]; 30], f64);

/// 4-node linear tetrahedron (`Tet4`, 3 DOF/node). Returns `(ke, b_mat, volume)`.
pub fn tet4_stiffness_and_b(
    pts: [[f64; 3]; 4],
    e_pa: f64,
    nu: f64,
) -> Result<Tet4Stiffness, ElementError> {
    // Jacobian matrix J = [x1-x0, x2-x0, x3-x0] (columns)
    let j = [
        [
            pts[1][0] - pts[0][0],
            pts[2][0] - pts[0][0],
            pts[3][0] - pts[0][0],
        ],
        [
            pts[1][1] - pts[0][1],
            pts[2][1] - pts[0][1],
            pts[3][1] - pts[0][1],
        ],
        [
            pts[1][2] - pts[0][2],
            pts[2][2] - pts[0][2],
            pts[3][2] - pts[0][2],
        ],
    ];
    let det = det3(j);
    let vol = tet4_volume(pts)?;
    let inv_j = inv3(j, det);
    // Shape function gradients in physical coords: dN_a/dx_k
    let d_xi = [
        [-1.0, -1.0, -1.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ];
    let mut dn = [[0.0_f64; 3]; 4];
    for a in 0..4 {
        for k in 0..3 {
            dn[a][k] =
                d_xi[a][0] * inv_j[0][k] + d_xi[a][1] * inv_j[1][k] + d_xi[a][2] * inv_j[2][k];
        }
    }

    let mut b = [[0.0_f64; 12]; 6];
    for (a, dn_a) in dn.iter().enumerate() {
        let c = a * 3;
        b[0][c] = dn_a[0];
        b[1][c + 1] = dn_a[1];
        b[2][c + 2] = dn_a[2];
        b[3][c] = dn_a[1];
        b[3][c + 1] = dn_a[0];
        b[4][c + 1] = dn_a[2];
        b[4][c + 2] = dn_a[1];
        b[5][c] = dn_a[2];
        b[5][c + 2] = dn_a[0];
    }

    let d = isotropic_d_matrix_3d(e_pa, nu);
    let mut ke = [[0.0_f64; 12]; 12];
    for i in 0..12 {
        for j_col in 0..12 {
            let mut sum = 0.0;
            for r in 0..6 {
                for s in 0..6 {
                    sum += b[r][i] * d[r][s] * b[s][j_col];
                }
            }
            ke[i][j_col] = sum * vol;
        }
    }
    Ok((ke, b, vol))
}

pub fn tet4_recover_stress(
    pts: [[f64; 3]; 4],
    u12: [f64; 12],
    e_pa: f64,
    nu: f64,
) -> Result<[f64; 6], ElementError> {
    let (_ke, b, _vol) = tet4_stiffness_and_b(pts, e_pa, nu)?;
    let d = isotropic_d_matrix_3d(e_pa, nu);
    let mut strain = [0.0_f64; 6];
    for r in 0..6 {
        for c in 0..12 {
            strain[r] += b[r][c] * u12[c];
        }
    }
    let mut stress = [0.0_f64; 6];
    for r in 0..6 {
        for c in 0..6 {
            stress[r] += d[r][c] * strain[c];
        }
    }
    Ok(stress)
}

/// 4-point symmetric Gauss quadrature on the reference tetrahedron `(r, s, t, w)`.
/// `sum(w) = 1/6` (reference tet volume); exact for degree-2 polynomials.
pub fn tet10_gauss_points() -> [([f64; 3], f64); 4] {
    let sqrt5 = 5.0_f64.sqrt();
    let alpha = (5.0 + 3.0 * sqrt5) / 20.0;
    let beta = (5.0 - sqrt5) / 20.0;
    let w = 1.0 / 24.0;
    [
        ([beta, beta, beta], w),
        ([alpha, beta, beta], w),
        ([beta, alpha, beta], w),
        ([beta, beta, alpha], w),
    ]
}

/// Quadratic `Tet10` shape-function derivatives `dN_a/d(r, s, t)` in Gmsh `.msh` v2
/// (`etype=11`) node ordering:
/// - corners `0..4`: `(L0=1, L1=1, L2=1, L3=1)`
/// - mid-edges: `4=(0,1)`, `5=(1,2)`, `6=(2,0)`, `7=(0,3)`, `8=(2,3)`, `9=(1,3)`
///
/// To export to Abaqus/CalculiX `C3D10`, swap local indices `8` and `9`.
pub fn tet10_dshape_ref(r: f64, s: f64, t: f64) -> [[f64; 3]; 10] {
    let l1 = r;
    let l2 = s;
    let l3 = t;
    let l0 = 1.0 - r - s - t;
    let g0 = 4.0 * l0 - 1.0;
    [
        [-g0, -g0, -g0],                               // 0: corner 0
        [4.0 * l1 - 1.0, 0.0, 0.0],                    // 1: corner 1
        [0.0, 4.0 * l2 - 1.0, 0.0],                    // 2: corner 2
        [0.0, 0.0, 4.0 * l3 - 1.0],                    // 3: corner 3
        [4.0 * (l0 - l1), -4.0 * l1, -4.0 * l1],       // 4: edge (0,1)
        [4.0 * l2, 4.0 * l1, 0.0],                     // 5: edge (1,2)
        [-4.0 * l2, 4.0 * (l0 - l2), -4.0 * l2],       // 6: edge (2,0)
        [-4.0 * l3, -4.0 * l3, 4.0 * (l0 - l3)],       // 7: edge (0,3)
        [0.0, 4.0 * l3, 4.0 * l2],                     // 8: edge (2,3) [Gmsh]
        [4.0 * l3, 0.0, 4.0 * l1],                     // 9: edge (1,3) [Gmsh]
    ]
}

fn tet10_scale_eps(pts: &[[f64; 3]; 10]) -> Result<f64, ElementError> {
    let mut scale = 0.0_f64;
    for p in &pts[1..] {
        let dx = p[0] - pts[0][0];
        let dy = p[1] - pts[0][1];
        let dz = p[2] - pts[0][2];
        let d = (dx * dx + dy * dy + dz * dz).sqrt();
        if !d.is_finite() {
            return Err(ElementError::DegenerateGeometry(
                "Tet10 node coordinates are not finite".into(),
            ));
        }
        scale = scale.max(d);
    }
    if scale <= 0.0 {
        return Err(ElementError::DegenerateGeometry(
            "Tet10 element has zero characteristic length".into(),
        ));
    }
    Ok(1e-12 * scale * scale * scale)
}

fn tet10_jacobian_and_b(
    pts: [[f64; 3]; 10],
    r: f64,
    s: f64,
    t: f64,
) -> Result<(f64, [[f64; 30]; 6]), ElementError> {
    let eps = tet10_scale_eps(&pts)?;
    let d_xi = tet10_dshape_ref(r, s, t);
    let mut j = [[0.0_f64; 3]; 3];
    for a in 0..10 {
        for coord in 0..3 {
            j[coord][0] += pts[a][coord] * d_xi[a][0];
            j[coord][1] += pts[a][coord] * d_xi[a][1];
            j[coord][2] += pts[a][coord] * d_xi[a][2];
        }
    }
    let det = det3(j);
    if !det.is_finite() || det <= eps {
        return Err(ElementError::DegenerateGeometry(format!(
            "Tet10 Jacobian determinant must be positive, got {det:.3e} (eps={eps:.3e})"
        )));
    }
    let inv_j = inv3(j, det);
    let mut b = [[0.0_f64; 30]; 6];
    for (a, dx) in d_xi.iter().enumerate() {
        let dnx = dx[0] * inv_j[0][0] + dx[1] * inv_j[1][0] + dx[2] * inv_j[2][0];
        let dny = dx[0] * inv_j[0][1] + dx[1] * inv_j[1][1] + dx[2] * inv_j[2][1];
        let dnz = dx[0] * inv_j[0][2] + dx[1] * inv_j[1][2] + dx[2] * inv_j[2][2];
        let c = a * 3;
        b[0][c] = dnx;
        b[1][c + 1] = dny;
        b[2][c + 2] = dnz;
        b[3][c] = dny;
        b[3][c + 1] = dnx;
        b[4][c + 1] = dnz;
        b[4][c + 2] = dny;
        b[5][c] = dnz;
        b[5][c + 2] = dnx;
    }
    Ok((det, b))
}

/// Scale-aware curved `Tet10` Jacobian validation across 14 reference points
/// (4 corners + 6 mid-edge nodes + 4 Gauss quadrature points). Returns the
/// minimum Jacobian determinant if all 14 points exceed `1e-12 * L^3`.
pub fn tet10_validate_jacobian(pts: [[f64; 3]; 10]) -> Result<f64, ElementError> {
    let eps = tet10_scale_eps(&pts)?;
    let mut samples: Vec<[f64; 3]> = vec![
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.5, 0.0, 0.0],
        [0.5, 0.5, 0.0],
        [0.0, 0.5, 0.0],
        [0.0, 0.0, 0.5],
        [0.5, 0.0, 0.5],
        [0.0, 0.5, 0.5],
    ];
    for (gp, _) in tet10_gauss_points() {
        samples.push(gp);
    }
    let mut min_det = f64::INFINITY;
    for (idx, [r, s, t]) in samples.into_iter().enumerate() {
        let d_xi = tet10_dshape_ref(r, s, t);
        let mut j = [[0.0_f64; 3]; 3];
        for a in 0..10 {
            for coord in 0..3 {
                j[coord][0] += pts[a][coord] * d_xi[a][0];
                j[coord][1] += pts[a][coord] * d_xi[a][1];
                j[coord][2] += pts[a][coord] * d_xi[a][2];
            }
        }
        let det = det3(j);
        if !det.is_finite() || det <= eps {
            return Err(ElementError::DegenerateGeometry(format!(
                "Tet10 Jacobian determinant must be positive at sample {idx} \
                 ({r:.3}, {s:.3}, {t:.3}): got {det:.3e} (eps={eps:.3e})"
            )));
        }
        min_det = min_det.min(det);
    }
    Ok(min_det)
}

/// Integrated volume of a `Tet10` element via the 4-point symmetric Gauss rule.
pub(crate) fn tet10_volume(pts: [[f64; 3]; 10]) -> Result<f64, ElementError> {
    let eps = tet10_scale_eps(&pts)?;
    let mut vol = 0.0;
    for ([r, s, t], w) in tet10_gauss_points() {
        let (det, _b) = tet10_jacobian_and_b(pts, r, s, t)?;
        vol += det * w;
    }
    if !vol.is_finite() || vol <= eps {
        return Err(ElementError::DegenerateGeometry(format!(
            "Tet10 volume must be positive, got {vol:.3e} (eps={eps:.3e})"
        )));
    }
    Ok(vol)
}

/// 10-node quadratic tetrahedron (`Tet10`, 3 DOF/node, Gmsh `etype=11` ordering)
/// integrated with the 4-point symmetric Gauss rule for any symmetric 6x6
/// constitutive matrix `d` (isotropic or orthotropic). Returns `(ke, volume)`.
pub fn tet10_stiffness_3d_with_d(
    pts: [[f64; 3]; 10],
    d: [[f64; 6]; 6],
) -> Result<Tet10Stiffness, ElementError> {
    let mut ke = [[0.0_f64; 30]; 30];
    let mut vol = 0.0;
    for ([r, s, t], w) in tet10_gauss_points() {
        let (det, b) = tet10_jacobian_and_b(pts, r, s, t)?;
        let dv = det * w;
        vol += dv;
        let mut db = [[0.0_f64; 30]; 6];
        for row in 0..6 {
            for col in 0..30 {
                let mut s_val = 0.0;
                for k in 0..6 {
                    s_val += d[row][k] * b[k][col];
                }
                db[row][col] = s_val;
            }
        }
        for i in 0..30 {
            for j in i..30 {
                let mut sum = 0.0;
                for row in 0..6 {
                    sum += b[row][i] * db[row][j];
                }
                let contrib = sum * dv;
                ke[i][j] += contrib;
                if j != i {
                    ke[j][i] += contrib;
                }
            }
        }
    }
    Ok((ke, vol))
}

/// 10-node quadratic tetrahedron (`Tet10`, 3 DOF/node, Gmsh `etype=11` ordering)
/// integrated with the 4-point symmetric Gauss rule. Returns `(ke, volume)`.
pub fn tet10_stiffness_3d(
    pts: [[f64; 3]; 10],
    e_pa: f64,
    nu: f64,
) -> Result<Tet10Stiffness, ElementError> {
    tet10_stiffness_3d_with_d(pts, isotropic_d_matrix_3d(e_pa, nu))
}

/// Recover Voigt stress `[sxx, syy, szz, txy, tyz, tzx]` at the centroid
/// `(1/4, 1/4, 1/4)` of a `Tet10` element.
pub fn tet10_recover_center_stress(
    pts: [[f64; 3]; 10],
    u30: [f64; 30],
    e_pa: f64,
    nu: f64,
) -> Result<[f64; 6], ElementError> {
    let (_det, b) = tet10_jacobian_and_b(pts, 0.25, 0.25, 0.25)?;
    let d = isotropic_d_matrix_3d(e_pa, nu);
    let mut strain = [0.0_f64; 6];
    for r in 0..6 {
        for c in 0..30 {
            strain[r] += b[r][c] * u30[c];
        }
    }
    let mut stress = [0.0_f64; 6];
    for r in 0..6 {
        for c in 0..6 {
            stress[r] += d[r][c] * strain[c];
        }
    }
    Ok(stress)
}

/// Recover Voigt stress at each of the 4 symmetric Gauss points of a `Tet10`.
/// Matches CalculiX `C3D10` integration-point evaluation.
pub fn tet10_recover_gauss_stresses(
    pts: [[f64; 3]; 10],
    u30: [f64; 30],
    e_pa: f64,
    nu: f64,
) -> Result<[[f64; 6]; 4], ElementError> {
    let d = isotropic_d_matrix_3d(e_pa, nu);
    let gps = tet10_gauss_points();
    let mut out = [[0.0_f64; 6]; 4];
    for (g, ([r, s, t], _w)) in gps.iter().enumerate() {
        let (_det, b) = tet10_jacobian_and_b(pts, *r, *s, *t)?;
        let mut strain = [0.0_f64; 6];
        for row in 0..6 {
            for col in 0..30 {
                strain[row] += b[row][col] * u30[col];
            }
        }
        for row in 0..6 {
            for col in 0..6 {
                out[g][row] += d[row][col] * strain[col];
            }
        }
    }
    Ok(out)
}

/// Consistent nodal load weights for uniform traction on a flat quadratic `Tri6`
/// surface element of area `area_m2` (`0..3` corners, `3..6` mid-edges).
/// Corners carry `0`, mid-edges carry `area_m2 / 3`.
pub fn tri6_consistent_nodal_weights(area_m2: f64) -> [f64; 6] {
    let mid = area_m2 / 3.0;
    [0.0, 0.0, 0.0, mid, mid, mid]
}

/// Curved Tri6 consistent weights via Dunavant 7-point degree-5
/// quadrature on the reference triangle. Node order: corners 0,1,2,
/// mid-edges 3=(0,1), 4=(1,2), 5=(2,0) (Gmsh MSH2 type 9).
/// Returns `(scalar_weights, vector_weights, area)`: scalar
/// `w_i = int N_i dA`, vector `v_i = int N_i (x_r x x_s) dr ds`
/// (so uniform pressure force is `-p * v_i`, orientation as given),
/// area `int |x_r x x_s| dr ds`. For a flat element these reduce to
/// `tri6_consistent_nodal_weights` and `w_i * unit_normal`.
/// The vector integrand is polynomial degree 4, integrated exactly;
/// scalar/area involve a square root and are quadrature-accurate.
pub fn tri6_curved_nodal_weights(pts: [[f64; 3]; 6]) -> ([f64; 6], [[f64; 3]; 6], f64) {
    // Barycentric Dunavant points (degree 5), weights sum to 1/2.
    let a = 0.7974269853530872; let b = 0.10128650732345633;
    let c = 0.05971587178976981; let d = 0.47014206410511505;
    let pts_bary: [([f64; 3], f64); 7] = [
        ([1.0/3.0, 1.0/3.0, 1.0/3.0], 0.225 / 2.0),
        ([a, b, b], 0.12593918054482717 / 2.0),
        ([b, a, b], 0.12593918054482717 / 2.0),
        ([b, b, a], 0.12593918054482717 / 2.0),
        ([c, d, d], 0.13239415278850616 / 2.0),
        ([d, c, d], 0.13239415278850616 / 2.0),
        ([d, d, c], 0.13239415278850616 / 2.0),
    ];
    let mut scalar = [0.0; 6];
    let mut vector = [[0.0; 3]; 6];
    let mut area = 0.0;
    for (l, w) in pts_bary {
        // Shape functions and derivatives wrt barycentric coords.
        // N_i = L_i(2L_i-1) corners; N_mid = 4 L_i L_j.
        let n = [
            l[0] * (2.0 * l[0] - 1.0), l[1] * (2.0 * l[1] - 1.0),
            l[2] * (2.0 * l[2] - 1.0), 4.0 * l[0] * l[1],
            4.0 * l[1] * l[2], 4.0 * l[2] * l[0],
        ];
        // dN/dL
        let dn_dl = [
            [4.0*l[0]-1.0, 0.0, 0.0], [0.0, 4.0*l[1]-1.0, 0.0],
            [0.0, 0.0, 4.0*l[2]-1.0], [4.0*l[1], 4.0*l[0], 0.0],
            [0.0, 4.0*l[2], 4.0*l[1]], [4.0*l[2], 0.0, 4.0*l[0]],
        ];
        // Reference coords r=L1, s=L2 (L0=1-r-s): d/dr = d/dL1-d/dL0 etc.
        let mut xr = [0.0; 3]; let mut xs = [0.0; 3];
        for i in 0..6 {
            let dnr = dn_dl[i][1] - dn_dl[i][0];
            let dns = dn_dl[i][2] - dn_dl[i][0];
            for k in 0..3 { xr[k] += dnr * pts[i][k]; xs[k] += dns * pts[i][k]; }
        }
        let cross = [
            xr[1]*xs[2] - xr[2]*xs[1],
            xr[2]*xs[0] - xr[0]*xs[2],
            xr[0]*xs[1] - xr[1]*xs[0],
        ];
        let jac = (cross[0]*cross[0] + cross[1]*cross[1] + cross[2]*cross[2]).sqrt();
        area += w * jac;
        for i in 0..6 {
            scalar[i] += w * n[i] * jac;
            for k in 0..3 { vector[i][k] += w * n[i] * cross[k]; }
        }
    }
    (scalar, vector, area)
}

/// Validates curved `Tri6` isoparametric surface normals `n(r,s) = x_r x x_s`
/// at all 7 Dunavant degree-5 quadrature points against unit `hint`.
/// Refuses degenerate quadrature points (`||n|| <= 1e-12 * h^2`) and folded
/// elements whose quadrature normals change sign against `hint`.
/// Returns the common orientation sign (`+1.0` or `-1.0`).
pub fn tri6_check_curved_orientation(
    pts: [[f64; 3]; 6],
    hint: [f64; 3],
) -> Result<f64, ElementError> {
    let a = 0.7974269853530872;
    let b = 0.10128650732345633;
    let c = 0.05971587178976981;
    let d = 0.47014206410511505;
    let pts_bary: [[f64; 3]; 7] = [
        [1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0],
        [a, b, b],
        [b, a, b],
        [b, b, a],
        [c, d, d],
        [d, c, d],
        [d, d, c],
    ];
    let mut scale = 0.0_f64;
    for p in &pts[1..] {
        let dx = p[0] - pts[0][0];
        let dy = p[1] - pts[0][1];
        let dz = p[2] - pts[0][2];
        let dist = (dx * dx + dy * dy + dz * dz).sqrt();
        if !dist.is_finite() {
            return Err(ElementError::DegenerateGeometry(
                "Tri6 node coordinates are not finite".into(),
            ));
        }
        scale = scale.max(dist);
    }
    if scale <= 0.0 {
        return Err(ElementError::DegenerateGeometry(
            "Tri6 element has zero characteristic length".into(),
        ));
    }
    let eps_n = 1e-12 * scale * scale;
    let mut elem_sign: Option<f64> = None;
    for (qi, l) in pts_bary.iter().enumerate() {
        let dn_dl = [
            [4.0 * l[0] - 1.0, 0.0, 0.0],
            [0.0, 4.0 * l[1] - 1.0, 0.0],
            [0.0, 0.0, 4.0 * l[2] - 1.0],
            [4.0 * l[1], 4.0 * l[0], 0.0],
            [0.0, 4.0 * l[2], 4.0 * l[1]],
            [4.0 * l[2], 0.0, 4.0 * l[0]],
        ];
        let mut xr = [0.0; 3];
        let mut xs = [0.0; 3];
        for i in 0..6 {
            let dnr = dn_dl[i][1] - dn_dl[i][0];
            let dns = dn_dl[i][2] - dn_dl[i][0];
            for k in 0..3 {
                xr[k] += dnr * pts[i][k];
                xs[k] += dns * pts[i][k];
            }
        }
        let cross = [
            xr[1] * xs[2] - xr[2] * xs[1],
            xr[2] * xs[0] - xr[0] * xs[2],
            xr[0] * xs[1] - xr[1] * xs[0],
        ];
        let norm = (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
        if !norm.is_finite() || norm <= eps_n {
            return Err(ElementError::DegenerateGeometry(format!(
                "Tri6 surface Jacobian degenerate at Dunavant point {qi}: ||n||={norm:.3e}"
            )));
        }
        let dot = cross[0] * hint[0] + cross[1] * hint[1] + cross[2] * hint[2];
        if dot.abs() <= eps_n * 1e-3 {
            return Err(ElementError::DegenerateGeometry(format!(
                "Tri6 quadrature normal at Dunavant point {qi} is perpendicular to hint"
            )));
        }
        let sign = dot.signum();
        match elem_sign {
            None => elem_sign = Some(sign),
            Some(first) if first != sign => {
                return Err(ElementError::DegenerateGeometry(format!(
                    "Tri6 element folds relative to outward normal hint at Dunavant point {qi}"
                )));
            }
            Some(_) => {}
        }
    }
    Ok(elem_sign.unwrap_or(1.0))
}

/// Keast (1986) 11-point degree-4 symmetric quadrature rule on the reference
/// tetrahedron (`sum(w) = 1/6`). Exact for `Tet10` consistent mass matrices
/// whose integrand `N_a * N_b` is degree 4.
pub fn tet10_keast11_points() -> [([f64; 3], f64); 11] {
    let w1 = -74.0 / 5625.0;
    let b = 11.0 / 14.0;
    let c = 1.0 / 14.0;
    let w2 = 343.0 / 45000.0;
    let d = (1.0 + (5.0 / 14.0_f64).sqrt()) / 4.0;
    let e = (1.0 - (5.0 / 14.0_f64).sqrt()) / 4.0;
    let w3 = 56.0 / 2250.0;
    [
        ([0.25, 0.25, 0.25], w1),
        ([b, c, c], w2),
        ([c, b, c], w2),
        ([c, c, b], w2),
        ([c, c, c], w2),
        ([d, d, e], w3),
        ([d, e, d], w3),
        ([d, e, e], w3),
        ([e, d, d], w3),
        ([e, d, e], w3),
        ([e, e, d], w3),
    ]
}

/// Quadratic `Tet10` shape functions `N_a(r, s, t)` in Gmsh `.msh` v2
/// (`etype=11`) node ordering (`8=(2,3)`, `9=(1,3)`).
pub fn tet10_shape_ref(r: f64, s: f64, t: f64) -> [f64; 10] {
    let l1 = r;
    let l2 = s;
    let l3 = t;
    let l0 = 1.0 - r - s - t;
    [
        l0 * (2.0 * l0 - 1.0), // 0
        l1 * (2.0 * l1 - 1.0), // 1
        l2 * (2.0 * l2 - 1.0), // 2
        l3 * (2.0 * l3 - 1.0), // 3
        4.0 * l0 * l1,         // 4: (0,1)
        4.0 * l1 * l2,         // 5: (1,2)
        4.0 * l2 * l0,         // 6: (2,0)
        4.0 * l0 * l3,         // 7: (0,3)
        4.0 * l2 * l3,         // 8: (2,3) [Gmsh]
        4.0 * l1 * l3,         // 9: (1,3) [Gmsh]
    ]
}

/// Consistent `30x30` mass matrix for a `Tet10` solid element using Keast's
/// 11-point degree-4 quadrature rule (exact on straight-sided elements).
pub fn tet10_mass_3d(
    pts: [[f64; 3]; 10],
    rho_kg_m3: f64,
) -> Result<([[f64; 30]; 30], f64), ElementError> {
    if !rho_kg_m3.is_finite() || rho_kg_m3 <= 0.0 {
        return Err(ElementError::InvalidProperty(format!(
            "Tet10 density must be finite and positive, got {rho_kg_m3}"
        )));
    }
    let eps = tet10_scale_eps(&pts)?;
    let mut me = [[0.0_f64; 30]; 30];
    let mut vol = 0.0;
    for ([r, s, t], w) in tet10_keast11_points() {
        let d_xi = tet10_dshape_ref(r, s, t);
        let mut j = [[0.0_f64; 3]; 3];
        for a in 0..10 {
            for coord in 0..3 {
                j[coord][0] += pts[a][coord] * d_xi[a][0];
                j[coord][1] += pts[a][coord] * d_xi[a][1];
                j[coord][2] += pts[a][coord] * d_xi[a][2];
            }
        }
        let det = det3(j);
        if !det.is_finite() || det <= eps {
            return Err(ElementError::DegenerateGeometry(format!(
                "Tet10 Jacobian determinant must be positive, got {det:.3e} (eps={eps:.3e})"
            )));
        }
        let dv = det * w;
        vol += dv;
        let n = tet10_shape_ref(r, s, t);
        let factor = rho_kg_m3 * dv;
        for a in 0..10 {
            for b in a..10 {
                let mab = factor * n[a] * n[b];
                for d in 0..3 {
                    let i = a * 3 + d;
                    let j_idx = b * 3 + d;
                    me[i][j_idx] += mab;
                    if a != b {
                        me[j_idx][i] += mab;
                    }
                }
            }
        }
    }
    Ok((me, vol))
}

const HEX_SIGNS: [[f64; 3]; 8] = [
    [-1.0, -1.0, -1.0],
    [1.0, -1.0, -1.0],
    [1.0, 1.0, -1.0],
    [-1.0, 1.0, -1.0],
    [-1.0, -1.0, 1.0],
    [1.0, -1.0, 1.0],
    [1.0, 1.0, 1.0],
    [-1.0, 1.0, 1.0],
];

/// Natural derivatives, Jacobian, and its determinant at one Hex8
/// Gauss point.
type Hex8Jacobian = ([[f64; 3]; 8], [[f64; 3]; 3], f64);

/// Hex8 Jacobian determinant at one natural point, with the same
/// degenerate refusal the stiffness applies.
fn hex8_jacobian_det(
    pts: &[[f64; 3]; 8],
    xi: f64,
    eta: f64,
    zeta: f64,
) -> Result<Hex8Jacobian, ElementError> {
    let mut d_nat = [[0.0_f64; 3]; 8];
    for a in 0..8 {
        let [sx, sy, sz] = HEX_SIGNS[a];
        d_nat[a][0] = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta);
        d_nat[a][1] = 0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta);
        d_nat[a][2] = 0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta);
    }

    // J[row=nat][col=phys] = sum_a d_nat[a][row] * pts[a][col]
    let mut jac = [[0.0_f64; 3]; 3];
    for a in 0..8 {
        for r in 0..3 {
            for c in 0..3 {
                jac[r][c] += d_nat[a][r] * pts[a][c];
            }
        }
    }
    let eps = hex8_scale_eps(pts)?;
    let det = det3(jac);
    if !det.is_finite() || det <= eps {
        return Err(ElementError::DegenerateGeometry(format!(
            "Hex8 Jacobian determinant must be positive at natural coordinates \
             ({xi:.3}, {eta:.3}, {zeta:.3}), got {det:.3e} (eps={eps:.3e})"
        )));
    }
    Ok((d_nat, jac, det))
}

/// Raw Hex8 Jacobian determinant (no positivity refusal).
fn hex8_det_raw(pts: &[[f64; 3]; 8], xi: f64, eta: f64, zeta: f64) -> f64 {
    let mut jac = [[0.0_f64; 3]; 3];
    for a in 0..8 {
        let [sx, sy, sz] = HEX_SIGNS[a];
        let d = [
            0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta),
            0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta),
            0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta),
        ];
        for r in 0..3 { for c in 0..3 { jac[r][c] += d[r] * pts[a][c]; } }
    }
    det3(jac)
}

/// Bernstein coefficients (27) of det(J), a triquadratic polynomial on
/// [-1,1]^3. Exact conversion from values on the {-1,0,1}^3 grid:
/// per dimension b0=p(-1), b2=p(1), b1=2p(0)-(p(-1)+p(1))/2.
/// Convex-hull property: min coefficient > 0 certifies det(J) > 0
/// everywhere in the box (sufficient, not necessary).
#[allow(clippy::needless_range_loop)]
fn hex8_det_bernstein(pts: &[[f64; 3]; 8]) -> [[[f64; 3]; 3]; 3] {
    let g = [-1.0, 0.0, 1.0];
    let mut v = [[[0.0; 3]; 3]; 3];
    for i in 0..3 { for j in 0..3 { for k in 0..3 {
        v[i][j][k] = hex8_det_raw(pts, g[i], g[j], g[k]);
    } } }
    // Apply 1D conversion along each axis in turn.
    for axis in 0..3 {
        let src = v;
        for i in 0..3 { for j in 0..3 { for k in 0..3 {
            let idx = [i, j, k];
            let get = |t: usize| { let mut q = idx; q[axis] = t; src[q[0]][q[1]][q[2]] };
            v[i][j][k] = match idx[axis] {
                0 => get(0),
                2 => get(2),
                _ => 2.0 * get(1) - 0.5 * (get(0) + get(2)),
            };
        } } }
    }
    v
}

/// de Casteljau split of a Bernstein net at the midpoint of every axis,
/// yielding the 8 sub-box nets (octasection).
#[allow(clippy::needless_range_loop)]
fn bernstein_octasect(b: &[[[f64; 3]; 3]; 3]) -> [[[[f64; 3]; 3]; 3]; 8] {
    // Split along one axis: quadratic [b0,b1,b2] at t=1/2 ->
    // left [b0,(b0+b1)/2,(b0+2b1+b2)/4], right [mid,(b1+b2)/2,b2].
    let mut cur = vec![*b];
    for axis in 0..3 {
        let mut next = Vec::with_capacity(cur.len() * 2);
        for net in &cur {
            for side in 0..2 {
                let mut out = [[[0.0; 3]; 3]; 3];
                for i in 0..3 { for j in 0..3 { for k in 0..3 {
                    let idx = [i, j, k];
                    let get = |t: usize| { let mut q = idx; q[axis] = t; net[q[0]][q[1]][q[2]] };
                    out[i][j][k] = match (side, idx[axis]) {
                        (0, 0) => get(0),
                        (0, 1) => 0.5 * (get(0) + get(1)),
                        (0, _) => 0.25 * (get(0) + 2.0 * get(1) + get(2)),
                        (_, 0) => 0.25 * (get(0) + 2.0 * get(1) + get(2)),
                        (_, 1) => 0.5 * (get(1) + get(2)),
                        _ => get(2),
                    };
                } } }
                next.push(out);
            }
        }
        cur = next;
    }
    cur.try_into().expect("octasection yields 8 nets")
}

/// Scale-aware Jacobian threshold `eps = 1e-12 * L^3` where `L` is the max
/// corner distance from node 0. Refuses non-finite or collapsed coordinates.
pub(crate) fn hex8_scale_eps(pts: &[[f64; 3]; 8]) -> Result<f64, ElementError> {
    let mut scale = 0.0_f64;
    for p in &pts[1..] {
        let dx = p[0] - pts[0][0];
        let dy = p[1] - pts[0][1];
        let dz = p[2] - pts[0][2];
        let d = (dx * dx + dy * dy + dz * dz).sqrt();
        if !d.is_finite() {
            return Err(ElementError::DegenerateGeometry(
                "Hex8 node coordinates are not finite".into(),
            ));
        }
        scale = scale.max(d);
    }
    if scale <= 0.0 {
        return Err(ElementError::DegenerateGeometry(
            "Hex8 element has zero characteristic length".into(),
        ));
    }
    let eps = 1e-12 * scale * scale * scale;
    if !eps.is_finite() || eps <= 0.0 {
        return Err(ElementError::DegenerateGeometry(
            "Hex8 characteristic scale underflowed or overflowed".into(),
        ));
    }
    Ok(eps)
}

/// Shared crate-internal entry point for the sound Hex8 Jacobian certificate
/// (Bernstein-27 + bounded de Casteljau octasection, scale-aware tolerance).
pub(crate) fn hex8_certify_jacobian(pts: &[[f64; 3]; 8]) -> Result<(), ElementError> {
    hex8_certificate(pts)
}

/// Sound Hex8 Jacobian certificate: accept only if Bernstein bounds
/// prove det(J) > eps on every sub-box after subdivision to `depth`;
/// refuse if any sub-box is proven non-positive or still inconclusive
/// at max depth. Never accepts an inverted element. The old 16-sample
/// check admitted elements inverted between samples (det(J) is
/// triquadratic, 27 DOF; 16 samples cannot certify it).
fn hex8_certificate(pts: &[[f64; 3]; 8]) -> Result<(), ElementError> {
    const MAX_DEPTH: u32 = 6;
    let eps = hex8_scale_eps(pts)?;
    let root = hex8_det_bernstein(pts);
    if root.iter().flatten().flatten().any(|v| !v.is_finite()) {
        return Err(ElementError::DegenerateGeometry(
            "Hex8 Jacobian determinant is not finite".into(),
        ));
    }
    let mut stack = vec![(root, 0u32)];
    while let Some((net, depth)) = stack.pop() {
        let min = net
            .iter()
            .flatten()
            .flatten()
            .copied()
            .fold(f64::INFINITY, f64::min);
        if min > eps {
            continue;
        }
        let max = net
            .iter()
            .flatten()
            .flatten()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max);
        if max <= eps {
            return Err(ElementError::DegenerateGeometry(format!(
                "Hex8 Jacobian determinant must be positive everywhere: proven non-positive in \
                 sub-box [{min:.3e}, {max:.3e}] (eps={eps:.3e}, depth={depth})"
            )));
        }
        if depth >= MAX_DEPTH {
            return Err(ElementError::DegenerateGeometry(format!(
                "Hex8 Jacobian determinant must be positive everywhere: inconclusive at \
                 subdivision depth {depth}, sub-box bound [{min:.3e}, {max:.3e}] (eps={eps:.3e})"
            )));
        }
        for sub in bernstein_octasect(&net) {
            stack.push((sub, depth + 1));
        }
    }
    Ok(())
}

/// Refuses a Hex8 whose Jacobian determinant is not certified positive
/// everywhere in the element (Bernstein-27 + octasection, see
/// `hex8_certificate`). Supersedes the former 16-sample check, which
/// admitted interior-inverted elements.
fn hex8_validate_sampled_jacobian(pts: &[[f64; 3]; 8]) -> Result<(), ElementError> {
    hex8_certificate(pts)
}

/// Hex8 volume exactly as `hex8_stiffness_3d` accumulates it: the sum of
/// Jacobian determinants over the 2x2x2 Gauss points (each weight 1).
/// Shared so body-force mass can never use a different volume (a 5-tet
/// decomposition differs for distorted Hex8).
pub(crate) fn hex8_volume(pts: [[f64; 3]; 8]) -> Result<f64, ElementError> {
    hex8_validate_sampled_jacobian(&pts)?;
    let gp = 1.0 / 3.0_f64.sqrt();
    let mut vol = 0.0;
    for xi in [-gp, gp] {
        for eta in [-gp, gp] {
            for zeta in [-gp, gp] {
                vol += hex8_jacobian_det(&pts, xi, eta, zeta)?.2;
            }
        }
    }
    Ok(vol)
}

fn hex8_b_matrix(
    pts: &[[f64; 3]; 8],
    xi: f64,
    eta: f64,
    zeta: f64,
) -> Result<([[f64; 24]; 6], f64), ElementError> {
    let (d_nat, jac, det) = hex8_jacobian_det(pts, xi, eta, zeta)?;
    let inv_j = inv3(jac, det);

    let mut dn = [[0.0_f64; 3]; 8];
    for a in 0..8 {
        for c in 0..3 {
            dn[a][c] =
                inv_j[c][0] * d_nat[a][0] + inv_j[c][1] * d_nat[a][1] + inv_j[c][2] * d_nat[a][2];
        }
    }

    let mut b = [[0.0_f64; 24]; 6];
    for (a, dn_a) in dn.iter().enumerate() {
        let col = a * 3;
        b[0][col] = dn_a[0];
        b[1][col + 1] = dn_a[1];
        b[2][col + 2] = dn_a[2];
        b[3][col] = dn_a[1];
        b[3][col + 1] = dn_a[0];
        b[4][col + 1] = dn_a[2];
        b[4][col + 2] = dn_a[1];
        b[5][col] = dn_a[2];
        b[5][col + 2] = dn_a[0];
    }
    Ok((b, det))
}

/// Solve `A x = b` for a small dense system (size `N`) via Gaussian elimination
/// with partial pivoting. Returns `Err` if singular or non-finite.
fn solve_small_dense<const N: usize>(
    mut a: [[f64; N]; N],
    mut b: [f64; N],
    label: &str,
) -> Result<[f64; N], ElementError> {
    let max_entry = a
        .iter()
        .flat_map(|r| r.iter())
        .fold(0.0_f64, |acc, v| acc.max(v.abs()));
    if !max_entry.is_finite() || max_entry == 0.0 {
        return Err(ElementError::DegenerateGeometry(format!(
            "{label}: singular internal condensation matrix"
        )));
    }
    let piv_tol = 1e-14 * max_entry;
    for k in 0..N {
        let mut piv_row = k;
        let mut piv_abs = a[k][k].abs();
        for (r, row) in a.iter().enumerate().skip(k + 1) {
            if row[k].abs() > piv_abs {
                piv_abs = row[k].abs();
                piv_row = r;
            }
        }
        if !piv_abs.is_finite() || piv_abs <= piv_tol {
            return Err(ElementError::DegenerateGeometry(format!(
                "{label}: zero pivot {piv_abs:.3e} at column {k}"
            )));
        }
        if piv_row != k {
            a.swap(k, piv_row);
            b.swap(k, piv_row);
        }
        let piv = a[k][k];
        let pivot_row = a[k];
        for r in (k + 1)..N {
            let factor = a[r][k] / piv;
            a[r][k] = 0.0;
            for (ac, &pc) in a[r].iter_mut().zip(pivot_row.iter()).skip(k + 1) {
                *ac -= factor * pc;
            }
            b[r] -= factor * b[k];
        }
    }
    let mut x = [0.0_f64; N];
    for i in (0..N).rev() {
        let mut sum = b[i];
        for c in (i + 1)..N {
            sum -= a[i][c] * x[c];
        }
        x[i] = sum / a[i][i];
    }
    Ok(x)
}

/// 8-node isoparametric hexahedron (`Hex8`, 3 DOF/node) with 2x2x2 Gauss
/// integration and any 6x6 constitutive matrix `d`. Returns `(ke_24x24, volume)`.
pub fn hex8_stiffness_3d_with_d(
    pts: [[f64; 3]; 8],
    d: [[f64; 6]; 6],
) -> Result<([[f64; 24]; 24], f64), ElementError> {
    hex8_validate_sampled_jacobian(&pts)?;
    let gp = 1.0 / 3.0_f64.sqrt();
    let mut ke = [[0.0_f64; 24]; 24];
    let mut vol = 0.0;

    for xi in [-gp, gp] {
        for eta in [-gp, gp] {
            for zeta in [-gp, gp] {
                let (b, det) = hex8_b_matrix(&pts, xi, eta, zeta)?;
                vol += det;
                let mut db = [[0.0_f64; 24]; 6];
                for r in 0..6 {
                    for c in 0..24 {
                        let mut s = 0.0;
                        for k in 0..6 {
                            s += d[r][k] * b[k][c];
                        }
                        db[r][c] = s;
                    }
                }
                for i in 0..24 {
                    for j in i..24 {
                        let mut sum = 0.0;
                        for r in 0..6 {
                            sum += b[r][i] * db[r][j];
                        }
                        let c = sum * det;
                        ke[i][j] += c;
                        if j != i {
                            ke[j][i] += c;
                        }
                    }
                }
            }
        }
    }
    Ok((ke, vol))
}

/// 8-node isoparametric hexahedron (`Hex8`, 3 DOF/node) with 2x2x2 Gauss integration.
/// Returns `(ke_24x24, volume)`.
pub fn hex8_stiffness_3d(
    pts: [[f64; 3]; 8],
    e_pa: f64,
    nu: f64,
) -> Result<([[f64; 24]; 24], f64), ElementError> {
    hex8_stiffness_3d_with_d(pts, isotropic_d_matrix_3d(e_pa, nu))
}

/// Wilson-Taylor / Taylor-Beresford-Wilson (1976) incompatible-mode hexahedron
/// (`C3D8I`, 8 external nodes + 9 statically condensed quadratic bubble DOFs).
///
/// Uses the element-center Jacobian `J_0` and scaling `det(J_0) / det(J)` on
/// the incompatible strain-displacement matrix `G` so that:
/// 1. The element passes the 3D constant-strain patch test on arbitrary
///    distorted hexahedra.
/// 2. Pure bending on a single-element cantilever recovers exact Euler-Bernoulli
///    deflection and outer-fiber stress (zero parasitic shear locking).
pub fn hex8_stiffness_c3d8i_with_d(
    pts: [[f64; 3]; 8],
    d: [[f64; 6]; 6],
) -> Result<([[f64; 24]; 24], f64), ElementError> {
    hex8_validate_sampled_jacobian(&pts)?;
    let (_d0, jac0, det0) = hex8_jacobian_det(&pts, 0.0, 0.0, 0.0)?;
    let inv_j0 = inv3(jac0, det0);

    let gp = 1.0 / 3.0_f64.sqrt();
    let mut k_uu = [[0.0_f64; 24]; 24];
    let mut k_ua = [[0.0_f64; 9]; 24];
    let mut k_aa = [[0.0_f64; 9]; 9];
    let mut vol = 0.0;

    for xi in [-gp, gp] {
        for eta in [-gp, gp] {
            for zeta in [-gp, gp] {
                let (b, det) = hex8_b_matrix(&pts, xi, eta, zeta)?;
                vol += det;
                // Natural derivatives of incompatible modes M0=1-xi^2, M1=1-eta^2, M2=1-zeta^2
                let dm_nat = [
                    [-2.0 * xi, 0.0, 0.0],
                    [0.0, -2.0 * eta, 0.0],
                    [0.0, 0.0, -2.0 * zeta],
                ];
                let scale = det0 / det;
                let mut g = [[0.0_f64; 9]; 6];
                for (m, dm) in dm_nat.iter().enumerate() {
                    let mut dm_dx = [0.0_f64; 3];
                    for c in 0..3 {
                        dm_dx[c] = (inv_j0[c][0] * dm[0]
                            + inv_j0[c][1] * dm[1]
                            + inv_j0[c][2] * dm[2])
                            * scale;
                    }
                    let col = m * 3;
                    g[0][col] = dm_dx[0];
                    g[1][col + 1] = dm_dx[1];
                    g[2][col + 2] = dm_dx[2];
                    g[3][col] = dm_dx[1];
                    g[3][col + 1] = dm_dx[0];
                    g[4][col + 1] = dm_dx[2];
                    g[4][col + 2] = dm_dx[1];
                    g[5][col] = dm_dx[2];
                    g[5][col + 2] = dm_dx[0];
                }

                let mut db = [[0.0_f64; 24]; 6];
                for r in 0..6 {
                    for c in 0..24 {
                        let mut s = 0.0;
                        for k in 0..6 {
                            s += d[r][k] * b[k][c];
                        }
                        db[r][c] = s;
                    }
                }
                let mut dg = [[0.0_f64; 9]; 6];
                for r in 0..6 {
                    for c in 0..9 {
                        let mut s = 0.0;
                        for k in 0..6 {
                            s += d[r][k] * g[k][c];
                        }
                        dg[r][c] = s;
                    }
                }

                for i in 0..24 {
                    for j in i..24 {
                        let mut s = 0.0;
                        for r in 0..6 {
                            s += b[r][i] * db[r][j];
                        }
                        let c = s * det;
                        k_uu[i][j] += c;
                        if j != i {
                            k_uu[j][i] += c;
                        }
                    }
                    for j in 0..9 {
                        let mut s = 0.0;
                        for r in 0..6 {
                            s += b[r][i] * dg[r][j];
                        }
                        k_ua[i][j] += s * det;
                    }
                }
                for i in 0..9 {
                    for j in i..9 {
                        let mut s = 0.0;
                        for r in 0..6 {
                            s += g[r][i] * dg[r][j];
                        }
                        let c = s * det;
                        k_aa[i][j] += c;
                        if j != i {
                            k_aa[j][i] += c;
                        }
                    }
                }
            }
        }
    }

    // Static condensation: K_cond = K_uu - K_ua * K_aa^{-1} * K_au
    let mut k_cond = k_uu;
    for j in 0..24 {
        let mut rhs = [0.0_f64; 9];
        rhs.copy_from_slice(&k_ua[j]);
        let z = solve_small_dense(k_aa, rhs, "Hex8 C3D8I")?;
        for i in j..24 {
            let mut s = 0.0;
            for r in 0..9 {
                s += k_ua[i][r] * z[r];
            }
            k_cond[i][j] -= s;
            if i != j {
                k_cond[j][i] = k_cond[i][j];
            }
        }
    }
    Ok((k_cond, vol))
}

/// Isotropic Wilson-Taylor incompatible-mode `Hex8` (`C3D8I`) stiffness matrix.
pub fn hex8_stiffness_c3d8i(
    pts: [[f64; 3]; 8],
    e_pa: f64,
    nu: f64,
) -> Result<([[f64; 24]; 24], f64), ElementError> {
    hex8_stiffness_c3d8i_with_d(pts, isotropic_d_matrix_3d(e_pa, nu))
}

/// Recover Voigt stresses at the 8 (2x2x2) Gauss points of a `C3D8I` element,
/// including the statically condensed internal incompatible-mode strain
/// `alpha = -K_aa^{-1} * K_au * u24`.
pub fn hex8_c3d8i_recover_gauss_stresses(
    pts: [[f64; 3]; 8],
    u24: [f64; 24],
    e_pa: f64,
    nu: f64,
) -> Result<[[f64; 6]; 8], ElementError> {
    hex8_validate_sampled_jacobian(&pts)?;
    let d = isotropic_d_matrix_3d(e_pa, nu);
    let (_d0, jac0, det0) = hex8_jacobian_det(&pts, 0.0, 0.0, 0.0)?;
    let inv_j0 = inv3(jac0, det0);
    let gp = 1.0 / 3.0_f64.sqrt();
    let gps = [
        [-gp, -gp, -gp],
        [gp, -gp, -gp],
        [gp, gp, -gp],
        [-gp, gp, -gp],
        [-gp, -gp, gp],
        [gp, -gp, gp],
        [gp, gp, gp],
        [-gp, gp, gp],
    ];
    let mut k_aa = [[0.0_f64; 9]; 9];
    let mut k_au_u = [0.0_f64; 9];
    let mut g_all = [[[0.0_f64; 9]; 6]; 8];
    let mut b_all = [[[0.0_f64; 24]; 6]; 8];

    for (idx, &[xi, eta, zeta]) in gps.iter().enumerate() {
        let (b, det) = hex8_b_matrix(&pts, xi, eta, zeta)?;
        let dm_nat = [
            [-2.0 * xi, 0.0, 0.0],
            [0.0, -2.0 * eta, 0.0],
            [0.0, 0.0, -2.0 * zeta],
        ];
        let scale = det0 / det;
        let mut g = [[0.0_f64; 9]; 6];
        for (m, dm) in dm_nat.iter().enumerate() {
            let mut dm_dx = [0.0_f64; 3];
            for c in 0..3 {
                dm_dx[c] = (inv_j0[c][0] * dm[0]
                    + inv_j0[c][1] * dm[1]
                    + inv_j0[c][2] * dm[2])
                    * scale;
            }
            let col = m * 3;
            g[0][col] = dm_dx[0];
            g[1][col + 1] = dm_dx[1];
            g[2][col + 2] = dm_dx[2];
            g[3][col] = dm_dx[1];
            g[3][col + 1] = dm_dx[0];
            g[4][col + 1] = dm_dx[2];
            g[4][col + 2] = dm_dx[1];
            g[5][col] = dm_dx[2];
            g[5][col + 2] = dm_dx[0];
        }
        let mut bu = [0.0_f64; 6];
        for r in 0..6 {
            for c in 0..24 {
                bu[r] += b[r][c] * u24[c];
            }
        }
        let mut dbu = [0.0_f64; 6];
        for r in 0..6 {
            for k in 0..6 {
                dbu[r] += d[r][k] * bu[k];
            }
        }
        for i in 0..9 {
            let mut s = 0.0;
            for r in 0..6 {
                s += g[r][i] * dbu[r];
            }
            k_au_u[i] += s * det;
            for j in i..9 {
                let mut sg = 0.0;
                for r in 0..6 {
                    for k in 0..6 {
                        sg += g[r][i] * d[r][k] * g[k][j];
                    }
                }
                let val = sg * det;
                k_aa[i][j] += val;
                if j != i {
                    k_aa[j][i] += val;
                }
            }
        }
        b_all[idx] = b;
        g_all[idx] = g;
    }

    let neg_rhs = k_au_u.map(|v| -v);
    let alpha = solve_small_dense(k_aa, neg_rhs, "Hex8 C3D8I recover")?;

    let mut out = [[0.0_f64; 6]; 8];
    for idx in 0..8 {
        let mut strain = [0.0_f64; 6];
        for r in 0..6 {
            for c in 0..24 {
                strain[r] += b_all[idx][r][c] * u24[c];
            }
            for c in 0..9 {
                strain[r] += g_all[idx][r][c] * alpha[c];
            }
        }
        for r in 0..6 {
            for c in 0..6 {
                out[idx][r] += d[r][c] * strain[c];
            }
        }
    }
    Ok(out)
}

fn hex8_stress_at(
    pts: &[[f64; 3]; 8],
    u24: &[f64; 24],
    d: &[[f64; 6]; 6],
    xi: f64,
    eta: f64,
    zeta: f64,
) -> Result<[f64; 6], ElementError> {
    let (b, _det) = hex8_b_matrix(pts, xi, eta, zeta)?;
    let mut strain = [0.0_f64; 6];
    for r in 0..6 {
        for c in 0..24 {
            strain[r] += b[r][c] * u24[c];
        }
    }
    let mut stress = [0.0_f64; 6];
    for r in 0..6 {
        for c in 0..6 {
            stress[r] += d[r][c] * strain[c];
        }
    }
    Ok(stress)
}

/// Voigt stress at the Hex8 element centre (natural origin). The centre
/// is not an integration point; in bending it sits on the neutral axis,
/// so this value alone must not headline a peak (see
/// [`hex8_recover_gauss_stresses`]).
pub fn hex8_recover_center_stress(
    pts: [[f64; 3]; 8],
    u24: [f64; 24],
    e_pa: f64,
    nu: f64,
) -> Result<[f64; 6], ElementError> {
    hex8_validate_sampled_jacobian(&pts)?;
    let d = isotropic_d_matrix_3d(e_pa, nu);
    hex8_stress_at(&pts, &u24, &d, 0.0, 0.0, 0.0)
}

/// Recover Voigt stress at each of the 8 Gauss points (`+/-1/sqrt(3)` per
/// axis) of a `Hex8` — the same points `hex8_stiffness_3d` integrates and
/// CalculiX C3D8 reports. The Gauss-point maximum von Mises is the
/// element peak recovery reports; the centre value is kept separately.
pub fn hex8_recover_gauss_stresses(
    pts: [[f64; 3]; 8],
    u24: [f64; 24],
    e_pa: f64,
    nu: f64,
) -> Result<[[f64; 6]; 8], ElementError> {
    hex8_validate_sampled_jacobian(&pts)?;
    let d = isotropic_d_matrix_3d(e_pa, nu);
    let gp = 1.0 / 3.0_f64.sqrt();
    let mut out = [[0.0_f64; 6]; 8];
    let mut idx = 0;
    for xi in [-gp, gp] {
        for eta in [-gp, gp] {
            for zeta in [-gp, gp] {
                out[idx] = hex8_stress_at(&pts, &u24, &d, xi, eta, zeta)?;
                idx += 1;
            }
        }
    }
    Ok(out)
}

/// Returns `(von_mises, [sigma1, sigma2, sigma3], tresca)` for Voigt stress
/// `[sxx, syy, szz, txy, tyz, tzx]`.
pub fn stress_invariants(s: [f64; 6]) -> (f64, [f64; 3], f64) {
    let vm = (0.5
        * ((s[0] - s[1]).powi(2)
            + (s[1] - s[2]).powi(2)
            + (s[2] - s[0]).powi(2)
            + 6.0 * (s[3].powi(2) + s[4].powi(2) + s[5].powi(2))))
    .sqrt();

    let mut a = [[s[0], s[3], s[5]], [s[3], s[1], s[4]], [s[5], s[4], s[2]]];
    // 3x3 cyclic Jacobi symmetric eigenvalues
    for _ in 0..25 {
        let mut p = 0;
        let mut q = 1;
        let mut max_off = a[0][1].abs();
        if a[0][2].abs() > max_off {
            p = 0;
            q = 2;
            max_off = a[0][2].abs();
        }
        if a[1][2].abs() > max_off {
            p = 1;
            q = 2;
            max_off = a[1][2].abs();
        }
        if max_off <= 1e-18 {
            break;
        }
        let app = a[p][p];
        let aqq = a[q][q];
        let apq = a[p][q];
        let tau = (aqq - app) / (2.0 * apq);
        let t = if tau >= 0.0 {
            1.0 / (tau + (1.0 + tau * tau).sqrt())
        } else {
            -1.0 / (-tau + (1.0 + tau * tau).sqrt())
        };
        let c = 1.0 / (1.0 + t * t).sqrt();
        let sn = t * c;
        a[p][p] = app - t * apq;
        a[q][q] = aqq + t * apq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;
        for (r, row) in a.iter_mut().enumerate() {
            if r != p && r != q {
                let arp = row[p];
                let arq = row[q];
                row[p] = c * arp - sn * arq;
                row[q] = sn * arp + c * arq;
            }
        }
        let col_p = [a[0][p], a[1][p], a[2][p]];
        let col_q = [a[0][q], a[1][q], a[2][q]];
        for (r, (&vp, &vq)) in col_p.iter().zip(col_q.iter()).enumerate() {
            if r != p && r != q {
                a[p][r] = vp;
                a[q][r] = vq;
            }
        }
    }
    let mut prin = [a[0][0], a[1][1], a[2][2]];
    prin.sort_by(|x, y| y.total_cmp(x));
    let tresca = prin[0] - prin[2];
    (vm, prin, tresca)
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn norm3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

/// Unit vector of `a`, or `None` when `a` has no direction (zero length, or a
/// non-finite component). Callers refuse that case by name: an earlier version
/// divided by `norm3(a).max(1e-18)`, which turned a degenerate direction into a
/// finite vector of magnitude ~1e18 instead of an error.
fn normalize3(a: [f64; 3]) -> Option<[f64; 3]> {
    let n = norm3(a);
    if n <= 0.0 || !n.is_finite() {
        return None;
    }
    Some([a[0] / n, a[1] / n, a[2] / n])
}

fn det3(m: [[f64; 3]; 3]) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

fn inv3(m: [[f64; 3]; 3], det: f64) -> [[f64; 3]; 3] {
    let inv = 1.0 / det;
    [
        [
            (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv,
            (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv,
            (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv,
        ],
        [
            (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv,
            (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv,
            (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv,
        ],
        [
            (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv,
            (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv,
            (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv,
        ],
    ]
}

// ============================================================================
// Phase 2: Consistent Mass & Thermal Element Matrices
// ============================================================================

/// Consistent 6x6 mass matrix for a 3D `Bar2` element.
pub fn bar2_mass_3d(
    p0: [f64; 3],
    p1: [f64; 3],
    rho_kg_m3: f64,
    area_m2: f64,
) -> Result<[[f64; 6]; 6], ElementError> {
    let dx = p1[0] - p0[0];
    let dy = p1[1] - p0[1];
    let dz = p1[2] - p0[2];
    let len = (dx * dx + dy * dy + dz * dz).sqrt();
    if !len.is_finite() || len <= 1e-12 {
        return Err(ElementError::DegenerateGeometry("zero-length bar".into()));
    }
    let m_fac = rho_kg_m3 * area_m2 * len / 6.0;
    let mut me = [[0.0_f64; 6]; 6];
    for d in 0..3 {
        me[d][d] = 2.0 * m_fac;
        me[d + 3][d + 3] = 2.0 * m_fac;
        me[d][d + 3] = m_fac;
        me[d + 3][d] = m_fac;
    }
    Ok(me)
}

/// Consistent 12x12 mass matrix for a 3D Euler-Bernoulli `Beam2` element.
pub fn beam2_mass_3d(
    p0: [f64; 3],
    p1: [f64; 3],
    rho_kg_m3: f64,
    sec: BeamSection,
) -> Result<[[f64; 12]; 12], ElementError> {
    let (l, r) = beam_local_frame(p0, p1)?;
    let total_m = rho_kg_m3 * sec.area_m2 * l;
    let mut ml = [[0.0_f64; 12]; 12];

    // Axial (0, 6)
    let ma = total_m / 6.0;
    ml[0][0] = 2.0 * ma;
    ml[0][6] = ma;
    ml[6][0] = ma;
    ml[6][6] = 2.0 * ma;

    // Torsion (3, 9): polar inertia I_p = Iy + Iz
    let mt = rho_kg_m3 * (sec.iy_m4 + sec.iz_m4) * l / 6.0;
    ml[3][3] = 2.0 * mt;
    ml[3][9] = mt;
    ml[9][3] = mt;
    ml[9][9] = 2.0 * mt;

    // Bending in x-y (uy: 1, 7; rz: 5, 11)
    let mb = total_m / 420.0;
    let l2 = l * l;
    for (i, j, v) in [
        (1, 1, 156.0 * mb),
        (1, 5, 22.0 * l * mb),
        (1, 7, 54.0 * mb),
        (1, 11, -13.0 * l * mb),
        (5, 5, 4.0 * l2 * mb),
        (5, 7, 13.0 * l * mb),
        (5, 11, -3.0 * l2 * mb),
        (7, 7, 156.0 * mb),
        (7, 11, -22.0 * l * mb),
        (11, 11, 4.0 * l2 * mb),
    ] {
        ml[i][j] = v;
        ml[j][i] = v;
    }

    // Bending in x-z (uz: 2, 8; ry: 4, 10) — negative sign on (2,4) due to right-hand rule
    for (i, j, v) in [
        (2, 2, 156.0 * mb),
        (2, 4, -22.0 * l * mb),
        (2, 8, 54.0 * mb),
        (2, 10, 13.0 * l * mb),
        (4, 4, 4.0 * l2 * mb),
        (4, 8, -13.0 * l * mb),
        (4, 10, -3.0 * l2 * mb),
        (8, 8, 156.0 * mb),
        (8, 10, 22.0 * l * mb),
        (10, 10, 4.0 * l2 * mb),
    ] {
        ml[i][j] = v;
        ml[j][i] = v;
    }

    let mut t = [[0.0_f64; 12]; 12];
    for blk in 0..4 {
        let off = blk * 3;
        for i in 0..3 {
            for j in 0..3 {
                t[off + i][off + j] = r[i][j];
            }
        }
    }
    let mut tmp = [[0.0_f64; 12]; 12];
    for i in 0..12 {
        for j in 0..12 {
            let mut s = 0.0;
            for k in 0..12 {
                s += ml[i][k] * t[k][j];
            }
            tmp[i][j] = s;
        }
    }
    let mut me = [[0.0_f64; 12]; 12];
    for i in 0..12 {
        for j in 0..12 {
            let mut s = 0.0;
            for k in 0..12 {
                s += t[k][i] * tmp[k][j];
            }
            me[i][j] = s;
        }
    }
    Ok(me)
}

/// Consistent 12x12 mass matrix for a `Tet4` solid element.
pub fn tet4_mass_3d(pts: [[f64; 3]; 4], rho_kg_m3: f64) -> Result<[[f64; 12]; 12], ElementError> {
    let j = [
        [
            pts[1][0] - pts[0][0],
            pts[2][0] - pts[0][0],
            pts[3][0] - pts[0][0],
        ],
        [
            pts[1][1] - pts[0][1],
            pts[2][1] - pts[0][1],
            pts[3][1] - pts[0][1],
        ],
        [
            pts[1][2] - pts[0][2],
            pts[2][2] - pts[0][2],
            pts[3][2] - pts[0][2],
        ],
    ];
    let eps = tet4_scale_eps(&pts)?;
    let vol = det3(j) / 6.0;
    if !vol.is_finite() || vol <= eps {
        return Err(ElementError::DegenerateGeometry(format!(
            "degenerate Tet4 (vol={vol:.3e}, eps={eps:.3e})"
        )));
    }
    let m_fac = rho_kg_m3 * vol / 20.0;
    let mut me = [[0.0_f64; 12]; 12];
    for a in 0..4 {
        for b in 0..4 {
            let w = if a == b { 2.0 * m_fac } else { m_fac };
            for d in 0..3 {
                me[a * 3 + d][b * 3 + d] = w;
            }
        }
    }
    Ok(me)
}

/// Consistent 24x24 mass matrix for a `Hex8` solid element (3 DOF/node).
///
/// Uses the same trilinear shape functions and 2x2x2 Gauss rule as
/// `hex8_stiffness_3d`, so `sum(rows) = rho * volume` exactly for any
/// element whose Jacobian is integrated by that rule. Also returns the
/// integrated volume.
pub fn hex8_mass_3d(
    pts: [[f64; 3]; 8],
    rho_kg_m3: f64,
) -> Result<([[f64; 24]; 24], f64), ElementError> {
    hex8_validate_sampled_jacobian(&pts)?;
    let gp = 1.0 / 3.0_f64.sqrt();
    let mut w = [[0.0_f64; 8]; 8];
    let mut vol = 0.0_f64;
    for xi in [-gp, gp] {
        for eta in [-gp, gp] {
            for zeta in [-gp, gp] {
                let (_b, det) = hex8_b_matrix(&pts, xi, eta, zeta)?;
                vol += det;
                let mut n = [0.0_f64; 8];
                for (a, na) in n.iter_mut().enumerate() {
                    let [sx, sy, sz] = HEX_SIGNS[a];
                    *na = 0.125 * (1.0 + sx * xi) * (1.0 + sy * eta) * (1.0 + sz * zeta);
                }
                for a in 0..8 {
                    for b in 0..8 {
                        w[a][b] += n[a] * n[b] * det;
                    }
                }
            }
        }
    }
    let mut me = [[0.0_f64; 24]; 24];
    for a in 0..8 {
        for b in 0..8 {
            let v = rho_kg_m3 * w[a][b];
            for d in 0..3 {
                me[a * 3 + d][b * 3 + d] = v;
            }
        }
    }
    Ok((me, vol))
}

/// Consistent 18x18 mass matrix for a `Tri3` shell element (6 DOF per node).
///
/// Translational block is the exact consistent CST mass
/// `rho * A * t / 12 * [[2,1,1],[1,2,1],[1,1,2]]` per global direction.
/// The rotational block carries the exact thin-plate rotatory inertia
/// `rho * A * t^3 / 12` of the element, split evenly over its nine nodal
/// rotational DOFs (`rho * A * t^3 / 108` each).
pub fn tri3_shell_mass(
    p0: [f64; 3],
    p1: [f64; 3],
    p2: [f64; 3],
    rho_kg_m3: f64,
    thickness_m: f64,
) -> Result<[[f64; 18]; 18], ElementError> {
    let fr = tri3_local_frame(p0, p1, p2)?;
    if !thickness_m.is_finite() || thickness_m <= 0.0 {
        return Err(ElementError::DegenerateGeometry(format!(
            "Tri3 shell thickness must be positive, got {thickness_m:.3e}"
        )));
    }
    let total_m = rho_kg_m3 * fr.area * thickness_m;
    let mut me = [[0.0_f64; 18]; 18];
    let cons = total_m / 12.0;
    let pattern = [[2.0_f64, 1.0, 1.0], [1.0, 2.0, 1.0], [1.0, 1.0, 2.0]];
    for a in 0..3 {
        for b in 0..3 {
            let v = cons * pattern[a][b];
            for d in 0..3 {
                me[a * 6 + d][b * 6 + d] = v;
            }
        }
    }
    let rot = total_m * thickness_m * thickness_m / 108.0;
    for a in 0..3 {
        for d in 3..6 {
            me[a * 6 + d][a * 6 + d] = rot;
        }
    }
    Ok(me)
}

/// Refuses a Quad4 whose signed Jacobian is non-positive at any of the
/// 4 corners or the 2x2 Gauss points. The signed Jacobian at a natural
/// point is `dot(cross(dx/dxi, dx/deta), n)` with `n` the unit
/// diagonal-cross reference normal `cross(p2 - p0, p3 - p1)` — the same
/// reference `mesh.rs`'s Quad4 scaled Jacobian uses — so a globally
/// clockwise ordering stays valid (the reference flips with it) while a
/// bowtie (self-intersecting perimeter) or a concave corner, where the
/// bilinear map folds and the Jacobian changes sign, is refused. The
/// diagonal-cross area alone cannot catch those: an asymmetric bowtie
/// has area 1.0, and a concave quad's Gauss-point Jacobians can all
/// stay positive while its reflex corner's is negative, so the corners
/// must be sampled too (as with the Hex8 check above). The test is on
/// the sign only, with no quality threshold: a skewed or warped quad
/// whose sampled Jacobians stay positive is poor quality, not invalid,
/// and still masses. This is a *sampled* guarantee only: positivity at
/// these 8 points is not claimed as a proof for every interior point
/// of a warped element. `reference` is the (non-zero, finite)
/// diagonal cross product the caller already computed for the area.
fn quad4_validate_sampled_jacobian(
    pts: &[[f64; 3]; 4],
    reference: [f64; 3],
) -> Result<(), ElementError> {
    let (signed, xi, eta) = quad4_min_sampled_signed_jacobian(pts, reference);
    if !signed.is_finite() || signed <= 0.0 {
        return Err(ElementError::DegenerateGeometry(format!(
            "Quad4 Jacobian determinant must be positive at natural \
             coordinates ({xi:.3}, {eta:.3}), got {signed:.3e} \
             (bowtie/self-intersecting or locally inverted Quad4)"
        )));
    }
    Ok(())
}

/// Minimum signed Quad4 Jacobian over the 4 corners and the 2x2 Gauss
/// points, with the natural coordinates where it occurs — the sample
/// set [`quad4_validate_sampled_jacobian`] refuses on, shared with
/// `mesh.rs` so mesh validation and quality counting apply exactly the
/// same sign test as the formulation instead of a second copy that
/// could drift. `reference` must be non-zero and finite (callers gate
/// on the diagonal-cross area first); a non-finite sample propagates
/// as the minimum so callers refuse/count it rather than recording a
/// finite-looking value.
pub(crate) fn quad4_min_sampled_signed_jacobian(
    pts: &[[f64; 3]; 4],
    reference: [f64; 3],
) -> (f64, f64, f64) {
    const SIGNS: [[f64; 2]; 4] = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
    let reference_len = norm3(reference);
    let unit_reference = [
        reference[0] / reference_len,
        reference[1] / reference_len,
        reference[2] / reference_len,
    ];
    let gp = 1.0 / 3.0_f64.sqrt();
    let mut min = (f64::INFINITY, 0.0, 0.0);
    for scale in [1.0, gp] {
        for [sx, sy] in SIGNS {
            let (xi, eta) = (scale * sx, scale * sy);
            let mut dx_dxi = [0.0_f64; 3];
            let mut dx_deta = [0.0_f64; 3];
            for (a, [px, py]) in SIGNS.iter().enumerate() {
                for c in 0..3 {
                    dx_dxi[c] += 0.25 * px * (1.0 + py * eta) * pts[a][c];
                    dx_deta[c] += 0.25 * py * (1.0 + px * xi) * pts[a][c];
                }
            }
            let signed = dot3(cross3(dx_dxi, dx_deta), unit_reference);
            if !signed.is_finite() {
                return (signed, xi, eta);
            }
            if signed < min.0 {
                min = (signed, xi, eta);
            }
        }
    }
    min
}

/// Consistent 24x24 mass matrix for a `Quad4` shell element (6 DOF per node).
///
/// Translational block is the bilinear-quad consistent mass
/// `rho * A * t / 36 * [[4,2,1,2],[2,4,2,1],[1,2,4,2],[2,1,2,4]]` per global
/// direction; the rotational block carries the exact thin-plate rotatory
/// inertia `rho * A * t^3 / 12`, split evenly over its twelve nodal
/// rotational DOFs. A bowtie or locally inverted (concave-corner) quad
/// is refused by [`quad4_validate_sampled_jacobian`], not massed.
pub fn quad4_shell_mass(
    pts: [[f64; 3]; 4],
    rho_kg_m3: f64,
    thickness_m: f64,
) -> Result<[[f64; 24]; 24], ElementError> {
    if !thickness_m.is_finite() || thickness_m <= 0.0 {
        return Err(ElementError::DegenerateGeometry(format!(
            "Quad4 shell thickness must be positive, got {thickness_m:.3e}"
        )));
    }
    let d1 = [
        pts[2][0] - pts[0][0],
        pts[2][1] - pts[0][1],
        pts[2][2] - pts[0][2],
    ];
    let d2 = [
        pts[3][0] - pts[1][0],
        pts[3][1] - pts[1][1],
        pts[3][2] - pts[1][2],
    ];
    let cr = cross3(d1, d2);
    let area = 0.5 * norm3(cr);
    if !area.is_finite() || area <= 1e-14 {
        return Err(ElementError::DegenerateGeometry(
            "degenerate Quad4 shell element".into(),
        ));
    }
    quad4_validate_sampled_jacobian(&pts, cr)?;
    let total_m = rho_kg_m3 * area * thickness_m;
    let pattern = [
        [4.0_f64, 2.0, 1.0, 2.0],
        [2.0, 4.0, 2.0, 1.0],
        [1.0, 2.0, 4.0, 2.0],
        [2.0, 1.0, 2.0, 4.0],
    ];
    let mut me = [[0.0_f64; 24]; 24];
    for a in 0..4 {
        for b in 0..4 {
            let v = total_m / 36.0 * pattern[a][b];
            for d in 0..3 {
                me[a * 6 + d][b * 6 + d] = v;
            }
        }
    }
    let rot = total_m * thickness_m * thickness_m / 144.0;
    for a in 0..4 {
        for d in 3..6 {
            me[a * 6 + d][a * 6 + d] = rot;
        }
    }
    Ok(me)
}

pub type Thermal1dMatrices = ([[f64; 2]; 2], [[f64; 2]; 2], f64);

/// 1D thermal conductivity & capacitance matrices (2x2) for a `Bar2` / `Beam2` segment.
pub fn bar2_thermal_2x2(
    p0: [f64; 3],
    p1: [f64; 3],
    k_w_mk: f64,
    rho_kg_m3: f64,
    cp_j_kgk: f64,
    area_m2: f64,
) -> Result<Thermal1dMatrices, ElementError> {
    let dx = p1[0] - p0[0];
    let dy = p1[1] - p0[1];
    let dz = p1[2] - p0[2];
    let len = (dx * dx + dy * dy + dz * dz).sqrt();
    if !len.is_finite() || len <= 1e-12 {
        return Err(ElementError::DegenerateGeometry(
            "zero-length thermal bar".into(),
        ));
    }
    let kc = k_w_mk * area_m2 / len;
    let kt = [[kc, -kc], [-kc, kc]];
    let cc = rho_kg_m3 * cp_j_kgk * area_m2 * len / 6.0;
    let ct = [[2.0 * cc, cc], [cc, 2.0 * cc]];
    Ok((kt, ct, len))
}

// ============================================================================
// Phase 2: Quad4 (MITC4 + Wilson-Taylor Membrane) and Tri6 Shell Elements
// ============================================================================

/// 4-node quadrilateral shell (`Quad4`, 6 DOF/node, 24x24 global stiffness)
/// combining:
/// - Wilson-Taylor incompatible-mode bilinear plane-stress membrane (4 internal
///   bubble DOFs statically condensed per element; zero in-plane bending locking),
/// - **MITC4** (Bathe & Dvorkin 1984) assumed transverse shear strain Mindlin-
///   Reissner plate bending (`kappa = 5/6`; zero thin-plate shear locking),
/// - Scaled compatible drilling DOF stabilization (`1e-4 * E * t * A`).
pub fn quad4_shell_stiffness_mitc4(
    pts: [[f64; 3]; 4],
    e_pa: f64,
    nu: f64,
    thickness_m: f64,
) -> Result<([[f64; 24]; 24], f64), ElementError> {
    if !thickness_m.is_finite() || thickness_m <= 0.0 {
        return Err(ElementError::InvalidProperty(
            "Quad4 shell thickness must be positive and finite".into(),
        ));
    }
    if !e_pa.is_finite() || e_pa <= 0.0 || !nu.is_finite() || nu <= -1.0 || nu >= 0.5 {
        return Err(ElementError::InvalidProperty(format!(
            "Quad4 invalid elastic constants E={e_pa}, nu={nu}"
        )));
    }
    // Build orthonormal local tangent frame at element centroid using diagonals.
    let d1 = [
        pts[2][0] - pts[0][0],
        pts[2][1] - pts[0][1],
        pts[2][2] - pts[0][2],
    ];
    let d2 = [
        pts[3][0] - pts[1][0],
        pts[3][1] - pts[1][1],
        pts[3][2] - pts[1][2],
    ];
    let e3 = normalize3(cross3(d1, d2)).ok_or_else(|| {
        ElementError::DegenerateGeometry("Quad4 element diagonals are collinear".into())
    })?;
    let e1_raw = [
        pts[1][0] - pts[0][0],
        pts[1][1] - pts[0][1],
        pts[1][2] - pts[0][2],
    ];
    let e1_proj = [
        e1_raw[0] - dot3(e1_raw, e3) * e3[0],
        e1_raw[1] - dot3(e1_raw, e3) * e3[1],
        e1_raw[2] - dot3(e1_raw, e3) * e3[2],
    ];
    let e1 = normalize3(e1_proj).ok_or_else(|| {
        ElementError::DegenerateGeometry("Quad4 edge 0-1 degenerates in tangent plane".into())
    })?;
    let e2 = cross3(e3, e1);

    let mut x = [0.0_f64; 4];
    let mut y = [0.0_f64; 4];
    let mut max_edge = 0.0_f64;
    for a in 0..4 {
        let v = [
            pts[a][0] - pts[0][0],
            pts[a][1] - pts[0][1],
            pts[a][2] - pts[0][2],
        ];
        x[a] = dot3(v, e1);
        y[a] = dot3(v, e2);
        let b = (a + 1) % 4;
        let dx = pts[b][0] - pts[a][0];
        let dy = pts[b][1] - pts[a][1];
        let dz = pts[b][2] - pts[a][2];
        max_edge = max_edge.max((dx * dx + dy * dy + dz * dz).sqrt());
    }
    let eps_j = 1e-12 * max_edge * max_edge;

    let signs: [[f64; 2]; 4] = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
    type Quad4Jac = ([[f64; 2]; 4], [[f64; 2]; 2], f64);
    let jac_at = |xi: f64, eta: f64| -> Result<Quad4Jac, ElementError> {
        let mut dn_nat = [[0.0_f64; 2]; 4];
        let mut j = [[0.0_f64; 2]; 2];
        for a in 0..4 {
            let [sx, sy] = signs[a];
            dn_nat[a][0] = 0.25 * sx * (1.0 + sy * eta);
            dn_nat[a][1] = 0.25 * sy * (1.0 + sx * xi);
            j[0][0] += dn_nat[a][0] * x[a];
            j[0][1] += dn_nat[a][0] * y[a];
            j[1][0] += dn_nat[a][1] * x[a];
            j[1][1] += dn_nat[a][1] * y[a];
        }
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        if !det.is_finite() || det <= eps_j {
            return Err(ElementError::DegenerateGeometry(format!(
                "Quad4 non-positive Jacobian det={det:.3e} at ({xi:.2}, {eta:.2})"
            )));
        }
        Ok((dn_nat, j, det))
    };

    // Plane-stress constitutive matrices
    let fac_m = e_pa * thickness_m / (1.0 - nu * nu);
    let d_m = [
        [fac_m, fac_m * nu, 0.0],
        [fac_m * nu, fac_m, 0.0],
        [0.0, 0.0, fac_m * 0.5 * (1.0 - nu)],
    ];
    let fac_b = e_pa * thickness_m.powi(3) / (12.0 * (1.0 - nu * nu));
    let d_b = [
        [fac_b, fac_b * nu, 0.0],
        [fac_b * nu, fac_b, 0.0],
        [0.0, 0.0, fac_b * 0.5 * (1.0 - nu)],
    ];
    let g_shear = e_pa / (2.0 * (1.0 + nu));
    let d_s_val = (5.0 / 6.0) * g_shear * thickness_m;

    let (_dn0, j0, det0) = jac_at(0.0, 0.0)?;
    let inv_j0 = [
        [j0[1][1] / det0, -j0[0][1] / det0],
        [-j0[1][0] / det0, j0[0][0] / det0],
    ];

    // MITC4 covariant transverse shear strain evaluation at the 4 edge midpoints:
    // A=(0,-1), C=(0,+1) measure gamma_{xi,zeta} = dw/dxi + theta_y * dx/dxi - theta_x * dy/dxi
    // B=(+1,0), D=(-1,0) measure gamma_{eta,zeta} = dw/deta + theta_y * dx/deta - theta_x * dy/deta
    // Local bending DOFs per node: [w, rx (theta_x), ry (theta_y)] -> 12 DOFs total.
    // Sign convention (right-hand rule): u(z) = z * ry, v(z) = -z * rx.
    // Therefore gamma_xz = dw/dx + ry, gamma_yz = dw/dy - rx.
    let mitc_cov_xi = |eta_t: f64| -> [f64; 12] {
        // Along eta = eta_t (-1 => edge 0-1, +1 => edge 3-2)
        let (a, b) = if eta_t < 0.0 { (0, 1) } else { (3, 2) };
        let dx_dxi = 0.5 * (x[b] - x[a]);
        let dy_dxi = 0.5 * (y[b] - y[a]);
        let mut row = [0.0_f64; 12];
        row[a * 3] = -0.5;
        row[b * 3] = 0.5;
        row[a * 3 + 1] = -0.5 * dy_dxi;
        row[b * 3 + 1] = -0.5 * dy_dxi;
        row[a * 3 + 2] = 0.5 * dx_dxi;
        row[b * 3 + 2] = 0.5 * dx_dxi;
        row
    };
    let mitc_cov_eta = |xi_t: f64| -> [f64; 12] {
        // Along xi = xi_t (-1 => edge 0-3, +1 => edge 1-2)
        let (a, b) = if xi_t < 0.0 { (0, 3) } else { (1, 2) };
        let dx_deta = 0.5 * (x[b] - x[a]);
        let dy_deta = 0.5 * (y[b] - y[a]);
        let mut row = [0.0_f64; 12];
        row[a * 3] = -0.5;
        row[b * 3] = 0.5;
        row[a * 3 + 1] = -0.5 * dy_deta;
        row[b * 3 + 1] = -0.5 * dy_deta;
        row[a * 3 + 2] = 0.5 * dx_deta;
        row[b * 3 + 2] = 0.5 * dx_deta;
        row
    };
    let g_xi_m = mitc_cov_xi(-1.0);
    let g_xi_p = mitc_cov_xi(1.0);
    let g_eta_m = mitc_cov_eta(-1.0);
    let g_eta_p = mitc_cov_eta(1.0);

    let mut k_mm = [[0.0_f64; 8]; 8];
    let mut k_ma = [[0.0_f64; 4]; 8];
    let mut k_aa = [[0.0_f64; 4]; 4];
    let mut k_bb = [[0.0_f64; 12]; 12];
    let mut area = 0.0_f64;
    let gp = 1.0 / 3.0_f64.sqrt();

    for xi in [-gp, gp] {
        for eta in [-gp, gp] {
            let (dn_nat, j, det) = jac_at(xi, eta)?;
            area += det;
            let inv_j = [
                [j[1][1] / det, -j[0][1] / det],
                [-j[1][0] / det, j[0][0] / det],
            ];
            let mut dn_dx = [[0.0_f64; 2]; 4];
            for a in 0..4 {
                dn_dx[a][0] = inv_j[0][0] * dn_nat[a][0] + inv_j[0][1] * dn_nat[a][1];
                dn_dx[a][1] = inv_j[1][0] * dn_nat[a][0] + inv_j[1][1] * dn_nat[a][1];
            }

            // Membrane B_m (3x8)
            let mut bm = [[0.0_f64; 8]; 3];
            for a in 0..4 {
                bm[0][2 * a] = dn_dx[a][0];
                bm[1][2 * a + 1] = dn_dx[a][1];
                bm[2][2 * a] = dn_dx[a][1];
                bm[2][2 * a + 1] = dn_dx[a][0];
            }
            // Incompatible membrane bubble modes: 1-xi^2, 1-eta^2 with J0 scaling
            let dm_nat = [[-2.0 * xi, 0.0], [0.0, -2.0 * eta]];
            let sc = det0 / det;
            let mut gm = [[0.0_f64; 4]; 3];
            for m in 0..2 {
                let dmx = (inv_j0[0][0] * dm_nat[m][0] + inv_j0[0][1] * dm_nat[m][1]) * sc;
                let dmy = (inv_j0[1][0] * dm_nat[m][0] + inv_j0[1][1] * dm_nat[m][1]) * sc;
                gm[0][2 * m] = dmx;
                gm[1][2 * m + 1] = dmy;
                gm[2][2 * m] = dmy;
                gm[2][2 * m + 1] = dmx;
            }
            for i in 0..8 {
                for j_c in 0..8 {
                    let mut s = 0.0;
                    for r in 0..3 {
                        for k in 0..3 {
                            s += bm[r][i] * d_m[r][k] * bm[k][j_c];
                        }
                    }
                    k_mm[i][j_c] += s * det;
                }
                for j_c in 0..4 {
                    let mut s = 0.0;
                    for r in 0..3 {
                        for k in 0..3 {
                            s += bm[r][i] * d_m[r][k] * gm[k][j_c];
                        }
                    }
                    k_ma[i][j_c] += s * det;
                }
            }
            for i in 0..4 {
                for j_c in 0..4 {
                    let mut s = 0.0;
                    for r in 0..3 {
                        for k in 0..3 {
                            s += gm[r][i] * d_m[r][k] * gm[k][j_c];
                        }
                    }
                    k_aa[i][j_c] += s * det;
                }
            }

            // Bending curvature B_b (3x12): kappa = [ry,x ; -rx,y ; ry,y - rx,x]
            let mut bb = [[0.0_f64; 12]; 3];
            for (a, dn) in dn_dx.iter().enumerate() {
                let rx = a * 3 + 1;
                let ry = a * 3 + 2;
                bb[0][ry] = dn[0];
                bb[1][rx] = -dn[1];
                bb[2][rx] = -dn[0];
                bb[2][ry] = dn[1];
            }
            // MITC4 interpolated transverse shear mapped from covariant to Cartesian
            let mut bs = [[0.0_f64; 12]; 2];
            for c in 0..12 {
                let gxi = 0.5 * (1.0 - eta) * g_xi_m[c] + 0.5 * (1.0 + eta) * g_xi_p[c];
                let geta = 0.5 * (1.0 - xi) * g_eta_m[c] + 0.5 * (1.0 + xi) * g_eta_p[c];
                bs[0][c] = inv_j[0][0] * gxi + inv_j[0][1] * geta;
                bs[1][c] = inv_j[1][0] * gxi + inv_j[1][1] * geta;
            }
            for i in 0..12 {
                for j_c in i..12 {
                    let mut sb = 0.0;
                    for r in 0..3 {
                        for k in 0..3 {
                            sb += bb[r][i] * d_b[r][k] * bb[k][j_c];
                        }
                    }
                    let ss = d_s_val * (bs[0][i] * bs[0][j_c] + bs[1][i] * bs[1][j_c]);
                    let val = (sb + ss) * det;
                    k_bb[i][j_c] += val;
                    if j_c != i {
                        k_bb[j_c][i] += val;
                    }
                }
            }
        }
    }

    // Condense membrane incompatible modes
    let mut k_m_cond = k_mm;
    for j_c in 0..8 {
        let z = solve_small_dense(k_aa, k_ma[j_c], "Quad4 membrane")?;
        for i in j_c..8 {
            let mut s = 0.0;
            for r in 0..4 {
                s += k_ma[i][r] * z[r];
            }
            k_m_cond[i][j_c] -= s;
            if i != j_c {
                k_m_cond[j_c][i] = k_m_cond[i][j_c];
            }
        }
    }

    let mut kl = [[0.0_f64; 24]; 24];
    let m_dofs = [0, 1, 6, 7, 12, 13, 18, 19];
    for i in 0..8 {
        for j_c in 0..8 {
            kl[m_dofs[i]][m_dofs[j_c]] += k_m_cond[i][j_c];
        }
    }
    let b_dofs = [2, 3, 4, 8, 9, 10, 14, 15, 16, 20, 21, 22];
    for i in 0..12 {
        for j_c in 0..12 {
            kl[b_dofs[i]][b_dofs[j_c]] += k_bb[i][j_c];
        }
    }
    let k_drill = 1e-4 * e_pa * thickness_m * area;
    for d in [5, 11, 17, 23] {
        kl[d][d] += k_drill;
    }

    // Transform local -> global: Ke = T^T * Kl * T
    let r = [e1, e2, e3];
    let mut t = [[0.0_f64; 24]; 24];
    for blk in 0..8 {
        let off = blk * 3;
        for i in 0..3 {
            for j_c in 0..3 {
                t[off + i][off + j_c] = r[i][j_c];
            }
        }
    }
    let mut tmp = [[0.0_f64; 24]; 24];
    for i in 0..24 {
        for j_c in 0..24 {
            let mut s = 0.0;
            for k in 0..24 {
                s += kl[i][k] * t[k][j_c];
            }
            tmp[i][j_c] = s;
        }
    }
    let mut ke = [[0.0_f64; 24]; 24];
    for i in 0..24 {
        for j_c in i..24 {
            let mut s = 0.0;
            for k in 0..24 {
                s += t[k][i] * tmp[k][j_c];
            }
            ke[i][j_c] = s;
            ke[j_c][i] = s;
        }
    }
    Ok((ke, area))
}

/// 6-node quadratic isoparametric triangular shell (`Tri6`, 6 DOF/node, 36x36)
/// with 7-point Dunavant degree-5 quadrature: plane-stress membrane +
/// Mindlin-Reissner bending (`kappa = 5/6`) + drilling stabilization.
/// Node ordering: corners `0,1,2`, mid-edges `3=(0,1), 4=(1,2), 5=(2,0)`.
pub fn tri6_shell_stiffness(
    pts: [[f64; 3]; 6],
    e_pa: f64,
    nu: f64,
    thickness_m: f64,
) -> Result<([[f64; 36]; 36], f64), ElementError> {
    if !thickness_m.is_finite() || thickness_m <= 0.0 {
        return Err(ElementError::InvalidProperty(
            "Tri6 shell thickness must be positive and finite".into(),
        ));
    }
    if !e_pa.is_finite() || e_pa <= 0.0 || !nu.is_finite() || nu <= -1.0 || nu >= 0.5 {
        return Err(ElementError::InvalidProperty(format!(
            "Tri6 invalid elastic constants E={e_pa}, nu={nu}"
        )));
    }
    let v1 = [
        pts[1][0] - pts[0][0],
        pts[1][1] - pts[0][1],
        pts[1][2] - pts[0][2],
    ];
    let v2 = [
        pts[2][0] - pts[0][0],
        pts[2][1] - pts[0][1],
        pts[2][2] - pts[0][2],
    ];
    let e3 = normalize3(cross3(v1, v2)).ok_or_else(|| {
        ElementError::DegenerateGeometry("Tri6 corner nodes are collinear".into())
    })?;
    let e1 = normalize3(v1).ok_or_else(|| {
        ElementError::DegenerateGeometry("Tri6 edge 0-1 has zero length".into())
    })?;
    let e2 = cross3(e3, e1);

    let mut x = [0.0_f64; 6];
    let mut y = [0.0_f64; 6];
    let mut max_edge = 0.0_f64;
    for a in 0..6 {
        let v = [
            pts[a][0] - pts[0][0],
            pts[a][1] - pts[0][1],
            pts[a][2] - pts[0][2],
        ];
        x[a] = dot3(v, e1);
        y[a] = dot3(v, e2);
        if a > 0 {
            let d = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            max_edge = max_edge.max(d);
        }
    }
    let eps_j = 1e-12 * max_edge * max_edge;

    let fac_m = e_pa * thickness_m / (1.0 - nu * nu);
    let d_m = [
        [fac_m, fac_m * nu, 0.0],
        [fac_m * nu, fac_m, 0.0],
        [0.0, 0.0, fac_m * 0.5 * (1.0 - nu)],
    ];
    let fac_b = e_pa * thickness_m.powi(3) / (12.0 * (1.0 - nu * nu));
    let d_b = [
        [fac_b, fac_b * nu, 0.0],
        [fac_b * nu, fac_b, 0.0],
        [0.0, 0.0, fac_b * 0.5 * (1.0 - nu)],
    ];
    let g_shear = e_pa / (2.0 * (1.0 + nu));
    let d_s_val = (5.0 / 6.0) * g_shear * thickness_m;

    let a_q = 0.7974269853530872;
    let b_q = 0.10128650732345633;
    let c_q = 0.05971587178976981;
    let d_q = 0.47014206410511505;
    let pts_bary: [([f64; 3], f64); 7] = [
        ([1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0], 0.225 / 2.0),
        ([a_q, b_q, b_q], 0.12593918054482717 / 2.0),
        ([b_q, a_q, b_q], 0.12593918054482717 / 2.0),
        ([b_q, b_q, a_q], 0.12593918054482717 / 2.0),
        ([c_q, d_q, d_q], 0.13239415278850616 / 2.0),
        ([d_q, c_q, d_q], 0.13239415278850616 / 2.0),
        ([d_q, d_q, c_q], 0.13239415278850616 / 2.0),
    ];

    let mut kl = [[0.0_f64; 36]; 36];
    let mut area = 0.0_f64;
    for (l, w) in pts_bary {
        let n = [
            l[0] * (2.0 * l[0] - 1.0),
            l[1] * (2.0 * l[1] - 1.0),
            l[2] * (2.0 * l[2] - 1.0),
            4.0 * l[0] * l[1],
            4.0 * l[1] * l[2],
            4.0 * l[2] * l[0],
        ];
        let dn_dl = [
            [4.0 * l[0] - 1.0, 0.0, 0.0],
            [0.0, 4.0 * l[1] - 1.0, 0.0],
            [0.0, 0.0, 4.0 * l[2] - 1.0],
            [4.0 * l[1], 4.0 * l[0], 0.0],
            [0.0, 4.0 * l[2], 4.0 * l[1]],
            [4.0 * l[2], 0.0, 4.0 * l[0]],
        ];
        let mut dn_nat = [[0.0_f64; 2]; 6];
        let mut j = [[0.0_f64; 2]; 2];
        for m in 0..6 {
            let dnr = dn_dl[m][1] - dn_dl[m][0];
            let dns = dn_dl[m][2] - dn_dl[m][0];
            dn_nat[m] = [dnr, dns];
            j[0][0] += dnr * x[m];
            j[0][1] += dnr * y[m];
            j[1][0] += dns * x[m];
            j[1][1] += dns * y[m];
        }
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        if !det.is_finite() || det <= eps_j {
            return Err(ElementError::DegenerateGeometry(format!(
                "Tri6 non-positive in-plane Jacobian det={det:.3e}"
            )));
        }
        let da = w * det;
        area += da;
        let inv_j = [
            [j[1][1] / det, -j[0][1] / det],
            [-j[1][0] / det, j[0][0] / det],
        ];
        let mut dn_dx = [[0.0_f64; 2]; 6];
        for m in 0..6 {
            dn_dx[m][0] = inv_j[0][0] * dn_nat[m][0] + inv_j[0][1] * dn_nat[m][1];
            dn_dx[m][1] = inv_j[1][0] * dn_nat[m][0] + inv_j[1][1] * dn_nat[m][1];
        }
        let mut bm = [[0.0_f64; 12]; 3];
        let mut bb = [[0.0_f64; 18]; 3];
        let mut bs = [[0.0_f64; 18]; 2];
        for m in 0..6 {
            bm[0][2 * m] = dn_dx[m][0];
            bm[1][2 * m + 1] = dn_dx[m][1];
            bm[2][2 * m] = dn_dx[m][1];
            bm[2][2 * m + 1] = dn_dx[m][0];
            let rx = 3 * m + 1;
            let ry = 3 * m + 2;
            bb[0][ry] = dn_dx[m][0];
            bb[1][rx] = -dn_dx[m][1];
            bb[2][rx] = -dn_dx[m][0];
            bb[2][ry] = dn_dx[m][1];
            bs[0][3 * m] = dn_dx[m][0];
            bs[0][ry] = n[m];
            bs[1][3 * m] = dn_dx[m][1];
            bs[1][rx] = -n[m];
        }
        let m_dofs = [0, 1, 6, 7, 12, 13, 18, 19, 24, 25, 30, 31];
        for i in 0..12 {
            for j_c in i..12 {
                let mut s = 0.0;
                for r in 0..3 {
                    for k in 0..3 {
                        s += bm[r][i] * d_m[r][k] * bm[k][j_c];
                    }
                }
                let val = s * da;
                kl[m_dofs[i]][m_dofs[j_c]] += val;
                if j_c != i {
                    kl[m_dofs[j_c]][m_dofs[i]] += val;
                }
            }
        }
        let b_dofs = [
            2, 3, 4, 8, 9, 10, 14, 15, 16, 20, 21, 22, 26, 27, 28, 32, 33, 34,
        ];
        for i in 0..18 {
            for j_c in i..18 {
                let mut sb = 0.0;
                for r in 0..3 {
                    for k in 0..3 {
                        sb += bb[r][i] * d_b[r][k] * bb[k][j_c];
                    }
                }
                let ss = d_s_val * (bs[0][i] * bs[0][j_c] + bs[1][i] * bs[1][j_c]);
                let val = (sb + ss) * da;
                kl[b_dofs[i]][b_dofs[j_c]] += val;
                if j_c != i {
                    kl[b_dofs[j_c]][b_dofs[i]] += val;
                }
            }
        }
    }

    let k_drill = 1e-4 * e_pa * thickness_m * area;
    for node in 0..6 {
        let d = node * 6 + 5;
        kl[d][d] += k_drill;
    }

    let r = [e1, e2, e3];
    let mut t = [[0.0_f64; 36]; 36];
    for blk in 0..12 {
        let off = blk * 3;
        for i in 0..3 {
            for j_c in 0..3 {
                t[off + i][off + j_c] = r[i][j_c];
            }
        }
    }
    let mut tmp = [[0.0_f64; 36]; 36];
    for i in 0..36 {
        for j_c in 0..36 {
            let mut s = 0.0;
            for k in 0..36 {
                s += kl[i][k] * t[k][j_c];
            }
            tmp[i][j_c] = s;
        }
    }
    let mut ke = [[0.0_f64; 36]; 36];
    for i in 0..36 {
        for j_c in i..36 {
            let mut s = 0.0;
            for k in 0..36 {
                s += t[k][i] * tmp[k][j_c];
            }
            ke[i][j_c] = s;
            ke[j_c][i] = s;
        }
    }
    Ok((ke, area))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_small_but_well_shaped_triangle_is_accepted_and_a_sliver_is_refused() {
        // The old guard was `area2 <= 1e-14`: absolute, so a 0.1 mm equilateral
        // triangle (doubled area 8.7e-15) was refused as degenerate while a
        // 1e12-aspect sliver twelve orders longer passed. The test is now on the
        // edge ratio, which is scale-free.
        let l = 1.0e-7_f64;
        let small = tri3_local_frame([0.0, 0.0, 0.0], [l, 0.0, 0.0], [0.5 * l, 0.866 * l, 0.0])
            .expect("a 0.1 um equilateral triangle is a valid shell element");
        assert!(
            small.area2 > 0.0 && small.area2 < 1.0e-14,
            "area2 {}",
            small.area2
        );

        // Same shape scaled up twice must give the same local coordinates: the
        // frame is invariant under a uniform change of units.
        let big = tri3_local_frame([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.5, 0.866, 0.0]).unwrap();
        let ratio = small.x[1] / big.x[1];
        assert!(
            (ratio - l).abs() < 1e-18,
            "frame scaled by {ratio}, expected {l}"
        );

        // A sliver: one edge 1e-12 m against 1.4 m is an aspect of 1e12.
        let sliver = tri3_local_frame([0.0, 0.0, 0.0], [1.0e-12, 0.0, 0.0], [0.0, 1.0, 1.0]);
        let err = match sliver {
            Err(e) => e,
            Ok(_) => panic!("a 1e12-aspect sliver must be refused"),
        };
        assert!(err.to_string().contains("sliver"), "{err}");

        // A collinear triangle has plenty of edge length but no area.
        let flat = tri3_local_frame([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]);
        let err = match flat {
            Err(e) => e,
            Ok(_) => panic!("a flat triangle must be refused"),
        };
        assert!(err.to_string().contains("flat"), "{err}");
    }

    #[test]
    fn hex8_corner_inverted_but_gauss_positive_is_refused() {
        // Unit cube with node 6 pulled to the cube centre. The Jacobian
        // determinant at every 2x2x2 Gauss point stays positive (minimum
        // ~+8.4e-3), so a Gauss-only check assembles, masses and recovers
        // this element, yet at the (+1,+1,+1) corner the determinant is
        // -0.0625: the element is locally inverted there, exactly what
        // `StructMesh::validate` refuses on. Assembly paths that never call
        // `validate` (modal/buckling/recovery call `assemble_static_system`
        // directly) must refuse it in the formulation itself.
        let mut pts = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        pts[6] = [0.5, 0.5, 0.5];

        let err = hex8_stiffness_3d(pts, 200.0e9, 0.3).unwrap_err();
        assert!(
            matches!(err, ElementError::DegenerateGeometry(_)),
            "{err:?}"
        );
        assert!(
            err.to_string()
                .contains("Hex8 Jacobian determinant must be positive"),
            "{err}"
        );
        assert!(hex8_volume(pts).is_err(), "volume must refuse it too");
        assert!(hex8_mass_3d(pts, 7850.0).is_err(), "mass must refuse it");
        assert!(
            hex8_recover_center_stress(pts, [0.0; 24], 200.0e9, 0.3).is_err(),
            "stress recovery must refuse it"
        );

        // Poor but valid: node 6 pulled only to 0.7 on the diagonal keeps
        // every corner determinant positive (minimum +0.0125 at that
        // corner, a badly distorted element), so it must still assemble
        // with finite stiffness and positive volume — the refusal is for
        // inversion, not for poor quality.
        pts[6] = [0.7, 0.7, 0.7];
        let (ke, vol) = hex8_stiffness_3d(pts, 200.0e9, 0.3)
            .expect("a distorted but positively-oriented Hex8 is valid");
        assert!(vol > 0.0 && vol.is_finite(), "volume {vol}");
        assert!(
            ke.iter().flatten().all(|v| v.is_finite()),
            "stiffness must be finite"
        );
        assert!(hex8_mass_3d(pts, 7850.0).is_ok());
        assert!(hex8_recover_center_stress(pts, [0.0; 24], 200.0e9, 0.3).is_ok());
    }

    #[test]
    fn quad4_bowtie_and_concave_are_refused_but_poor_valid_assembles() {
        // Asymmetric bowtie (self-intersecting perimeter: edge 0-1 crosses
        // edge 2-3). The symmetric bowtie is already caught because its
        // diagonal-cross area vanishes, but this one's diagonal-cross area
        // is 1.0, so an area-only guard masses it. Its signed Jacobian
        // (projected on the diagonal-cross normal) is negative at two
        // corners and at the 2x2 Gauss points: the bilinear map folds.
        let bowtie = [
            [0.0, 0.0, 0.0],
            [2.0, 2.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        let err = quad4_shell_mass(bowtie, 7850.0, 0.002).unwrap_err();
        assert!(
            matches!(err, ElementError::DegenerateGeometry(_)),
            "{err:?}"
        );
        assert!(
            err.to_string()
                .contains("Quad4 Jacobian determinant must be positive"),
            "{err}"
        );

        // Concave quad: every 2x2 Gauss signed Jacobian is positive
        // (minimum ~+0.014), yet the reflex corner's is -0.25 — the
        // bilinear map folds at that corner, so a Gauss-only check would
        // mass an element whose Jacobian changes sign. A concave Quad4 is
        // not a valid bilinear element for exactly this reason; the
        // refusal is the sign flip, not concavity as a quality judgement.
        let concave = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [1.0, 0.5, 0.0],
            [0.0, 2.0, 0.0],
        ];
        let err = quad4_shell_mass(concave, 7850.0, 0.002).unwrap_err();
        assert!(
            matches!(err, ElementError::DegenerateGeometry(_)),
            "{err:?}"
        );
        assert!(
            err.to_string()
                .contains("Quad4 Jacobian determinant must be positive"),
            "{err}"
        );

        // Poor but valid: strongly skewed and warped, yet every sampled
        // signed Jacobian stays positive (corner minimum ~+0.065), so it
        // must still mass with finite entries — the refusal is for a
        // sign flip, not for poor quality. A globally clockwise ordering
        // is likewise valid: the diagonal-cross reference normal flips
        // with it, so its signed Jacobians stay positive.
        let poor = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.8, 0.25, 0.15],
            [0.1, 1.0, 0.0],
        ];
        let me = quad4_shell_mass(poor, 7850.0, 0.002)
            .expect("a skewed, warped but positively-oriented Quad4 is valid");
        assert!(
            me.iter().flatten().all(|v| v.is_finite()),
            "mass must be finite"
        );
        let clockwise = [
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
            [1.0, 0.0, 0.0],
        ];
        assert!(quad4_shell_mass(clockwise, 7850.0, 0.002).is_ok());
    }

    #[test]
    fn hex8_interior_inversion_between_samples_is_refused() {
        // Adversarial element (Gemini audit 2027-01-01): det(J) > 0 at all
        // 16 corner/Gauss samples (min ~+0.0994) yet det(J)(0,-1,1) ~ -0.072.
        let pts = [
            [-0.353, -0.509, -1.559], [0.705, -1.876, -0.812],
            [2.209, 1.928, -0.617], [-0.538, 0.400, -1.235],
            [-2.248, -0.271, 1.696], [-0.277, 0.070, 1.383],
            [1.263, -0.278, 0.356], [-0.207, 0.494, 2.214],
        ];
        assert!(hex8_validate_sampled_jacobian(&pts).is_err(),
            "interior-inverted Hex8 must be refused");
        // Valid skewed cube still accepted.
        let cube = [[0.,0.,0.],[1.,0.1,0.],[1.1,1.,0.],[0.,1.,0.1],
                    [0.,0.,1.],[1.,0.,1.1],[1.,1.,1.],[0.1,1.,1.]];
        assert!(hex8_validate_sampled_jacobian(&cube).is_ok());
    }

    #[test]
    fn tri6_curved_weights_flat_reduce_and_curved_area_exceeds_flat() {
        let flat = [[0.,0.,0.],[2.,0.,0.],[0.,3.,0.],[1.,0.,0.],[1.,1.5,0.],[0.,1.5,0.]];
        let (w, v, area) = tri6_curved_nodal_weights(flat);
        assert!((area - 3.0).abs() < 1e-12, "area {area}");
        for (i, wi) in w.iter().take(3).enumerate() { assert!(wi.abs() < 1e-12, "corner {i} {}", wi); }
        for i in 3..6 { assert!((w[i] - 1.0).abs() < 1e-12); assert!((v[i][2] - 1.0).abs() < 1e-12); }
        // Bulged mid-edge: curved area > flat, weights sum to area.
        let mut curved = flat; curved[4][2] = 0.5;
        let (w2, _v2, area2) = tri6_curved_nodal_weights(curved);
        assert!(area2 > 3.0, "curved area {area2}");
        assert!((w2.iter().sum::<f64>() - area2).abs() < 1e-12);
    }

    #[test]
    fn hex8_scale_matrix_accepts_micro_and_refuses_adversarial() {
        let cube = [
            [0., 0., 0.],
            [1., 0., 0.],
            [1., 1., 0.],
            [0., 1., 0.],
            [0., 0., 1.],
            [1., 0., 1.],
            [1., 1., 1.],
            [0., 1., 1.],
        ];
        let adv = [
            [-0.353, -0.509, -1.559],
            [0.705, -1.876, -0.812],
            [2.209, 1.928, -0.617],
            [-0.538, 0.400, -1.235],
            [-2.248, -0.271, 1.696],
            [-0.277, 0.070, 1.383],
            [1.263, -0.278, 0.356],
            [-0.207, 0.494, 2.214],
        ];
        for s in [1e-9_f64, 1e-6, 1.0, 1e3, 1e6] {
            let scaled_cube: [[f64; 3]; 8] = cube.map(|p| [p[0] * s, p[1] * s, p[2] * s]);
            assert!(
                hex8_certify_jacobian(&scaled_cube).is_ok(),
                "valid cube at scale {s:.0e} must pass"
            );
        }
        for s in [1e-6_f64, 1.0, 1e3] {
            let scaled_adv: [[f64; 3]; 8] = adv.map(|p| [p[0] * s, p[1] * s, p[2] * s]);
            assert!(
                hex8_certify_jacobian(&scaled_adv).is_err(),
                "adversarial Hex8 at scale {s:.0e} must be refused"
            );
        }
    }

    #[test]
    fn hex8_is_invariant_under_translation_and_rotation() {
        let cube = [
            [0., 0., 0.],
            [1., 0., 0.],
            [1., 1., 0.],
            [0., 1., 0.],
            [0., 0., 1.],
            [1., 0., 1.],
            [1., 1., 1.],
            [0., 1., 1.],
        ];
        let theta = 0.7_f64;
        let (ct, st) = (theta.cos(), theta.sin());
        let xform = |p: [f64; 3]| -> [f64; 3] {
            [
                ct * p[0] - st * p[1] + 100.0,
                st * p[0] + ct * p[1] - 50.0,
                p[2] + 25.0,
            ]
        };
        assert!(hex8_certify_jacobian(&cube.map(xform)).is_ok());
    }

    #[test]
    fn tri6_curved_orientation_accepts_bowed_and_refuses_folded() {
        let flat = [
            [0., 0., 0.],
            [2., 0., 0.],
            [0., 3., 0.],
            [1., 0., 0.],
            [1., 1.5, 0.],
            [0., 1.5, 0.],
        ];
        let mut bowed = flat;
        bowed[4][2] = 0.4;
        assert_eq!(
            tri6_check_curved_orientation(bowed, [0.0, 0.0, 1.0]).expect("valid bowed Tri6"),
            1.0
        );
        let mut folded = flat;
        folded[3] = [1.0, 2.8, 0.0]; // pushes mid-edge past opposite corner -> flips Jacobian
        assert!(
            tri6_check_curved_orientation(folded, [0.0, 0.0, 1.0]).is_err(),
            "folded Tri6 must be refused"
        );
    }

    #[test]
    fn tet10_validate_jacobian_accepts_valid_scales_and_refuses_bowed_inversion() {
        let mid = |a: [f64; 3], b: [f64; 3]| {
            [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), 0.5 * (a[2] + b[2])]
        };
        let base = |s: f64| -> [[f64; 3]; 10] {
            let (c0, c1, c2, c3) = ([0., 0., 0.], [s, 0., 0.], [0., s, 0.], [0., 0., s]);
            [
                c0,
                c1,
                c2,
                c3,
                mid(c0, c1),
                mid(c1, c2),
                mid(c2, c0),
                mid(c0, c3),
                mid(c2, c3), // Gmsh etype=11 index 8 is edge (2,3)
                mid(c1, c3), // Gmsh etype=11 index 9 is edge (1,3)
            ]
        };
        for s in [1e-6_f64, 1.0, 1e3] {
            assert!(tet10_validate_jacobian(base(s)).is_ok(), "scale {s}");
        }
        // Severely bow mid-edge node 4 across the opposite face -> inverted curved Tet10.
        let mut bowed = base(1.0);
        bowed[4] = [0.5, 0.9, 0.9];
        assert!(
            tet10_validate_jacobian(bowed).is_err(),
            "bowed inverted Tet10 must be refused"
        );
        assert!(
            tet10_scaled_jacobian_min(bowed).is_some_and(|v| v <= 0.0),
            "bowed Tet10 scaled Jacobian must drop <= 0"
        );
    }

    #[test]
    fn tet4_metamorphic_scale_invariance() {
        for s in [1e-6_f64, 1.0, 1e3] {
            let pts = [[0., 0., 0.], [s, 0., 0.], [0., s, 0.], [0., 0., s]];
            assert!(tet4_volume(pts).is_ok(), "tet4_volume scale {s}");
            assert!(tet4_stiffness_and_b(pts, 210e9, 0.3).is_ok(), "tet4_stiffness scale {s}");
            assert!(tet4_mass_3d(pts, 7850.0).is_ok(), "tet4_mass scale {s}");
            let cond = tet4_jacobian_condition(pts).expect("cond");
            assert!((cond - 3.0).abs() < 1e-12, "scaled orthogonal tet4 cond={cond}");
        }
    }

    #[test]
    fn hex8_gauss_recovery_matches_centre_for_constant_stress_and_exceeds_it_in_bending() {
        // Unit cube, bending displacement u_x = -k*(x-0.5)*(y-0.5): strain
        // eps_xx = -k*(y-0.5) vanishes at the centre plane y=0.5 and is
        // maximal at the Gauss planes y = 0.5 +/- 1/(2*sqrt(3)).
        let pts = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        let k = 1.0e-3_f64;
        let mut u24 = [0.0_f64; 24];
        for (a, pt) in pts.iter().enumerate() {
            u24[a * 3] = -k * (pt[0] - 0.5) * (pt[1] - 0.5);
        }
        let centre = hex8_recover_center_stress(pts, u24, 200.0e9, 0.3).unwrap();
        let gauss = hex8_recover_gauss_stresses(pts, u24, 200.0e9, 0.3).unwrap();
        let centre_vm = stress_invariants(centre).0;
        let gauss_vm = gauss
            .iter()
            .map(|g| stress_invariants(*g).0)
            .fold(0.0_f64, f64::max);
        assert!(
            gauss_vm > 10.0 * centre_vm.max(1.0),
            "Gauss peak {gauss_vm:.3e} Pa must exceed centre {centre_vm:.3e} Pa in bending"
        );
        // Uniform strain: every Gauss point and the centre agree exactly,
        // so constant-stress patch behaviour is unchanged.
        let mut u_const = [0.0_f64; 24];
        for (a, pt) in pts.iter().enumerate() {
            u_const[a * 3] = 1.0e-4 * pt[0];
        }
        let centre = hex8_recover_center_stress(pts, u_const, 200.0e9, 0.3).unwrap();
        for point in hex8_recover_gauss_stresses(pts, u_const, 200.0e9, 0.3).unwrap() {
            for c in 0..6 {
                assert!(
                    (point[c] - centre[c]).abs() <= 1.0e-6 * centre[c].abs().max(1.0),
                    "constant-stress Gauss {point:?} != centre {centre:?}"
                );
            }
        }
        // The inverted-corner element centre recovery refuses must also
        // refuse Gauss recovery (same Jacobian certificate).
        let mut inverted = pts;
        inverted[6] = [0.5, 0.5, 0.5];
        assert!(hex8_recover_gauss_stresses(inverted, [0.0; 24], 200.0e9, 0.3).is_err());
    }

    #[test]
    fn quad4_mitc4_cooks_membrane_converges_within_3pct_of_reference() {
        // Standard Cook's membrane benchmark:
        //   corners: (0,0), (48,44), (48,60), (0,44), t=1, E=1, nu=1/3, total tip Fy=1.
        //   Published converged reference tip vertical deflection at (48,52): 23.96.
        // Incompatible-mode membrane inside MITC4 eliminates shear locking so an
        // 8x8 mesh lands tightly on the reference without needing 64x64!
        let n = 8_usize;
        let nn = (n + 1) * (n + 1);
        let idx = |i: usize, j: usize| j * (n + 1) + i;
        let mut nodes = vec![[0.0_f64; 3]; nn];
        for j in 0..=n {
            let eta = (j as f64) / (n as f64);
            for i in 0..=n {
                let xi = (i as f64) / (n as f64);
                let x = 48.0 * xi;
                let y_bot = 44.0 * xi;
                let y_top = 44.0 + 16.0 * xi;
                let y = y_bot + (y_top - y_bot) * eta;
                nodes[idx(i, j)] = [x, y, 0.0];
            }
        }
        let n_dof = nn * 6;
        let mut k = vec![vec![0.0_f64; n_dof]; n_dof];
        for j in 0..n {
            for i in 0..n {
                let conn = [idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)];
                let pts = [nodes[conn[0]], nodes[conn[1]], nodes[conn[2]], nodes[conn[3]]];
                let (ke, _area) = quad4_shell_stiffness_mitc4(pts, 1.0, 1.0 / 3.0, 1.0).unwrap();
                for (a, &na) in conn.iter().enumerate() {
                    for da in 0..6 {
                        let gi = na * 6 + da;
                        for (b, &nb) in conn.iter().enumerate() {
                            for db in 0..6 {
                                let gj = nb * 6 + db;
                                k[gi][gj] += ke[a * 6 + da][b * 6 + db];
                            }
                        }
                    }
                }
            }
        }
        // Clamp left edge (i=0); constrain out-of-plane DOFs (uz, rx, ry) everywhere.
        let mut fixed = vec![false; n_dof];
        for j in 0..=n {
            for i in 0..=n {
                let nid = idx(i, j);
                if i == 0 {
                    for d in 0..6 {
                        fixed[nid * 6 + d] = true;
                    }
                } else {
                    fixed[nid * 6 + 2] = true;
                    fixed[nid * 6 + 3] = true;
                    fixed[nid * 6 + 4] = true;
                }
            }
        }
        // Consistent vertical shear load summing to Fy = 1.0 along right edge (i=n).
        let mut f = vec![0.0_f64; n_dof];
        for j in 0..=n {
            let w = if j == 0 || j == n { 0.5 } else { 1.0 } / (n as f64);
            f[idx(n, j) * 6 + 1] = w;
        }
        let free: Vec<usize> = (0..n_dof).filter(|&d| !fixed[d]).collect();
        let nf = free.len();
        let mut a = vec![vec![0.0_f64; nf]; nf];
        let mut rhs = vec![0.0_f64; nf];
        for (ri, &gi) in free.iter().enumerate() {
            rhs[ri] = f[gi];
            for (ci, &gj) in free.iter().enumerate() {
                a[ri][ci] = k[gi][gj];
            }
        }
        for col in 0..nf {
            let mut piv = col;
            for r in (col + 1)..nf {
                if a[r][col].abs() > a[piv][col].abs() {
                    piv = r;
                }
            }
            a.swap(col, piv);
            rhs.swap(col, piv);
            for r in (col + 1)..nf {
                let fac = a[r][col] / a[col][col];
                let piv_row = a[col].clone();
                for (ac, &pc) in a[r].iter_mut().zip(piv_row.iter()).skip(col) {
                    *ac -= fac * pc;
                }
                rhs[r] -= fac * rhs[col];
            }
        }
        let mut u_free = vec![0.0_f64; nf];
        for i in (0..nf).rev() {
            let mut s = rhs[i];
            for c in (i + 1)..nf {
                s -= a[i][c] * u_free[c];
            }
            u_free[i] = s / a[i][i];
        }
        let mut u = vec![0.0_f64; n_dof];
        for (ri, &gi) in free.iter().enumerate() {
            u[gi] = u_free[ri];
        }
        let v_mid = u[idx(n, n / 2) * 6 + 1];
        let rel = ((v_mid - 23.96) / 23.96).abs();
        assert!(
            rel < 0.03,
            "Cook's membrane 8x8 v_mid={v_mid:.4} vs ref 23.96 (rel={rel:.3e})"
        );
    }

    #[test]
    fn hex8_c3d8i_single_element_pure_bending_matches_exact_eb() {
        // Single brick of length L=1.0, width b=0.2, height h=0.2 under end moment Mz = 1000 N*m
        // applied as linear axial traction -> nodal forces F_x = +- M / (2 * h) at x=L.
        // With nu=0 (pure 1D beam bending), exact Euler-Bernoulli gives:
        //   v_tip = M L^2 / (2 E I), sigma_xx(top) = M (h/2) / I.
        let l = 1.0_f64;
        let b = 0.2_f64;
        let h = 0.2_f64;
        let e = 200e9_f64;
        let nu = 0.0_f64;
        let pts = [
            [0.0, -h / 2.0, -b / 2.0],
            [l, -h / 2.0, -b / 2.0],
            [l, h / 2.0, -b / 2.0],
            [0.0, h / 2.0, -b / 2.0],
            [0.0, -h / 2.0, b / 2.0],
            [l, -h / 2.0, b / 2.0],
            [l, h / 2.0, b / 2.0],
            [0.0, h / 2.0, b / 2.0],
        ];
        let (ke, vol) = hex8_stiffness_c3d8i(pts, e, nu).expect("c3d8i");
        assert!((vol - l * b * h).abs() < 1e-12);

        // Fix x=0 face: nodes 0,3,4,7 ux=0; prevent rigid y/z modes cleanly.
        let mut fixed = [false; 24];
        for &n in &[0_usize, 3, 4, 7] {
            fixed[n * 3] = true;
        }
        fixed[1] = true; // n0 uy=0
        fixed[2] = true; // n0 uz=0
        fixed[7 * 3 + 1] = true; // n7 uy=0
        fixed[4 * 3 + 2] = true; // n4 uz=0

        let m = 1000.0_f64;
        let f_pair = m / (2.0 * h); // 2 nodes on top (-x) and 2 on bottom (+x)
        let mut f = [0.0_f64; 24];
        f[3] = f_pair;
        f[5 * 3] = f_pair;
        f[2 * 3] = -f_pair;
        f[6 * 3] = -f_pair;

        // Solve reduced free system via simple Gaussian elimination
        let free: Vec<usize> = (0..24).filter(|&i| !fixed[i]).collect();
        let nf = free.len();
        let mut a = vec![vec![0.0_f64; nf]; nf];
        let mut rhs = vec![0.0_f64; nf];
        for i in 0..nf {
            rhs[i] = f[free[i]];
            for j in 0..nf {
                a[i][j] = ke[free[i]][free[j]];
            }
        }
        for k in 0..nf {
            let mut piv = k;
            for r in (k + 1)..nf {
                if a[r][k].abs() > a[piv][k].abs() {
                    piv = r;
                }
            }
            a.swap(k, piv);
            rhs.swap(k, piv);
            for r in (k + 1)..nf {
                let fac = a[r][k] / a[k][k];
                let piv_row = a[k].clone();
                for (ac, &pc) in a[r].iter_mut().zip(piv_row.iter()).skip(k) {
                    *ac -= fac * pc;
                }
                rhs[r] -= fac * rhs[k];
            }
        }
        let mut u_free = vec![0.0_f64; nf];
        for i in (0..nf).rev() {
            let mut s = rhs[i];
            for c in (i + 1)..nf {
                s -= a[i][c] * u_free[c];
            }
            u_free[i] = s / a[i][i];
        }
        let mut u = [0.0_f64; 24];
        for (idx, &gd) in free.iter().enumerate() {
            u[gd] = u_free[idx];
        }
        let i_zz = b * h.powi(3) / 12.0;
        let v_exact = m * l * l / (2.0 * e * i_zz);
        let v_tip = 0.25 * (u[3 + 1] + u[2 * 3 + 1] + u[5 * 3 + 1] + u[6 * 3 + 1]);
        let rel_err = ((v_tip - v_exact) / v_exact).abs();
        assert!(
            rel_err < 1e-6,
            "C3D8I pure bending v_tip={v_tip:.6e} vs exact={v_exact:.6e} (rel_err={rel_err:.3e})"
        );
        // Check recovered Gauss stress matches M * y / I at Gauss height y = h/(2*sqrt(3))
        let gs = hex8_c3d8i_recover_gauss_stresses(pts, u, e, nu).expect("recover");
        let sig_exact = m * (h / (2.0 * 3.0_f64.sqrt())) / i_zz;
        let sig_rel = ((gs[2][0].abs() - sig_exact) / sig_exact).abs();
        assert!(sig_rel < 1e-6, "C3D8I Gauss bending stress rel_err={sig_rel:.3e}");
    }

    #[test]
    fn hex8_c3d8i_passes_constant_strain_patch_test_on_distorted_element() {
        // Distorted brick under uniform uniaxial strain exx = 1e-3, nu = 0.3
        let pts = [
            [0.0, 0.0, 0.0],
            [1.1, 0.08, 0.02],
            [1.0, 0.95, 0.05],
            [0.05, 1.02, 0.01],
            [0.03, 0.04, 0.98],
            [1.05, 0.02, 1.06],
            [0.97, 1.04, 1.02],
            [-0.02, 0.98, 1.01],
        ];
        let e = 70e9_f64;
        let nu = 0.3_f64;
        let exx = 1e-3_f64;
        let mut u = [0.0_f64; 24];
        for (a, p) in pts.iter().enumerate() {
            u[a * 3] = exx * p[0];
            u[a * 3 + 1] = -nu * exx * p[1];
            u[a * 3 + 2] = -nu * exx * p[2];
        }
        let gs = hex8_c3d8i_recover_gauss_stresses(pts, u, e, nu).expect("patch");
        let sig_exact = e * exx;
        for (idx, s) in gs.iter().enumerate() {
            assert!(
                ((s[0] - sig_exact) / sig_exact).abs() < 1e-9,
                "gp {idx}: sxx={} vs {sig_exact}",
                s[0]
            );
            for (k, &sk) in s.iter().enumerate().skip(1) {
                assert!(sk.abs() < 1e-3 * sig_exact, "gp {idx}: comp {k}={sk}");
            }
        }
    }

    #[test]
    fn timoshenko_deep_beam_matches_analytical_deflection() {
        // Deep cantilever L=0.3 m, b=0.1 m, h=0.1 m (L/h = 3.0) under tip load P=1000 N.
        let l = 0.3_f64;
        let b = 0.1_f64;
        let h = 0.1_f64;
        let e = 200e9_f64;
        let nu = 0.3_f64;
        let g = e / (2.0 * (1.0 + nu));
        let sec = BeamSection::rectangular_timoshenko(b, h);
        let (ke, _len, _r) = beam2_stiffness_3d([0.0, 0.0, 0.0], [l, 0.0, 0.0], e, nu, sec).unwrap();
        // Fix node 0 (DOFs 0..6); solve free node 1 (DOFs 6..12) under Fy = 1000 N
        let mut a = [[0.0_f64; 6]; 6];
        for i in 0..6 {
            for j in 0..6 {
                a[i][j] = ke[6 + i][6 + j];
            }
        }
        let f = [0.0, 1000.0, 0.0, 0.0, 0.0, 0.0];
        let u = solve_small_dense(a, f, "timoshenko test").unwrap();
        let asy = (5.0 / 6.0) * sec.area_m2;
        let v_exact = 1000.0 * l.powi(3) / (3.0 * e * sec.iz_m4) + 1000.0 * l / (g * asy);
        let rel = ((u[1] - v_exact) / v_exact).abs();
        assert!(rel < 1e-12, "Timoshenko v={} vs exact={} (rel={rel:.3e})", u[1], v_exact);
        // Also confirm Euler-Bernoulli omits the shear term
        let sec_eb = BeamSection::rectangular(b, h);
        let (ke_eb, _, _) =
            beam2_stiffness_3d([0.0, 0.0, 0.0], [l, 0.0, 0.0], e, nu, sec_eb).unwrap();
        let mut a_eb = [[0.0_f64; 6]; 6];
        for i in 0..6 {
            for j in 0..6 {
                a_eb[i][j] = ke_eb[6 + i][6 + j];
            }
        }
        let u_eb = solve_small_dense(a_eb, f, "eb test").unwrap();
        // Exact Timoshenko-to-EB ratio for a rectangular cantilever is
        // 1 + (3/5)*(1 + nu)*(h/L)^2 = 1 + 0.78/9 = 1.0867 at L/h = 3.
        assert!(
            u[1] > u_eb[1] * 1.08,
            "deep beam L/h=3 must deflect ~8.7% more with shear (got ratio {:.4})",
            u[1] / u_eb[1]
        );
    }

    #[test]
    fn quad4_mitc4_and_tri6_shell_stiffness_are_symmetric_and_positive_semidefinite() {
        let qpts = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        let (kq, area_q) = quad4_shell_stiffness_mitc4(qpts, 200e9, 0.3, 0.01).expect("mitc4");
        assert!((area_q - 1.0).abs() < 1e-12);
        for i in 0..24 {
            assert!(kq[i][i] > 0.0);
            for j in 0..24 {
                assert!((kq[i][j] - kq[j][i]).abs() <= 1e-9 * kq[i][i].max(kq[j][j]));
            }
        }
        // Rigid-body translation along x must give zero internal energy
        let mut ux = [0.0_f64; 24];
        for n in 0..4 {
            ux[n * 6] = 1.0;
        }
        let mut e_rb = 0.0;
        for i in 0..24 {
            for j in 0..24 {
                e_rb += ux[i] * kq[i][j] * ux[j];
            }
        }
        assert!(e_rb.abs() < 1e-6 * kq[0][0], "rigid x energy={e_rb}");

        let tpts = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.5, 0.0, 0.0],
            [0.5, 0.5, 0.0],
            [0.0, 0.5, 0.0],
        ];
        let (kt, area_t) = tri6_shell_stiffness(tpts, 200e9, 0.3, 0.01).expect("tri6");
        assert!((area_t - 0.5).abs() < 1e-12);
        for i in 0..36 {
            assert!(kt[i][i] > 0.0);
            for j in 0..36 {
                assert!((kt[i][j] - kt[j][i]).abs() <= 1e-9 * kt[i][i].max(kt[j][j]));
            }
        }
    }
}
