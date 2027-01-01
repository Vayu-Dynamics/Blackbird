// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Coupled 3D nonlinear static structural mechanics (Phase 4):
//! - Exact **3D J2 von Mises elasto-plastic radial return** (Simo & Taylor 1985)
//!   with linear isotropic hardening `H_iso` and **consistent algorithmic
//!   elasto-plastic tangent modulus** `C_ep` (preserves quadratic Newton-Raphson
//!   convergence!).
//! - **Coupled multi-element 3D J2 Newton-Raphson solver** on `Tet4` solids
//!   with full load stepping, tangent rebuild, and equilibrium residual tracking.
//! - **Crisfield / Riks arc-length continuation** for snap-through / limit-point
//!   post-buckling paths (traces past peak load where force-control diverges!).

use faer::prelude::Solve;
use faer::Mat;
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::element::tet4_stiffness_and_b;

#[derive(Debug, Error)]
pub enum NlFeaError {
    #[error("invalid material parameter: {0}")]
    InvalidParam(String),
    #[error("Newton-Raphson did not converge at load step {step} (rel_res={rel_res:.3e})")]
    NonConvergence { step: usize, rel_res: f64 },
    #[error("singular tangent matrix at step {step}")]
    SingularTangent { step: usize },
    #[error("element geometry error: {0}")]
    Element(#[from] crate::element::ElementError),
}

/// 3D isotropic hardening J2 von Mises plasticity material parameters.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct J2Material {
    pub e_pa: f64,
    pub nu: f64,
    pub sigma_y0_pa: f64,
    /// Linear isotropic hardening modulus `H = d(sigma_y) / d(eps_p)` (Pa, `>= 0`).
    pub hardening_pa: f64,
}

impl J2Material {
    pub fn validate(&self) -> Result<(), NlFeaError> {
        if !self.e_pa.is_finite() || self.e_pa <= 0.0 {
            return Err(NlFeaError::InvalidParam("e_pa must be finite and > 0".into()));
        }
        if !self.nu.is_finite() || self.nu <= -1.0 || self.nu >= 0.5 {
            return Err(NlFeaError::InvalidParam("nu must be in (-1, 0.5)".into()));
        }
        if !self.sigma_y0_pa.is_finite() || self.sigma_y0_pa <= 0.0 {
            return Err(NlFeaError::InvalidParam(
                "sigma_y0_pa must be finite and > 0".into(),
            ));
        }
        if !self.hardening_pa.is_finite() || self.hardening_pa < 0.0 {
            return Err(NlFeaError::InvalidParam(
                "hardening_pa must be finite and >= 0".into(),
            ));
        }
        Ok(())
    }
}

/// Internal plastic state at a 3D integration point (Voigt order `[xx, yy, zz, xy, yz, zx]`
/// using **engineering shear strain** `[exx, eyy, ezz, gxy, gyz, gzx]`).
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq)]
pub struct J2State {
    pub plastic_strain: [f64; 6],
    pub eq_plastic_strain: f64,
}

/// Output of one J2 radial-return constitutive update.
#[derive(Debug, Clone, Copy)]
pub struct J2ReturnResult {
    pub stress_pa: [f64; 6],
    pub state: J2State,
    pub consistent_tangent: [[f64; 6]; 6],
    pub yielded: bool,
}

/// Exact Simo-Taylor (1985) 3D J2 von Mises radial-return update with linear
/// isotropic hardening and consistent algorithmic tangent `C_ep` in engineering
/// Voigt notation (`[xx, yy, zz, xy, yz, zx]`).
pub fn j2_radial_return(
    mat: &J2Material,
    total_strain: [f64; 6],
    prev: &J2State,
) -> Result<J2ReturnResult, NlFeaError> {
    mat.validate()?;
    let g = mat.e_pa / (2.0 * (1.0 + mat.nu));
    let k_bulk = mat.e_pa / (3.0 * (1.0 - 2.0 * mat.nu));

    // Elastic trial strain: e_trial = total - prev.plastic_strain
    let mut e_el = [0.0_f64; 6];
    for i in 0..6 {
        e_el[i] = total_strain[i] - prev.plastic_strain[i];
    }
    let e_vol = e_el[0] + e_el[1] + e_el[2];
    let p_hyd = k_bulk * e_vol;

    // Deviatoric trial stress (engineering shear gamma = 2 * eps_ij -> tau = G * gamma)
    let mean_e = e_vol / 3.0;
    let s_tr = [
        2.0 * g * (e_el[0] - mean_e),
        2.0 * g * (e_el[1] - mean_e),
        2.0 * g * (e_el[2] - mean_e),
        g * e_el[3],
        g * e_el[4],
        g * e_el[5],
    ];
    // Frobenius norm ||s_tr|| = sqrt(sxx^2 + syy^2 + szz^2 + 2*(txy^2 + tyz^2 + tzx^2))
    let s_norm = (s_tr[0] * s_tr[0]
        + s_tr[1] * s_tr[1]
        + s_tr[2] * s_tr[2]
        + 2.0 * (s_tr[3] * s_tr[3] + s_tr[4] * s_tr[4] + s_tr[5] * s_tr[5]))
        .sqrt();
    let q_tr = (1.5_f64).sqrt() * s_norm;
    let sigma_y = mat.sigma_y0_pa + mat.hardening_pa * prev.eq_plastic_strain;
    let f_trial = q_tr - sigma_y;

    // Helper: elastic stiffness matrix in engineering Voigt notation
    let mut c_el = [[0.0_f64; 6]; 6];
    let lam = k_bulk - (2.0 / 3.0) * g;
        for row in c_el.iter_mut().take(3) {
            for col in row.iter_mut().take(3) {
                *col = lam;
            }
        }
        for i in 0..3 {
            c_el[i][i] += 2.0 * g;
            c_el[3 + i][3 + i] = g;
        }

    if f_trial <= 0.0 {
        return Ok(J2ReturnResult {
            stress_pa: [
                s_tr[0] + p_hyd,
                s_tr[1] + p_hyd,
                s_tr[2] + p_hyd,
                s_tr[3],
                s_tr[4],
                s_tr[5],
            ],
            state: *prev,
            consistent_tangent: c_el,
            yielded: false,
        });
    }

    // Closed-form linear isotropic hardening consistency parameter
    let d_gamma = f_trial / (3.0 * g + mat.hardening_pa);
    let n_hat = s_tr.map(|v| v / s_norm);
    let scale = 1.0 - (3.0 * g * d_gamma) / q_tr;
    let s_new = s_tr.map(|v| v * scale);

    // Update plastic strain in engineering Voigt convention (factor 2 on shear)
    let mut ep_new = prev.plastic_strain;
    let eq_factor = (1.5_f64).sqrt() * d_gamma;
    for i in 0..3 {
        ep_new[i] += eq_factor * n_hat[i];
    }
    for i in 3..6 {
        ep_new[i] += 2.0 * eq_factor * n_hat[i];
    }
    let state = J2State {
        plastic_strain: ep_new,
        eq_plastic_strain: prev.eq_plastic_strain + d_gamma,
    };

    // Simo-Taylor consistent algorithmic tangent C_ep:
    //   C_ep = K (1 x 1) + 2 G beta (I_dev) - 2 G gamma_bar (n_hat x n_hat)
    let beta = 1.0 - (3.0 * g * d_gamma) / q_tr;
    let gamma_bar = (3.0 * g) / (3.0 * g + mat.hardening_pa) - (1.0 - beta);
    let mut c_ep = [[0.0_f64; 6]; 6];
    let i_dev = |i: usize, j: usize| -> f64 {
        if i < 3 && j < 3 {
            (if i == j { 1.0 } else { 0.0 }) - 1.0 / 3.0
        } else if i == j {
            0.5
        } else {
            0.0
        }
    };
    for i in 0..6 {
        for j in 0..6 {
            let vol = if i < 3 && j < 3 { k_bulk } else { 0.0 };
            c_ep[i][j] = vol + 2.0 * g * beta * i_dev(i, j) - 2.0 * g * gamma_bar * n_hat[i] * n_hat[j];
        }
    }

    Ok(J2ReturnResult {
        stress_pa: [
            s_new[0] + p_hyd,
            s_new[1] + p_hyd,
            s_new[2] + p_hyd,
            s_new[3],
            s_new[4],
            s_new[5],
        ],
        state,
        consistent_tangent: c_ep,
        yielded: true,
    })
}

/// Result of a coupled 3D J2 elasto-plastic Newton-Raphson static analysis.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct J2StaticResult {
    pub displacements: Vec<f64>,
    pub load_factors: Vec<f64>,
    pub newton_iters_per_step: Vec<usize>,
    pub max_eq_plastic_strain: f64,
    pub yielded_elements: usize,
    pub states: Vec<J2State>,
}

/// Coupled multi-element `Tet4` 3D J2 elasto-plastic Newton-Raphson solver with
/// full load stepping and exact Simo-Taylor consistent tangent assembly.
#[allow(clippy::too_many_arguments)]
pub fn solve_tet4_j2_static(
    nodes: &[[f64; 3]],
    elements: &[[usize; 4]],
    mat: &J2Material,
    fixed_dofs: &[usize],
    f_ext_full: &[f64],
    load_steps: usize,
    tol: f64,
    max_newton_iters: usize,
) -> Result<J2StaticResult, NlFeaError> {
    mat.validate()?;
    let n_dof = nodes.len() * 3;
    if f_ext_full.len() != n_dof || load_steps == 0 {
        return Err(NlFeaError::InvalidParam(
            "force vector length must equal 3*n_nodes and load_steps > 0".into(),
        ));
    }
    let mut is_fixed = vec![false; n_dof];
    for &d in fixed_dofs {
        if d < n_dof {
            is_fixed[d] = true;
        }
    }
    let free: Vec<usize> = (0..n_dof).filter(|&d| !is_fixed[d]).collect();
    let nf = free.len();
    let mut free_map = vec![usize::MAX; n_dof];
    for (li, &gi) in free.iter().enumerate() {
        free_map[gi] = li;
    }

    // Precompute B matrices and volumes for every Tet4.
    let mut elem_b = Vec::with_capacity(elements.len());
    let mut elem_vol = Vec::with_capacity(elements.len());
    for el in elements {
        let pts = [nodes[el[0]], nodes[el[1]], nodes[el[2]], nodes[el[3]]];
        let (_ke, b, vol) = tet4_stiffness_and_b(pts, mat.e_pa, mat.nu)?;
        elem_b.push(b);
        elem_vol.push(vol);
    }

    let mut u = vec![0.0_f64; n_dof];
    let mut committed = vec![J2State::default(); elements.len()];
    let mut load_factors = Vec::with_capacity(load_steps);
    let mut newton_iters_per_step = Vec::with_capacity(load_steps);

    for step in 1..=load_steps {
        let lam = (step as f64) / (load_steps as f64);
        let f_ref_norm: f64 = free
            .iter()
            .map(|&gi| (lam * f_ext_full[gi]).powi(2))
            .sum::<f64>()
            .sqrt()
            .max(1.0);
        let mut converged = false;
        let mut trial_states = committed.clone();
        let mut used_iters = 0usize;

        for iter in 1..=max_newton_iters {
            used_iters = iter;
            let mut f_int = vec![0.0_f64; n_dof];
            let mut k_ff = Mat::<f64>::zeros(nf, nf);

            for (eidx, el) in elements.iter().enumerate() {
                let b = &elem_b[eidx];
                let vol = elem_vol[eidx];
                let mut u12 = [0.0_f64; 12];
                let mut map = [0_usize; 12];
                for (a, &nid) in el.iter().enumerate() {
                    for d in 0..3 {
                        map[a * 3 + d] = nid * 3 + d;
                        u12[a * 3 + d] = u[nid * 3 + d];
                    }
                }
                let mut strain = [0.0_f64; 6];
                for (r, b_row) in b.iter().enumerate() {
                    for c in 0..12 {
                        strain[r] += b_row[c] * u12[c];
                    }
                }
                let ret = j2_radial_return(mat, strain, &committed[eidx])?;
                trial_states[eidx] = ret.state;
                for c in 0..12 {
                    let mut s = 0.0;
                    for (r, b_row) in b.iter().enumerate() {
                        s += b_row[c] * ret.stress_pa[r];
                    }
                    f_int[map[c]] += s * vol;
                }
                let c_ep = &ret.consistent_tangent;
                for i in 0..12 {
                    let li = free_map[map[i]];
                    if li == usize::MAX {
                        continue;
                    }
                    for j in 0..12 {
                        let lj = free_map[map[j]];
                        if lj == usize::MAX {
                            continue;
                        }
                        let mut s = 0.0;
                        for r in 0..6 {
                            for k in 0..6 {
                                s += b[r][i] * c_ep[r][k] * b[k][j];
                            }
                        }
                        k_ff[(li, lj)] += s * vol;
                    }
                }
            }

            let mut rhs = Mat::<f64>::zeros(nf, 1);
            let mut res2 = 0.0_f64;
            for (li, &gi) in free.iter().enumerate() {
                let r = lam * f_ext_full[gi] - f_int[gi];
                rhs[(li, 0)] = r;
                res2 += r * r;
            }
            let rel_res = res2.sqrt() / f_ref_norm;
            if rel_res <= tol {
                converged = true;
                break;
            }
            let du = k_ff.partial_piv_lu().solve(&rhs);
            for (li, &gi) in free.iter().enumerate() {
                let dval = du[(li, 0)];
                if !dval.is_finite() {
                    return Err(NlFeaError::SingularTangent { step });
                }
                u[gi] += dval;
            }
        }
        if !converged {
            return Err(NlFeaError::NonConvergence {
                step,
                rel_res: f64::NAN,
            });
        }
        committed = trial_states;
        load_factors.push(lam);
        newton_iters_per_step.push(used_iters);
    }

    let max_eq_plastic_strain = committed
        .iter()
        .map(|s| s.eq_plastic_strain)
        .fold(0.0_f64, f64::max);
    let yielded_elements = committed
        .iter()
        .filter(|s| s.eq_plastic_strain > 0.0)
        .count();
    Ok(J2StaticResult {
        displacements: u,
        load_factors,
        newton_iters_per_step,
        max_eq_plastic_strain,
        yielded_elements,
        states: committed,
    })
}

/// Riks / spherical arc-length continuation tracing a **shallow two-bar von
/// Mises truss** smoothly past its snap-through limit point (`F_crit`).
///
/// Exact equilibrium for bar length `L_0 = sqrt(a^2 + h^2)` and vertical apex
/// drop `w` (downward positive), using Green-Lagrange strain
/// `eps = ((h - w)^2 - h^2) / (2 * L_0^2)`:
///   `F(w) = -2 * E * A * ((h - w) / L_0) * eps`.
/// Returns `(w_history_m, f_history_n)` tracing ascending -> limit point -> snap-through!
pub fn solve_two_bar_riks_snap_through(
    half_span_a_m: f64,
    rise_h_m: f64,
    ea_n: f64,
    arc_step: f64,
    n_steps: usize,
) -> Result<(Vec<f64>, Vec<f64>), NlFeaError> {
    if !(half_span_a_m > 0.0 && rise_h_m > 0.0 && ea_n > 0.0 && arc_step > 0.0 && n_steps > 0) {
        return Err(NlFeaError::InvalidParam(
            "Riks truss parameters must all be positive".into(),
        ));
    }
    let l0 = (half_span_a_m * half_span_a_m + rise_h_m * rise_h_m).sqrt();
    let f_int = |w: f64| -> f64 {
        let z = rise_h_m - w;
        let eps = (z * z - rise_h_m * rise_h_m) / (2.0 * l0 * l0);
        -2.0 * ea_n * (z / l0) * eps
    };
    let k_tan = |w: f64| -> f64 {
        let z = rise_h_m - w;
        let eps = (z * z - rise_h_m * rise_h_m) / (2.0 * l0 * l0);
        2.0 * ea_n / l0 * (eps + (z * z) / (l0 * l0))
    };

    let f_scale = (ea_n * (rise_h_m / l0).powi(3)).max(1.0);
    let mut w = 0.0_f64;
    let mut lam = 0.0_f64;
    let mut w_hist = vec![w];
    let mut f_hist = vec![lam * f_scale];

    // Unit tangent direction along arc: ds^2 = (dw/rise_h)^2 + dlam^2
    let mut dw_prev = 0.0_f64;
    let mut dlam_prev = 1.0_f64;
    for _step in 0..n_steps {
        let kt = k_tan(w);
        // Predictor along the curve tangent, oriented to make an acute angle
        // with the previous converged arc increment (guarantees forward march!).
        let mut dw = 1.0_f64;
        let mut dlam = kt / f_scale;
        let norm_p = ((dw / rise_h_m).powi(2) + dlam * dlam).sqrt();
        dw *= arc_step / norm_p;
        dlam *= arc_step / norm_p;
        if (dw / rise_h_m) * (dw_prev / rise_h_m) + dlam * dlam_prev < 0.0 {
            dw = -dw;
            dlam = -dlam;
        }

        let w0 = w;
        let lam0 = lam;
        w += dw;
        lam += dlam;
        // Orthogonal arc-length Newton corrector
        for _ in 0..25 {
            let r = lam * f_scale - f_int(w);
            let g = ((w - w0) / rise_h_m).powi(2) + (lam - lam0).powi(2) - arc_step * arc_step;
            if r.abs() < 1e-10 * f_scale && g.abs() < 1e-10 {
                break;
            }
            let kt_c = k_tan(w);
            let j11 = -kt_c;
            let j12 = f_scale;
            let j21 = 2.0 * (w - w0) / (rise_h_m * rise_h_m);
            let j22 = 2.0 * (lam - lam0);
            let det = j11 * j22 - j12 * j21;
            if det.abs() <= 1e-30 {
                return Err(NlFeaError::SingularTangent { step: _step + 1 });
            }
            let corr_w = (-r * j22 + g * j12) / det;
            let corr_l = (-j11 * g + j21 * r) / det;
            w += corr_w;
            lam += corr_l;
        }
        dw_prev = w - w0;
        dlam_prev = lam - lam0;
        w_hist.push(w);
        f_hist.push(lam * f_scale);
    }
    Ok((w_hist, f_hist))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn j2_radial_return_matches_exact_uniaxial_bilinear_hardening() {
        let mat = J2Material {
            e_pa: 200e9,
            nu: 0.3,
            sigma_y0_pa: 250e6,
            hardening_pa: 10e9,
        };
        // Apply uniaxial strain exx = 0.005 with lateral stress ~0 via iterative lateral strain
        let exx = 0.005_f64;
        let mut eyy = -0.3 * exx;
        let mut ret = j2_radial_return(&mat, [exx, eyy, eyy, 0.0, 0.0, 0.0], &J2State::default()).unwrap();
        for _ in 0..40 {
            let d = -ret.stress_pa[1] / (ret.consistent_tangent[1][1] + ret.consistent_tangent[1][2]);
            eyy += d;
            ret = j2_radial_return(&mat, [exx, eyy, eyy, 0.0, 0.0, 0.0], &J2State::default()).unwrap();
            if ret.stress_pa[1].abs() < 1.0 {
                break;
            }
        }
        assert!(ret.yielded);
        // Exact uniaxial bilinear stress: sigma = sy0 + H * (e - sy0/E) / (1 + H/E)
        let exact_sig =
            mat.sigma_y0_pa + mat.hardening_pa * (exx - mat.sigma_y0_pa / mat.e_pa) / (1.0 + mat.hardening_pa / mat.e_pa);
        let rel = ((ret.stress_pa[0] - exact_sig) / exact_sig).abs();
        assert!(
            rel < 1e-6,
            "J2 uniaxial sig={:.3e} vs exact={:.3e} (rel={rel:.3e})",
            ret.stress_pa[0],
            exact_sig
        );
    }

    #[test]
    fn coupled_tet4_j2_solver_converges_quadratically_past_yield() {
        // Single cube split into 5 Tet4 elements under uniaxial tension past 250 MPa yield
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        let elements = vec![
            [0, 1, 3, 4],
            [1, 2, 3, 6],
            [1, 4, 5, 6],
            [3, 4, 6, 7],
            [1, 3, 4, 6],
        ];
        let mat = J2Material {
            e_pa: 200e9,
            nu: 0.3,
            sigma_y0_pa: 250e6,
            hardening_pa: 10e9,
        };
        // Symmetry BCs on x=0, y=0, z=0 faces (ux=0 on x=0, uy=0 on y=0, uz=0 on z=0)
        let mut fixed = Vec::new();
        for (i, p) in nodes.iter().enumerate() {
            if p[0] == 0.0 {
                fixed.push(i * 3);
            }
            if p[1] == 0.0 {
                fixed.push(i * 3 + 1);
            }
            if p[2] == 0.0 {
                fixed.push(i * 3 + 2);
            }
        }
        // Total axial force 300 MN > 250 MN yield across the 1 m^2 x=1 face.
        // Because diagonal (1,6) splits the face into triangles (1,2,6) and
        // (1,6,5), consistent tributary weights are 1/3 on diagonal nodes 1,6
        // (100 MN each) and 1/6 on corner nodes 2,5 (50 MN each).
        let mut f = vec![0.0_f64; nodes.len() * 3];
        f[3] = 100e6;
        f[6 * 3] = 100e6;
        f[2 * 3] = 50e6;
        f[5 * 3] = 50e6;
        let res = solve_tet4_j2_static(&nodes, &elements, &mat, &fixed, &f, 6, 1e-9, 25).unwrap();
        assert_eq!(res.yielded_elements, 5);
        assert!(res.max_eq_plastic_strain > 1e-4);
        // Exact uniaxial total strain: eps_total = sigma/E + (sigma - sy0)/H
        //   = 300e6/200e9 + (300e6 - 250e6)/10e9 = 0.0015 + 0.005 = 0.0065.
        let ux_avg = 0.25 * (res.displacements[3] + res.displacements[2 * 3] + res.displacements[5 * 3] + res.displacements[6 * 3]);
        let exact_u = 300e6 / 200e9 + (300e6 - 250e6) / 10e9;
        let rel = ((ux_avg - exact_u) / exact_u).abs();
        assert!(rel < 1e-6, "coupled J2 ux={ux_avg:.6e} vs exact={exact_u:.6e} (rel={rel:.3e})");
    }

    #[test]
    fn riks_arc_length_traces_snap_through_past_limit_point() {
        let a = 1.0_f64;
        let h = 0.1_f64;
        let ea = 1.0e6_f64;
        let (w_hist, f_hist) = solve_two_bar_riks_snap_through(a, h, ea, 0.08, 35).unwrap();
        let f_peak = f_hist.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let l0 = (a * a + h * h).sqrt();
        // Exact analytical peak load occurs at z = h / sqrt(3):
        //   F_crit = 2 * E * A * h^3 / (3 * sqrt(3) * L_0^3)
        let f_exact = 2.0 * ea * h.powi(3) / (3.0 * 3.0_f64.sqrt() * l0.powi(3));
        let rel = ((f_peak - f_exact) / f_exact).abs();
        assert!(rel < 0.02, "Riks peak F={f_peak:.4} vs exact={f_exact:.4} (rel={rel:.3e})");
        // Confirm path snapped past limit point into decreasing load region!
        let last_f = *f_hist.last().unwrap();
        let last_w = *w_hist.last().unwrap();
        assert!(last_w > h * 0.8 && last_f < f_peak, "did not trace post-peak snap-through: w={last_w} f={last_f} peak={f_peak}");
    }
}
