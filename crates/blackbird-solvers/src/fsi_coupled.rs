// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Mesh-coupled Fluid–Structure Interaction (FSI, closes `MODULE_MAP` `C19`).
//!
//! Provides:
//! - **Conservative RBF surface transfer** (`build_rbf_transfer_matrix`,
//!   `transfer_displacements`, `transfer_forces_conservative`) using the
//!   Beckert & Wendland (2001) Wendland C2 basis with polynomial reproduction
//!   so **total force AND total moment are strictly conserved** across
//!   non-matching fluid and structure wetted surface meshes.
//! - **Partitioned Dirichlet–Neumann Gauss–Seidel coupling**
//!   (`run_partitioned_fsi`) with **Aitken dynamic under-relaxation** and
//!   explicit divergence refusal (never returns partially diverged results).

use faer::linalg::solvers::PartialPivLu;
use faer::prelude::Solve;
use faer::Mat;
use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum FsiCoupledError {
    #[error("empty FSI interface mesh ({0})")]
    EmptyInterface(&'static str),
    #[error("invalid FSI parameter '{field}': {reason}")]
    InvalidParam { field: &'static str, reason: String },
    #[error("RBF transfer system is singular (duplicate or coplanar interface nodes)")]
    SingularTransfer,
    #[error("FSI coupling diverged or failed to converge in {iters} sub-iterations (residual={residual:.3e} > tol={tol:.3e})")]
    NotConverged {
        iters: usize,
        residual: f64,
        tol: f64,
    },
    #[error("FSI length mismatch: expected {expected}, got {got}")]
    LengthMismatch { expected: usize, got: usize },
}

/// Wendland C2 compact-support radial basis function (`r_hat = r / radius`).
#[inline]
fn wendland_c2_3d(r: f64, radius: f64) -> f64 {
    let q = r / radius;
    if q >= 1.0 {
        return 0.0;
    }
    let t = 1.0 - q;
    t * t * t * t * (4.0 * q + 1.0)
}

#[inline]
fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Conservative transfer operator `H` (`n_fluid x n_struct`):
/// - Displacements: `u_fluid = H * u_struct`
/// - Forces (virtual-work transpose): `f_struct = H^T * f_fluid`
///
/// Exact polynomial reproduction up to linear terms guarantees both
/// `sum(f_struct) == sum(f_fluid)` and `sum(x_s × f_s) == sum(x_f × f_f)`.
#[derive(Debug, Clone)]
pub struct RbfInterfaceTransfer {
    pub n_fluid: usize,
    pub n_struct: usize,
    /// Row-major `n_fluid x n_struct` matrix `H`.
    pub h: Vec<f64>,
}

impl RbfInterfaceTransfer {
    pub fn build(
        struct_nodes: &[[f64; 3]],
        fluid_nodes: &[[f64; 3]],
        support_radius: f64,
    ) -> Result<Self, FsiCoupledError> {
        if struct_nodes.is_empty() {
            return Err(FsiCoupledError::EmptyInterface("structure"));
        }
        if fluid_nodes.is_empty() {
            return Err(FsiCoupledError::EmptyInterface("fluid"));
        }
        if !support_radius.is_finite() || support_radius <= 0.0 {
            return Err(FsiCoupledError::InvalidParam {
                field: "support_radius",
                reason: format!("must be finite and > 0, got {support_radius}"),
            });
        }
        let ns = struct_nodes.len();
        let nf = fluid_nodes.len();
        // Build augmented system C = [[M, P], [P^T, 0]] of size (ns+4) x (ns+4)
        let dim = ns + 4;
        let mut c = Mat::<f64>::zeros(dim, dim);
        for i in 0..ns {
            for j in 0..ns {
                c[(i, j)] = wendland_c2_3d(dist3(struct_nodes[i], struct_nodes[j]), support_radius);
            }
            c[(i, ns)] = 1.0;
            c[(i, ns + 1)] = struct_nodes[i][0];
            c[(i, ns + 2)] = struct_nodes[i][1];
            c[(i, ns + 3)] = struct_nodes[i][2];
            c[(ns, i)] = 1.0;
            c[(ns + 1, i)] = struct_nodes[i][0];
            c[(ns + 2, i)] = struct_nodes[i][1];
            c[(ns + 3, i)] = struct_nodes[i][2];
        }
        let lu = PartialPivLu::new(c.as_ref());

        // Solve C^T * W = A^T where A = [Phi_fs, P_f] (nf x (ns+4))
        let mut rhs = Mat::<f64>::zeros(dim, nf);
        for i in 0..nf {
            for j in 0..ns {
                rhs[(j, i)] =
                    wendland_c2_3d(dist3(fluid_nodes[i], struct_nodes[j]), support_radius);
            }
            rhs[(ns, i)] = 1.0;
            rhs[(ns + 1, i)] = fluid_nodes[i][0];
            rhs[(ns + 2, i)] = fluid_nodes[i][1];
            rhs[(ns + 3, i)] = fluid_nodes[i][2];
        }
        let sol = lu.solve(&rhs);
        let mut h = vec![0.0_f64; nf * ns];
        for i in 0..nf {
            for j in 0..ns {
                let v = sol[(j, i)];
                if !v.is_finite() {
                    return Err(FsiCoupledError::SingularTransfer);
                }
                h[i * ns + j] = v;
            }
        }
        Ok(Self {
            n_fluid: nf,
            n_struct: ns,
            h,
        })
    }

    /// Interpolate structural displacements `u_s` onto fluid interface nodes (`u_f = H u_s`).
    pub fn transfer_displacements(&self, u_struct: &[[f64; 3]]) -> Result<Vec<[f64; 3]>, FsiCoupledError> {
        if u_struct.len() != self.n_struct {
            return Err(FsiCoupledError::LengthMismatch {
                expected: self.n_struct,
                got: u_struct.len(),
            });
        }
        let mut u_fluid = vec![[0.0_f64; 3]; self.n_fluid];
        for (i, uf) in u_fluid.iter_mut().enumerate() {
            for (j, us) in u_struct.iter().enumerate() {
                let w = self.h[i * self.n_struct + j];
                uf[0] += w * us[0];
                uf[1] += w * us[1];
                uf[2] += w * us[2];
            }
        }
        Ok(u_fluid)
    }

    /// Conservatively map fluid nodal forces `f_f` onto structural nodes (`f_s = H^T f_f`).
    pub fn transfer_forces_conservative(
        &self,
        f_fluid: &[[f64; 3]],
    ) -> Result<Vec<[f64; 3]>, FsiCoupledError> {
        if f_fluid.len() != self.n_fluid {
            return Err(FsiCoupledError::LengthMismatch {
                expected: self.n_fluid,
                got: f_fluid.len(),
            });
        }
        let mut f_struct = vec![[0.0_f64; 3]; self.n_struct];
        for (i, ff) in f_fluid.iter().enumerate() {
            for (j, fs) in f_struct.iter_mut().enumerate() {
                let w = self.h[i * self.n_struct + j];
                fs[0] += w * ff[0];
                fs[1] += w * ff[1];
                fs[2] += w * ff[2];
            }
        }
        Ok(f_struct)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PartitionedFsiConfig {
    pub max_subiters: usize,
    pub rel_tol: f64,
    pub init_omega: f64,
    pub omega_min: f64,
    pub omega_max: f64,
}

impl Default for PartitionedFsiConfig {
    fn default() -> Self {
        Self {
            max_subiters: 30,
            rel_tol: 1e-6,
            init_omega: 0.5,
            omega_min: 0.05,
            omega_max: 1.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PartitionedFsiResult {
    pub displacements: Vec<[f64; 3]>,
    pub fluid_forces: Vec<[f64; 3]>,
    pub struct_forces: Vec<[f64; 3]>,
    pub subiters: usize,
    pub final_rel_residual: f64,
    pub final_omega: f64,
    pub residual_history: Vec<f64>,
}

/// Partitioned Dirichlet–Neumann FSI loop with Aitken dynamic under-relaxation.
///
/// - `fluid_solver(u_fluid) -> f_fluid`
/// - `struct_solver(f_struct) -> u_struct`
pub fn run_partitioned_fsi<F, S>(
    transfer: &RbfInterfaceTransfer,
    cfg: &PartitionedFsiConfig,
    mut fluid_solver: F,
    mut struct_solver: S,
) -> Result<PartitionedFsiResult, FsiCoupledError>
where
    F: FnMut(&[[f64; 3]]) -> Vec<[f64; 3]>,
    S: FnMut(&[[f64; 3]]) -> Vec<[f64; 3]>,
{
    if cfg.max_subiters == 0 {
        return Err(FsiCoupledError::InvalidParam {
            field: "max_subiters",
            reason: "must be >= 1".into(),
        });
    }
    if !cfg.rel_tol.is_finite() || cfg.rel_tol <= 0.0 {
        return Err(FsiCoupledError::InvalidParam {
            field: "rel_tol",
            reason: format!("must be finite and > 0, got {}", cfg.rel_tol),
        });
    }

    let ns = transfer.n_struct;
    let mut u = vec![[0.0_f64; 3]; ns];
    let mut prev_res: Option<Vec<[f64; 3]>> = None;
    let mut omega = cfg.init_omega.clamp(cfg.omega_min, cfg.omega_max);
    let mut residual_history = Vec::new();

    for iter in 1..=cfg.max_subiters {
        let u_fluid = transfer.transfer_displacements(&u)?;
        let f_fluid = fluid_solver(&u_fluid);
        let f_struct = transfer.transfer_forces_conservative(&f_fluid)?;
        let u_tilde = struct_solver(&f_struct);
        if u_tilde.len() != ns {
            return Err(FsiCoupledError::LengthMismatch {
                expected: ns,
                got: u_tilde.len(),
            });
        }

        let res: Vec<[f64; 3]> = u_tilde
            .iter()
            .zip(u.iter())
            .map(|(a, b)| [a[0] - b[0], a[1] - b[1], a[2] - b[2]])
            .collect();
        let res_norm: f64 = res
            .iter()
            .map(|r| r[0] * r[0] + r[1] * r[1] + r[2] * r[2])
            .sum::<f64>()
            .sqrt();
        let u_norm: f64 = u_tilde
            .iter()
            .map(|a| a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
            .sum::<f64>()
            .sqrt()
            .max(1e-12);
        let rel = res_norm / u_norm;
        residual_history.push(rel);

        if rel <= cfg.rel_tol {
            return Ok(PartitionedFsiResult {
                displacements: u_tilde,
                fluid_forces: f_fluid,
                struct_forces: f_struct,
                subiters: iter,
                final_rel_residual: rel,
                final_omega: omega,
                residual_history,
            });
        }

        // Aitken dynamic relaxation update
        if let Some(r_prev) = &prev_res {
            let mut num = 0.0_f64;
            let mut den = 0.0_f64;
            for (rc, rp) in res.iter().zip(r_prev.iter()) {
                for k in 0..3 {
                    let dr = rc[k] - rp[k];
                    num += rp[k] * dr;
                    den += dr * dr;
                }
            }
            if den > 1e-30 {
                omega = (-omega * (num / den)).clamp(cfg.omega_min, cfg.omega_max);
            }
        }
        for i in 0..ns {
            for k in 0..3 {
                u[i][k] += omega * res[i][k];
            }
        }
        prev_res = Some(res);
    }

    let last = residual_history.last().copied().unwrap_or(f64::INFINITY);
    Err(FsiCoupledError::NotConverged {
        iters: cfg.max_subiters,
        residual: last,
        tol: cfg.rel_tol,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    }

    #[test]
    fn rbf_transfer_conserves_total_force_and_moment_on_nonmatching_meshes() {
        // Non-coplanar 3D surface nodes (gentle camber/twist so P is full rank)
        let struct_nodes: Vec<[f64; 3]> = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.05],
            [0.0, 1.0, 0.02],
            [1.0, 1.0, 0.12],
            [0.5, 0.4, 0.09],
            [0.2, 0.8, 0.01],
            [0.8, 0.2, 0.03],
        ];
        let fluid_nodes: Vec<[f64; 3]> = vec![
            [0.2, 0.2, 0.04],
            [0.7, 0.3, 0.06],
            [0.3, 0.7, 0.05],
            [0.8, 0.8, 0.10],
            [0.5, 0.5, 0.08],
        ];
        let tr = RbfInterfaceTransfer::build(&struct_nodes, &fluid_nodes, 2.0).unwrap();
        let f_fluid: Vec<[f64; 3]> = fluid_nodes
            .iter()
            .enumerate()
            .map(|(i, _)| [1.0 + i as f64, -0.5, 10.0 + 2.0 * i as f64])
            .collect();
        let f_struct = tr.transfer_forces_conservative(&f_fluid).unwrap();

        let sum_f: [f64; 3] = f_fluid
            .iter()
            .fold([0.0; 3], |a, b| [a[0] + b[0], a[1] + b[1], a[2] + b[2]]);
        let sum_s: [f64; 3] = f_struct
            .iter()
            .fold([0.0; 3], |a, b| [a[0] + b[0], a[1] + b[1], a[2] + b[2]]);
        let mom_f: [f64; 3] = fluid_nodes.iter().zip(&f_fluid).fold([0.0; 3], |a, (x, f)| {
            let m = cross(*x, *f);
            [a[0] + m[0], a[1] + m[1], a[2] + m[2]]
        });
        let mom_s: [f64; 3] = struct_nodes.iter().zip(&f_struct).fold([0.0; 3], |a, (x, f)| {
            let m = cross(*x, *f);
            [a[0] + m[0], a[1] + m[1], a[2] + m[2]]
        });
        for k in 0..3 {
            assert!((sum_f[k] - sum_s[k]).abs() < 1e-10, "force comp {k}");
            assert!((mom_f[k] - mom_s[k]).abs() < 1e-10, "moment comp {k}");
        }
    }

    #[test]
    fn partitioned_fsi_converges_with_aitken_and_refuses_divergence() {
        let pts = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.1],
            [0.0, 1.0, 0.05],
            [1.0, 1.0, 0.2],
            [0.5, 0.5, 0.15],
        ];
        let tr = RbfInterfaceTransfer::build(&pts, &pts, 2.0).unwrap();
        let cfg = PartitionedFsiConfig::default();

        // Linearly coupled aeroelastic system: f = f0 + q * u, u = f / k (stable for q < k)
        let f0 = 10.0;
        let q = 3.0;
        let k = 10.0;
        let res = run_partitioned_fsi(
            &tr,
            &cfg,
            |u| u.iter().map(|ui| [0.0, 0.0, f0 + q * ui[2]]).collect(),
            |f| f.iter().map(|fi| [0.0, 0.0, fi[2] / k]).collect(),
        )
        .expect("converges");
        let exact_u = f0 / (k - q);
        assert!((res.displacements[0][2] - exact_u).abs() < 1e-5);

        // Unstable divergence (q > k) must fail loudly!
        let err = run_partitioned_fsi(
            &tr,
            &PartitionedFsiConfig {
                max_subiters: 10,
                ..Default::default()
            },
            |u| u.iter().map(|ui| [0.0, 0.0, f0 + 25.0 * ui[2]]).collect(),
            |f| f.iter().map(|fi| [0.0, 0.0, fi[2] / 10.0]).collect(),
        );
        assert!(matches!(err, Err(FsiCoupledError::NotConverged { .. })));
    }
}
