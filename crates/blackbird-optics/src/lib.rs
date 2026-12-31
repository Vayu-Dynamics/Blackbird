// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Optics & Photonic Integrated Circuits (`blackbird-optics`):
//! - [`ray`]: Snell refraction, Fresnel reflectance, Brewster/critical angles,
//!   paraxial ABCD matrices, and thick-lens lensmaker focal length.
//! - [`fdtd_2d`]: 2D TM Yee-cell FDTD wave propagator (`E_z`, `H_x`, `H_y`)
//!   for dielectric slabs & photonic waveguides.

pub mod fdtd_2d;
pub mod ray;

use blackbird_core::execution::{ExecutionError, SolverDescriptor};
use thiserror::Error;

pub use fdtd_2d::{run_fdtd_2d_tm, Fdtd2dConfig, Fdtd2dResult};
pub use ray::{
    abcd_free_space, abcd_mul, abcd_thin_lens, brewster_angle_rad, critical_angle_rad,
    fresnel_reflectance_s_p, snell_refract_angle_rad, thick_lens_focal_length_m, Abcd2,
};

#[derive(Debug, Error)]
pub enum OpticsError {
    #[error("invalid optical parameter '{field}': {reason}")]
    InvalidParam { field: &'static str, reason: String },
    #[error("total internal reflection (sin(theta_t) = {sin_t:.4} > 1)")]
    TotalInternalReflection { sin_t: f64 },
}

pub struct OpticsDescriptor;

impl SolverDescriptor for OpticsDescriptor {
    fn domain_id(&self) -> &'static str {
        "optics_pic"
    }
    fn supports_gpu(&self) -> bool {
        false
    }
    fn supports_ooc(&self) -> bool {
        false
    }
    fn estimate_bytes(&self, problem_size: usize) -> Result<u64, ExecutionError> {
        Ok((problem_size as u64).saturating_mul(24))
    }
}
