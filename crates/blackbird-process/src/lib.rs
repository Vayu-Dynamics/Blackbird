// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Manufacturing & thermal process simulation crate (`blackbird-process`):
//! - [`am`]: Layer-by-layer **Additive Manufacturing (AM)** inherent-strain
//!   distortion & build-plate release springback.
//! - [`ded`]: **Directed Energy Deposition (DED)** moving Goldak
//!   double-ellipsoidal laser/wire heat source, toolpath deposition, and
//!   analytic Rosenthal moving point-source reference.

pub mod am;
pub mod ded;

use blackbird_core::execution::{ExecutionError, SolverDescriptor};
use thiserror::Error;

pub use am::{
    simulate_am_cantilever_distortion, AmCantileverConfig, AmCantileverResult, AmLayerResult,
};
pub use ded::{
    goldak_heat_flux, rosenthal_temperature_k, simulate_ded_toolpath, DedConfig, DedResult,
    DedWaypoint, GoldakParams,
};

#[derive(Debug, Error)]
pub enum ProcessError {
    #[error("invalid process parameter '{field}': {reason}")]
    InvalidParam { field: &'static str, reason: String },
    #[error("empty DED toolpath")]
    EmptyToolpath,
}

/// Shared execution descriptor for `blackbird-process` solvers.
pub struct AmDedDescriptor;

impl SolverDescriptor for AmDedDescriptor {
    fn domain_id(&self) -> &'static str {
        "am_ded"
    }
    fn supports_gpu(&self) -> bool {
        false
    }
    fn supports_ooc(&self) -> bool {
        false
    }
    fn estimate_bytes(&self, problem_size: usize) -> Result<u64, ExecutionError> {
        Ok((problem_size as u64).saturating_mul(256))
    }
}
