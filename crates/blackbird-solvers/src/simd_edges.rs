// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Deprecated alias for [`crate::edge_reduce`].
//!
//! Renamed honestly because this helper provides flat-CSR deterministic
//! lock-free parallel reduction (not hardware SIMD/AoSoA auto-vectorization).

#[deprecated(note = "renamed to blackbird_solvers::edge_reduce (honest CSR reduction, not hardware SIMD)")]
pub use crate::edge_reduce::{CellEdgeCsr, FvmEdge, evaluate_and_reduce_edges_csr};
