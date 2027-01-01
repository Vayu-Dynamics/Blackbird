// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Distributed MPI-style rank communication, recursive coordinate bisection
//! (RCB) domain decomposition, multi-GPU adapter pooling, and HPC case export.

pub mod comm;
pub mod esri_grid;
pub mod export;
pub mod openfoam_adapter;
pub mod su2_adapter;
pub mod job9;
pub mod mpi_shim;
pub mod partition;
pub mod tcp_transport;
pub mod truth;

pub use comm::{MultiGpuInventory, RankCommunicator, ThreadRankTeam, probe_multi_gpu_inventory};
pub use mpi_shim::{MpiProbeReport, probe_mpi_runtime, require_mpi_runtime};
pub use tcp_transport::TcpMeshTransport;
pub use export::{export_su2_case, export_su2_case_with_temperature};
pub use openfoam_adapter::{
    parse_openfoam_log_residuals, write_openfoam_case_dicts, FoamResidual, OpenFoamCaseSpec,
};
pub use su2_adapter::{parse_su2_history_csv, Su2HistorySummary, Su2ResidualRow};
pub use esri_grid::{ESRI_DEFAULT_NODATA, EsriGrid, parse_esri_grid};
pub use job9::{
    Job9Report, SlabDiffusionResult, VtkFileInfo, export_field_vtk, parse_field_vtk_scalars,
    parse_field_vtk_file, run_job9_report, run_slab_diffusion,
};
pub use partition::{LbmSlab, MeshPartition, partition_lbm_slabs, partition_mesh_rcb};
pub use truth::{TruthReport, TruthRow, run_truth_sweep};
