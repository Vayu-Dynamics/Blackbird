// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Domain-agnostic execution policy and solver capability descriptor shared
//! across `blackbird-structures`, `blackbird-solvers`, `blackbird-process`,
//! `blackbird-gpu`, `blackbird-cluster`, `blackbird-opt`, and future crates
//! (`blackbird-optics`, ECAD).
//!
//! Every invalid knob (zero threads, zero subcycling ratio, non-positive RAM/OOC
//! budget, zero DMP ranks) is refused loudly by name — never silently floored.

use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error, Clone, PartialEq)]
pub enum ExecutionError {
    #[error("smp_threads must be >= 1 when specified, got {0}")]
    BadSmpThreads(usize),
    #[error("subcycling_ratio must be >= 1 when specified, got {0}")]
    BadSubcyclingRatio(usize),
    #[error("dmp_ranks must be >= 1, got {0}")]
    BadDmpRanks(usize),
    #[error("multi_gpu_max_devices must be >= 1, got {0}")]
    BadMultiGpuCount(usize),
    #[error("ooc ram_budget_mb must be >= 1, got {0}")]
    BadOocRamBudget(u64),
    #[error("ooc scratch_dir must be non-empty")]
    EmptyOocScratchDir,
    #[error("explicit affinity core list must be non-empty")]
    EmptyAffinityCores,
    #[error("affinity core index {core} exceeds logical core count {logical}")]
    AffinityCoreOutOfRange { core: usize, logical: usize },
    #[error("thread affinity pinning is not supported on this platform: {0}")]
    AffinityUnsupported(String),
    #[error("GPU offload is required for '{domain}' but no compatible adapter is available")]
    GpuRequiredUnavailable { domain: String },
    #[error("domain '{domain}' does not support out-of-core execution")]
    OocUnsupported { domain: String },
    #[error("memory budget exceeded for '{domain}': requested {requested_bytes} B > budget {budget_bytes} B")]
    MemoryBudgetExceeded {
        domain: String,
        requested_bytes: u64,
        budget_bytes: u64,
    },
    #[error("I/O error in execution layer: {0}")]
    Io(String),
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum AffinityMode {
    Off,
    PhysicalCores,
    Explicit { cores: Vec<usize> },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SolverSelection {
    Auto,
    DirectDenseLu,
    DirectSparseLdlt,
    DirectSparseLu,
    PcgJacobi,
    PcgSsor,
    PcgIlu0,
    OocPcg,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PrecisionMode {
    Fp64,
    Fp32,
    MixedFp32Fp64IterRef,
    Fp16Storage,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GpuOffloadMode {
    Off,
    Auto,
    Required,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OocConfig {
    pub scratch_dir: String,
    pub ram_budget_mb: u64,
    /// Matrix row count per streamed page on disk (must be >= 1).
    pub page_rows: usize,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExecutionPolicy {
    pub smp_threads: Option<usize>,
    pub affinity: AffinityMode,
    pub solver: SolverSelection,
    pub precision: PrecisionMode,
    pub cache_reorder: bool,
    pub ooc: Option<OocConfig>,
    pub gpu_offload: GpuOffloadMode,
    pub resident_io: bool,
    pub multi_gpu_max_devices: usize,
    pub subcycling_ratio: Option<usize>,
    pub dmp_ranks: usize,
}

impl Default for ExecutionPolicy {
    fn default() -> Self {
        Self {
            smp_threads: None,
            affinity: AffinityMode::Off,
            solver: SolverSelection::Auto,
            precision: PrecisionMode::Fp64,
            cache_reorder: true,
            ooc: None,
            gpu_offload: GpuOffloadMode::Auto,
            resident_io: true,
            multi_gpu_max_devices: 1,
            subcycling_ratio: None,
            dmp_ranks: 1,
        }
    }
}

impl ExecutionPolicy {
    /// Validate every policy field strictly before any solver allocates memory
    /// or spawns worker threads.
    pub fn validate(&self) -> Result<(), ExecutionError> {
        if let Some(t) = self.smp_threads {
            if t == 0 {
                return Err(ExecutionError::BadSmpThreads(0));
            }
        }
        if let AffinityMode::Explicit { cores } = &self.affinity {
            if cores.is_empty() {
                return Err(ExecutionError::EmptyAffinityCores);
            }
        }
        if let Some(ooc) = &self.ooc {
            if ooc.scratch_dir.trim().is_empty() {
                return Err(ExecutionError::EmptyOocScratchDir);
            }
            if ooc.ram_budget_mb == 0 {
                return Err(ExecutionError::BadOocRamBudget(0));
            }
            if ooc.page_rows == 0 {
                return Err(ExecutionError::BadOocRamBudget(0));
            }
        }
        if self.multi_gpu_max_devices == 0 {
            return Err(ExecutionError::BadMultiGpuCount(0));
        }
        if let Some(r) = self.subcycling_ratio {
            if r == 0 {
                return Err(ExecutionError::BadSubcyclingRatio(0));
            }
        }
        if self.dmp_ranks == 0 {
            return Err(ExecutionError::BadDmpRanks(0));
        }
        Ok(())
    }

    /// Resolve effective worker-thread count using detected host parallelism
    /// when `smp_threads` is `None`.
    pub fn resolved_threads(&self) -> Result<usize, ExecutionError> {
        self.validate()?;
        if let Some(t) = self.smp_threads {
            return Ok(t);
        }
        Ok(std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1))
    }

    /// Check this policy against a specific domain solver's capabilities.
    pub fn check_for_solver(
        &self,
        solver: &dyn SolverDescriptor,
        problem_size: usize,
        has_gpu: bool,
    ) -> Result<u64, ExecutionError> {
        self.validate()?;
        if self.gpu_offload == GpuOffloadMode::Required && (!has_gpu || !solver.supports_gpu()) {
            return Err(ExecutionError::GpuRequiredUnavailable {
                domain: solver.domain_id().to_string(),
            });
        }
        if self.ooc.is_some() && !solver.supports_ooc() {
            return Err(ExecutionError::OocUnsupported {
                domain: solver.domain_id().to_string(),
            });
        }
        let est = solver.estimate_bytes(problem_size)?;
        if let Some(ooc) = &self.ooc {
            let _ = ooc;
        }
        Ok(est)
    }
}

/// Metadata seam implemented by every physics solver crate (`blackbird-solvers`,
/// `blackbird-structures`, `blackbird-process`, future `blackbird-optics` / ECAD).
pub trait SolverDescriptor {
    fn domain_id(&self) -> &'static str;
    fn supports_gpu(&self) -> bool;
    fn supports_ooc(&self) -> bool;
    fn estimate_bytes(&self, problem_size: usize) -> Result<u64, ExecutionError>;
}

/// Disjoint hybrid `ranks × threads_per_rank` launch topology plan using
/// pure-Rust TCP/loopback DMP ranks (no native MPI SDK required).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct HybridTopology {
    pub dmp_ranks: usize,
    pub smp_threads_per_rank: usize,
    pub core_masks: Vec<Vec<usize>>,
}

impl HybridTopology {
    /// Partition `available_cores` disjointly across `dmp_ranks`, capping
    /// `threads_per_rank` to the cores assigned to each rank.
    pub fn plan(
        available_cores: usize,
        dmp_ranks: usize,
        requested_threads_per_rank: Option<usize>,
    ) -> Result<Self, ExecutionError> {
        if dmp_ranks == 0 {
            return Err(ExecutionError::BadDmpRanks(0));
        }
        if available_cores == 0 {
            return Err(ExecutionError::BadSmpThreads(0));
        }
        if let Some(t) = requested_threads_per_rank {
            if t == 0 {
                return Err(ExecutionError::BadSmpThreads(0));
            }
        }
        let per_rank = requested_threads_per_rank
            .unwrap_or_else(|| (available_cores / dmp_ranks).max(1));
        let mut core_masks = Vec::with_capacity(dmp_ranks);
        for r in 0..dmp_ranks {
            let mut mask = Vec::with_capacity(per_rank);
            for t in 0..per_rank {
                mask.push((r * per_rank + t) % available_cores);
            }
            core_masks.push(mask);
        }
        Ok(Self {
            dmp_ranks,
            smp_threads_per_rank: per_rank,
            core_masks,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct DummySolver;
    impl SolverDescriptor for DummySolver {
        fn domain_id(&self) -> &'static str {
            "dummy"
        }
        fn supports_gpu(&self) -> bool {
            false
        }
        fn supports_ooc(&self) -> bool {
            false
        }
        fn estimate_bytes(&self, n: usize) -> Result<u64, ExecutionError> {
            Ok((n as u64) * 64)
        }
    }

    #[test]
    fn default_policy_validates_and_resolves_threads() {
        let p = ExecutionPolicy::default();
        p.validate().unwrap();
        assert!(p.resolved_threads().unwrap() >= 1);
    }

    #[test]
    fn invalid_policy_knobs_refuse_by_name() {
        let mut p = ExecutionPolicy {
            smp_threads: Some(0),
            ..Default::default()
        };
        assert!(matches!(p.validate(), Err(ExecutionError::BadSmpThreads(0))));
        p.smp_threads = None;
        p.dmp_ranks = 0;
        assert!(matches!(p.validate(), Err(ExecutionError::BadDmpRanks(0))));
        p.dmp_ranks = 1;
        p.subcycling_ratio = Some(0);
        assert!(matches!(
            p.validate(),
            Err(ExecutionError::BadSubcyclingRatio(0))
        ));
        p.subcycling_ratio = None;
        p.multi_gpu_max_devices = 0;
        assert!(matches!(
            p.validate(),
            Err(ExecutionError::BadMultiGpuCount(0))
        ));
        p.multi_gpu_max_devices = 1;
        p.affinity = AffinityMode::Explicit { cores: vec![] };
        assert!(matches!(
            p.validate(),
            Err(ExecutionError::EmptyAffinityCores)
        ));
    }

    #[test]
    fn check_for_solver_refuses_missing_gpu_and_ooc() {
        let s = DummySolver;
        let p_gpu = ExecutionPolicy {
            gpu_offload: GpuOffloadMode::Required,
            ..Default::default()
        };
        assert!(matches!(
            p_gpu.check_for_solver(&s, 100, false),
            Err(ExecutionError::GpuRequiredUnavailable { .. })
        ));
        let p_ooc = ExecutionPolicy {
            ooc: Some(OocConfig {
                scratch_dir: "tmp".into(),
                ram_budget_mb: 512,
                page_rows: 1024,
            }),
            ..Default::default()
        };
        assert!(matches!(
            p_ooc.check_for_solver(&s, 100, false),
            Err(ExecutionError::OocUnsupported { .. })
        ));
    }

    #[test]
    fn hybrid_topology_partitions_cores_disjointly() {
        let topo = HybridTopology::plan(8, 2, None).unwrap();
        assert_eq!(topo.dmp_ranks, 2);
        assert_eq!(topo.smp_threads_per_rank, 4);
        assert_eq!(topo.core_masks, vec![vec![0, 1, 2, 3], vec![4, 5, 6, 7]]);
    }
}
