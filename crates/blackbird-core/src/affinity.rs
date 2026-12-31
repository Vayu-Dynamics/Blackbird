// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Host CPU topology discovery and OS thread-affinity pinning.
//!
//! Uses lightweight pure-Rust logic on Windows (`kernel32` FFI:
//! `SetThreadAffinityMask` / `GetCurrentThread`) and Linux
//! (`sched_setaffinity` / `/sys/devices/system/cpu`). Other platforms fail
//! loudly with [`ExecutionError::AffinityUnsupported`].

use serde::{Deserialize, Serialize};

use crate::execution::{AffinityMode, ExecutionError};

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CpuTopology {
    pub logical_cores: usize,
    pub physical_core_ids: Vec<usize>,
}

/// Detect logical and representative physical core indices for the current host.
pub fn detect_cpu_topology() -> CpuTopology {
    let logical = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1);

    #[cfg(target_os = "linux")]
    let physical = detect_linux_physical_cores(logical);
    #[cfg(not(target_os = "linux"))]
    let physical = (0..logical).collect::<Vec<_>>();

    CpuTopology {
        logical_cores: logical,
        physical_core_ids: physical,
    }
}

#[cfg(target_os = "linux")]
fn detect_linux_physical_cores(logical: usize) -> Vec<usize> {
    use std::collections::BTreeSet;
    let mut seen_packages_cores = BTreeSet::new();
    let mut out = Vec::new();
    for cpu in 0..logical {
        let pkg_path = format!("/sys/devices/system/cpu/cpu{cpu}/topology/physical_package_id");
        let core_path = format!("/sys/devices/system/cpu/cpu{cpu}/topology/core_id");
        if let (Ok(pkg), Ok(core)) = (
            std::fs::read_to_string(&pkg_path),
            std::fs::read_to_string(&core_path),
        ) {
            if let (Ok(p), Ok(c)) = (pkg.trim().parse::<usize>(), core.trim().parse::<usize>()) {
                if seen_packages_cores.insert((p, c)) {
                    out.push(cpu);
                }
            }
        }
    }
    if out.is_empty() {
        (0..logical).collect()
    } else {
        out
    }
}

/// Compute the validated logical core indices selected by `mode`.
pub fn resolve_affinity_cores(
    mode: &AffinityMode,
    topo: &CpuTopology,
) -> Result<Vec<usize>, ExecutionError> {
    match mode {
        AffinityMode::Off => Ok(Vec::new()),
        AffinityMode::PhysicalCores => Ok(topo.physical_core_ids.clone()),
        AffinityMode::Explicit { cores } => {
            if cores.is_empty() {
                return Err(ExecutionError::EmptyAffinityCores);
            }
            for &c in cores {
                if c >= topo.logical_cores {
                    return Err(ExecutionError::AffinityCoreOutOfRange {
                        core: c,
                        logical: topo.logical_cores,
                    });
                }
            }
            Ok(cores.clone())
        }
    }
}

/// Pin the calling OS thread to a single logical core index.
pub fn pin_current_thread(core_id: usize) -> Result<(), ExecutionError> {
    let topo = detect_cpu_topology();
    if core_id >= topo.logical_cores {
        return Err(ExecutionError::AffinityCoreOutOfRange {
            core: core_id,
            logical: topo.logical_cores,
        });
    }
    pin_current_thread_os(core_id)
}

#[cfg(windows)]
fn pin_current_thread_os(core_id: usize) -> Result<(), ExecutionError> {
    if core_id >= usize::BITS as usize {
        return Err(ExecutionError::AffinityUnsupported(format!(
            "core_id {core_id} exceeds single-group affinity mask width"
        )));
    }
    extern "system" {
        fn GetCurrentThread() -> *mut core::ffi::c_void;
        fn SetThreadAffinityMask(thread: *mut core::ffi::c_void, mask: usize) -> usize;
    }
    let mask = 1usize << core_id;
    let prev = unsafe { SetThreadAffinityMask(GetCurrentThread(), mask) };
    if prev == 0 {
        return Err(ExecutionError::AffinityUnsupported(
            std::io::Error::last_os_error().to_string(),
        ));
    }
    Ok(())
}

#[cfg(target_os = "linux")]
fn pin_current_thread_os(core_id: usize) -> Result<(), ExecutionError> {
    if core_id >= 1024 {
        return Err(ExecutionError::AffinityUnsupported(format!(
            "core_id {core_id} exceeds cpu_set_t width (1024)"
        )));
    }
    #[repr(C)]
    struct CpuSet {
        bits: [u64; 16],
    }
    extern "C" {
        fn sched_setaffinity(pid: i32, cpusetsize: usize, mask: *const CpuSet) -> i32;
    }
    let mut set = CpuSet { bits: [0; 16] };
    set.bits[core_id / 64] |= 1u64 << (core_id % 64);
    let rc = unsafe { sched_setaffinity(0, core::mem::size_of::<CpuSet>(), &set) };
    if rc != 0 {
        return Err(ExecutionError::AffinityUnsupported(
            std::io::Error::last_os_error().to_string(),
        ));
    }
    Ok(())
}

#[cfg(not(any(windows, target_os = "linux")))]
fn pin_current_thread_os(_core_id: usize) -> Result<(), ExecutionError> {
    Err(ExecutionError::AffinityUnsupported(
        std::env::consts::OS.to_string(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn topology_reports_at_least_one_core_and_refuses_oob() {
        let topo = detect_cpu_topology();
        assert!(topo.logical_cores >= 1);
        assert!(!topo.physical_core_ids.is_empty());
        let bad = AffinityMode::Explicit {
            cores: vec![topo.logical_cores + 10],
        };
        assert!(matches!(
            resolve_affinity_cores(&bad, &topo),
            Err(ExecutionError::AffinityCoreOutOfRange { .. })
        ));
    }

    #[cfg(any(windows, target_os = "linux"))]
    #[test]
    fn pin_current_thread_to_core_zero_succeeds() {
        let res = pin_current_thread(0);
        assert!(res.is_ok(), "pin failed: {res:?}");
    }
}
