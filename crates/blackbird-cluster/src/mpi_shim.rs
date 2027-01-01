// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Opt-in runtime probe for native MPI shared libraries (`--features mpi`).
//!
//! Default builds use pure-Rust [`crate::tcp_transport::TcpMeshTransport`] or
//! [`crate::comm::ThreadRankTeam`] with zero MPI SDK dependency. When built
//! with `--features mpi`, this module dynamically checks for `msmpi.dll`
//! (Windows) or `libmpi.so` (Linux) and fails loudly if unavailable.

use serde::{Deserialize, Serialize};

use crate::comm::ClusterError;

/// Runtime probe report for the optional native MPI dynamic backend.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MpiProbeReport {
    pub feature_enabled: bool,
    pub library_available: bool,
    pub library_name: String,
    pub detail: String,
}

/// Probes whether `--features mpi` is enabled and whether a native MPI shared
/// library can be loaded dynamically at runtime.
pub fn probe_mpi_runtime() -> MpiProbeReport {
    #[cfg(not(feature = "mpi"))]
    {
        MpiProbeReport {
            feature_enabled: false,
            library_available: false,
            library_name: String::new(),
            detail: "built without --features mpi (default pure-Rust TcpMeshTransport active)"
                .to_string(),
        }
    }
    #[cfg(feature = "mpi")]
    {
        probe_mpi_dynamic()
    }
}

/// Fails loudly if native MPI execution is requested when unavailable.
pub fn require_mpi_runtime() -> Result<MpiProbeReport, ClusterError> {
    let report = probe_mpi_runtime();
    if !report.feature_enabled || !report.library_available {
        return Err(ClusterError::VtkParse(format!(
            "native MPI backend unavailable: {}",
            report.detail
        )));
    }
    Ok(report)
}

#[cfg(feature = "mpi")]
fn probe_mpi_dynamic() -> MpiProbeReport {
    #[cfg(windows)]
    let candidates: &[&str] = &["msmpi.dll"];
    #[cfg(not(windows))]
    let candidates: &[&str] = &["libmpi.so", "libmpi.so.40", "libmpi.so.12"];

    for &lib in candidates {
        if dynamic_lib_has_mpi_init(lib) {
            return MpiProbeReport {
                feature_enabled: true,
                library_available: true,
                library_name: lib.to_string(),
                detail: format!("loaded {lib} with MPI_Init symbol"),
            };
        }
    }
    MpiProbeReport {
        feature_enabled: true,
        library_available: false,
        library_name: String::new(),
        detail: format!("none of {:?} could be loaded with MPI_Init", candidates),
    }
}

#[cfg(all(feature = "mpi", windows))]
fn dynamic_lib_has_mpi_init(lib_name: &str) -> bool {
    use std::ffi::{CString, c_char, c_int, c_void};

    unsafe extern "system" {
        fn LoadLibraryA(lp_lib_file_name: *const c_char) -> *mut c_void;
        fn GetProcAddress(h_module: *mut c_void, lp_proc_name: *const c_char) -> *mut c_void;
        fn FreeLibrary(h_lib_module: *mut c_void) -> c_int;
    }

    let Ok(cname) = CString::new(lib_name) else {
        return false;
    };
    let Ok(sym) = CString::new("MPI_Init") else {
        return false;
    };
    let module = unsafe { LoadLibraryA(cname.as_ptr()) };
    if module.is_null() {
        return false;
    }
    let proc_ptr = unsafe { GetProcAddress(module, sym.as_ptr()) };
    unsafe { FreeLibrary(module) };
    !proc_ptr.is_null()
}

#[cfg(all(feature = "mpi", not(windows)))]
fn dynamic_lib_has_mpi_init(lib_name: &str) -> bool {
    use std::ffi::{CString, c_char, c_int, c_void};

    unsafe extern "C" {
        fn dlopen(filename: *const c_char, flag: c_int) -> *mut c_void;
        fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
        fn dlclose(handle: *mut c_void) -> c_int;
    }

    const RTLD_LAZY: c_int = 1;
    let Ok(cname) = CString::new(lib_name) else {
        return false;
    };
    let Ok(sym) = CString::new("MPI_Init") else {
        return false;
    };
    let handle = unsafe { dlopen(cname.as_ptr(), RTLD_LAZY) };
    if handle.is_null() {
        return false;
    }
    let proc_ptr = unsafe { dlsym(handle, sym.as_ptr()) };
    unsafe { dlclose(handle) };
    !proc_ptr.is_null()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn probe_mpi_runtime_reports_honestly() {
        let r = probe_mpi_runtime();
        #[cfg(not(feature = "mpi"))]
        {
            assert!(!r.feature_enabled);
            assert!(!r.library_available);
            assert!(require_mpi_runtime().is_err());
        }
        #[cfg(feature = "mpi")]
        {
            assert!(r.feature_enabled);
        }
    }
}
