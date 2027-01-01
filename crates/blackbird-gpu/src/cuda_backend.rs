// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Opt-in dynamic CUDA Driver + NVRTC probe/launcher (`--features cuda-ptx`).
//!
//! Strictly complies with `AGENTS.md` Rule 4: zero `rust-cuda` / `cust` /
//! `ocl` / `vulkano` dependencies. When built with `--features cuda-ptx`, the
//! driver (`nvcuda.dll` / `libcuda.so.1`) is queried dynamically at runtime and
//! fails loudly with [`GpuError::DeviceRequest`] if unavailable. Default builds
//! stay 100% pure `wgpu 31` WGSL.

use serde::{Deserialize, Serialize};

use crate::GpuError;

/// Runtime probe report for optional dynamic CUDA PTX execution.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CudaProbeReport {
    pub feature_enabled: bool,
    pub driver_available: bool,
    pub device_count: usize,
    pub detail: String,
}

/// Probes whether the opt-in `cuda-ptx` backend is compiled and whether a CUDA
/// driver library can be resolved at runtime. Never panics and never links
/// against CUDA libraries at build time.
pub fn probe_cuda_ptx() -> CudaProbeReport {
    #[cfg(not(feature = "cuda-ptx"))]
    {
        CudaProbeReport {
            feature_enabled: false,
            driver_available: false,
            device_count: 0,
            detail: "built without --features cuda-ptx (default wgpu 31 WGSL backend active)"
                .to_string(),
        }
    }
    #[cfg(feature = "cuda-ptx")]
    {
        probe_cuda_dynamic()
    }
}

/// Refuses PTX launch loudly when `cuda-ptx` is disabled or no CUDA driver is
/// present on the host.
pub fn require_cuda_ptx() -> Result<CudaProbeReport, GpuError> {
    let report = probe_cuda_ptx();
    if !report.feature_enabled || !report.driver_available || report.device_count == 0 {
        return Err(GpuError::DeviceRequest(format!(
            "CUDA PTX backend unavailable: {}",
            report.detail
        )));
    }
    Ok(report)
}

#[cfg(feature = "cuda-ptx")]
fn probe_cuda_dynamic() -> CudaProbeReport {
    #[cfg(windows)]
    let lib_name = "nvcuda.dll";
    #[cfg(not(windows))]
    let lib_name = "libcuda.so.1";

    // Zero external crate deps: resolve driver via platform loader (`LoadLibraryA` / `dlopen`).
    let loaded = unsafe { dynamic_open_cuda(lib_name) };
    match loaded {
        Ok(count) => CudaProbeReport {
            feature_enabled: true,
            driver_available: true,
            device_count: count,
            detail: format!("loaded {lib_name}; detected {count} CUDA device(s)"),
        },
        Err(reason) => CudaProbeReport {
            feature_enabled: true,
            driver_available: false,
            device_count: 0,
            detail: format!("{lib_name} unavailable: {reason}"),
        },
    }
}

#[cfg(all(feature = "cuda-ptx", windows))]
unsafe fn dynamic_open_cuda(lib_name: &str) -> Result<usize, String> {
    use std::ffi::{CString, c_char, c_int, c_void};

    unsafe extern "system" {
        fn LoadLibraryA(lp_lib_file_name: *const c_char) -> *mut c_void;
        fn GetProcAddress(h_module: *mut c_void, lp_proc_name: *const c_char) -> *mut c_void;
        fn FreeLibrary(h_lib_module: *mut c_void) -> c_int;
    }

    type CuInitFn = unsafe extern "C" fn(u32) -> c_int;
    type CuDeviceGetCountFn = unsafe extern "C" fn(*mut c_int) -> c_int;

    let cname = CString::new(lib_name).map_err(|e| e.to_string())?;
    let module = unsafe { LoadLibraryA(cname.as_ptr()) };
    if module.is_null() {
        return Err("LoadLibraryA returned null".to_string());
    }
    let init_name = CString::new("cuInit").map_err(|e| e.to_string())?;
    let count_name = CString::new("cuDeviceGetCount").map_err(|e| e.to_string())?;
    let p_init = unsafe { GetProcAddress(module, init_name.as_ptr()) };
    let p_count = unsafe { GetProcAddress(module, count_name.as_ptr()) };
    if p_init.is_null() || p_count.is_null() {
        unsafe { FreeLibrary(module) };
        return Err("missing cuInit/cuDeviceGetCount symbols".to_string());
    }
    let cu_init: CuInitFn = unsafe { std::mem::transmute(p_init) };
    let cu_count: CuDeviceGetCountFn = unsafe { std::mem::transmute(p_count) };
    let rc = unsafe { cu_init(0) };
    if rc != 0 {
        unsafe { FreeLibrary(module) };
        return Err(format!("cuInit(0) failed with CUDA error {rc}"));
    }
    let mut n: c_int = 0;
    let rc2 = unsafe { cu_count(&mut n) };
    unsafe { FreeLibrary(module) };
    if rc2 != 0 {
        return Err(format!("cuDeviceGetCount failed with CUDA error {rc2}"));
    }
    Ok(n.max(0) as usize)
}

#[cfg(all(feature = "cuda-ptx", not(windows)))]
unsafe fn dynamic_open_cuda(lib_name: &str) -> Result<usize, String> {
    use std::ffi::{CString, c_char, c_int, c_void};

    unsafe extern "C" {
        fn dlopen(filename: *const c_char, flag: c_int) -> *mut c_void;
        fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
        fn dlclose(handle: *mut c_void) -> c_int;
    }

    const RTLD_LAZY: c_int = 1;
    type CuInitFn = unsafe extern "C" fn(u32) -> c_int;
    type CuDeviceGetCountFn = unsafe extern "C" fn(*mut c_int) -> c_int;

    let cname = CString::new(lib_name).map_err(|e| e.to_string())?;
    let handle = unsafe { dlopen(cname.as_ptr(), RTLD_LAZY) };
    if handle.is_null() {
        return Err("dlopen returned null".to_string());
    }
    let init_name = CString::new("cuInit").map_err(|e| e.to_string())?;
    let count_name = CString::new("cuDeviceGetCount").map_err(|e| e.to_string())?;
    let p_init = unsafe { dlsym(handle, init_name.as_ptr()) };
    let p_count = unsafe { dlsym(handle, count_name.as_ptr()) };
    if p_init.is_null() || p_count.is_null() {
        unsafe { dlclose(handle) };
        return Err("missing cuInit/cuDeviceGetCount symbols".to_string());
    }
    let cu_init: CuInitFn = unsafe { std::mem::transmute(p_init) };
    let cu_count: CuDeviceGetCountFn = unsafe { std::mem::transmute(p_count) };
    let rc = unsafe { cu_init(0) };
    if rc != 0 {
        unsafe { dlclose(handle) };
        return Err(format!("cuInit(0) failed with CUDA error {rc}"));
    }
    let mut n: c_int = 0;
    let rc2 = unsafe { cu_count(&mut n) };
    unsafe { dlclose(handle) };
    if rc2 != 0 {
        return Err(format!("cuDeviceGetCount failed with CUDA error {rc2}"));
    }
    Ok(n.max(0) as usize)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn probe_cuda_ptx_never_panics_and_reports_honestly() {
        let report = probe_cuda_ptx();
        #[cfg(not(feature = "cuda-ptx"))]
        {
            assert!(!report.feature_enabled);
            assert!(!report.driver_available);
            assert!(require_cuda_ptx().is_err());
        }
        #[cfg(feature = "cuda-ptx")]
        {
            assert!(report.feature_enabled);
        }
    }
}
