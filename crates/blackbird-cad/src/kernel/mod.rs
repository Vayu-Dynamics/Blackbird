// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Backend-neutral exact geometry kernel interface (Milestone 1).
//!
//! Blackbird's CAD layer is mesh-first; this module adds the replaceable seam
//! for an exact solid kernel. The first backend is an external FreeCAD
//! (`freecadcmd`) worker speaking the versioned `bb-geom/1` JSON protocol.
//! No GPL/LGPL code is linked: the backend is a child process (AGENTS.md
//! section 4). If no backend executable is available the call fails with
//! [`KernelError::Unavailable`] naming what to install; it never falls back to
//! a mesh silently.

pub mod cache;
pub mod error;
pub mod external;
pub mod freecad;
pub mod mock;
pub mod occt;
pub mod protocol;

pub use cache::{CachedTessellation, TessellationCache};
pub use error::KernelError;
pub use external::{
    discover_external_kernel, ExternalDriver, ExternalKernel, ExternalKernelConfig, TempWorkspace,
};
pub use freecad::{freecad_capabilities, freecad_driver_script, freecad_version};
pub use mock::MockKernel;
pub use occt::{occt_capabilities, occt_driver_script, OCCT_BACKEND};
pub use protocol::{
    BooleanOp, GeometryOperation, GeometryRequest, GeometryResponse, KernelCapabilities,
    KernelEdge, KernelFace, KernelTopology, MeasuredProperties, OutputSpec, PlaneFrame,
    RequestLimits, ResponseError, TessellationOptions, TessellationProvenance,
    DEFAULT_MAX_OUTPUT_BYTES, DEFAULT_TIMEOUT_MS, MAX_TIMEOUT_MS, MIN_TIMEOUT_MS, PROTOCOL_ID,
};

use blackbird_core::cancel::CancelToken;
use serde::{Deserialize, Serialize};

/// Static identity of a kernel backend.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct KernelInfo {
    pub backend: String,
    pub protocol: String,
    /// Executable used by an external backend, if any.
    pub executable: Option<String>,
    /// Version reported before a live probe, if known.
    pub version_hint: Option<String>,
}

/// Result of a live health check.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct KernelHealth {
    pub healthy: bool,
    pub detail: String,
    pub backend_version: Option<String>,
}

/// Result of a live capability probe.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct KernelProbe {
    pub info: KernelInfo,
    pub health: KernelHealth,
    pub capabilities: KernelCapabilities,
}

/// A geometry backend. All long operations accept a [`CancelToken`] and must
/// honour it (an external worker is killed on cancellation).
pub trait GeometryKernel: Send + Sync {
    fn info(&self) -> KernelInfo;

    /// Live health + capability probe. Fails with
    /// [`KernelError::Unavailable`] when the backend executable is missing.
    fn probe(&self, cancel: &CancelToken) -> Result<KernelProbe, KernelError>;

    /// Executes one validated protocol request.
    fn execute(
        &self,
        request: &GeometryRequest,
        cancel: &CancelToken,
    ) -> Result<GeometryResponse, KernelError>;

    /// Convenience health check over the `health` operation.
    fn health(&self, cancel: &CancelToken) -> Result<KernelHealth, KernelError> {
        let request = GeometryRequest::new("health", GeometryOperation::Health);
        let response = self.execute(&request, cancel)?;
        if response.ok {
            Ok(KernelHealth {
                healthy: true,
                detail: format!("{} backend answered health", response.backend),
                backend_version: response.backend_version,
            })
        } else {
            Err(response.into_error("health"))
        }
    }
}

/// Unique temporary workspace directory for one request. Removed on drop.
/// Paths are created under the OS temp directory; a caller may pass own output
/// paths outside the workspace if it wants to keep them.
pub fn make_temp_workspace(request_id: &str) -> Result<TempWorkspace, KernelError> {
    use std::sync::atomic::{AtomicU64, Ordering};
    static NEXT: AtomicU64 = AtomicU64::new(0);

    let nonce = NEXT.fetch_add(1, Ordering::SeqCst);
    let pid = std::process::id();
    let mut safe: String = request_id
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .take(48)
        .collect();
    if safe.is_empty() {
        safe.push_str("request");
    }
    let dir = std::env::temp_dir().join(format!("bb-geom-{safe}-{pid}-{nonce}"));
    std::fs::create_dir_all(&dir).map_err(|e| {
        KernelError::Io(format!(
            "could not create kernel temp dir '{}': {e}",
            dir.display()
        ))
    })?;
    Ok(TempWorkspace { path: dir })
}
