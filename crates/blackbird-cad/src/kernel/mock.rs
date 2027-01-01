// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Deterministic in-memory kernel backend for tests and UI previews.
//!
//! `MockKernel` never touches the filesystem and never pretends to be a real
//! geometry kernel: responses carry `backend = "mock"` and
//! `backend_version = "mock-1"`. It exists so callers, cancellation paths and
//! error mapping can be tested without FreeCAD installed. It writes no STEP or
//! STL file; operations that require output files echo the requested paths and
//! the caller's real backend is responsible for producing them.

use std::time::Duration;

use blackbird_core::cancel::CancelToken;

use super::error::KernelError;
use super::protocol::{
    GeometryOperation, GeometryRequest, GeometryResponse, KernelCapabilities, MeasuredProperties,
    PROTOCOL_ID,
};
use super::{GeometryKernel, KernelHealth, KernelInfo, KernelProbe};

const MOCK_BACKEND: &str = "mock";
const MOCK_VERSION: &str = "mock-1";

fn all_capabilities() -> KernelCapabilities {
    KernelCapabilities {
        make_box: true,
        make_cylinder: true,
        boolean: true,
        fillet: true,
        chamfer: true,
        shell: true,
        step_import: true,
        step_export: true,
        tessellation: true,
        measurement: true,
        extrude_profile: true,
        extrude_wire: true,
        pocket: true,
        pocket_wire: true,
        hole: true,
        transform: true,
        mirror: true,
        pattern: true,
        revolve: false,
        sweep: false,
        loft: false,
        draft: false,
        topology: false,
        formats: vec!["step_ap214".into(), "stl".into()],
    }
}

#[derive(Debug, Clone)]
enum MockMode {
    Normal,
    Unavailable { detail: String },
}

/// Deterministic mock geometry backend.
#[derive(Debug, Clone)]
pub struct MockKernel {
    capabilities: KernelCapabilities,
    mode: MockMode,
    delay: Duration,
}

impl Default for MockKernel {
    fn default() -> Self {
        Self::new()
    }
}

impl MockKernel {
    /// A healthy mock that advertises every implemented operation.
    pub fn new() -> Self {
        Self {
            capabilities: all_capabilities(),
            mode: MockMode::Normal,
            delay: Duration::ZERO,
        }
    }

    /// A mock that refuses `operation` with [`KernelError::Unsupported`].
    /// `operation` is the protocol operation name (`make_box`, `fillet`, ...).
    pub fn unsupported(operation: &str) -> Self {
        let mut kernel = Self::new();
        let caps = &mut kernel.capabilities;
        match operation {
            "capabilities" | "health" => {}
            "make_box" => caps.make_box = false,
            "make_cylinder" => caps.make_cylinder = false,
            "boolean" => caps.boolean = false,
            "fillet" => caps.fillet = false,
            "chamfer" => caps.chamfer = false,
            "shell" => caps.shell = false,
            "extrude_profile" => caps.extrude_profile = false,
            "extrude_wire" => caps.extrude_wire = false,
            "pocket" => caps.pocket = false,
            "pocket_wire" => caps.pocket_wire = false,
            "hole" => caps.hole = false,
            "transform_solid" => caps.transform = false,
            "mirror_solid" => caps.mirror = false,
            "linear_pattern_solid" => caps.pattern = false,
            "tessellate" => caps.tessellation = false,
            "measure" => caps.measurement = false,
            _ => {
                // Unknown operation name: disable everything so any real
                // request on this kernel is refused, preserving the caller's
                // intent to observe an Unsupported error.
                caps.make_box = false;
                caps.make_cylinder = false;
                caps.boolean = false;
                caps.fillet = false;
                caps.chamfer = false;
                caps.shell = false;
                caps.step_import = false;
                caps.step_export = false;
                caps.tessellation = false;
                caps.measurement = false;
            }
        }
        kernel
    }

    /// A mock whose backend executable is "missing".
    pub fn unavailable() -> Self {
        Self {
            capabilities: all_capabilities(),
            mode: MockMode::Unavailable {
                detail: "mock backend configured as unavailable".into(),
            },
            delay: Duration::ZERO,
        }
    }

    /// A mock that waits `delay` before answering, honouring cancellation
    /// while it waits. Used to test timeout/cancel plumbing.
    pub fn slow(delay: Duration) -> Self {
        Self {
            capabilities: all_capabilities(),
            mode: MockMode::Normal,
            delay,
        }
    }

    pub fn capabilities(&self) -> &KernelCapabilities {
        &self.capabilities
    }

    fn wait(&self, operation: &str, cancel: &CancelToken) -> Result<(), KernelError> {
        if cancel.is_cancelled() {
            return Err(KernelError::Cancelled {
                operation: operation.to_string(),
            });
        }
        if self.delay.is_zero() {
            return Ok(());
        }
        let started = std::time::Instant::now();
        while started.elapsed() < self.delay {
            if cancel.is_cancelled() {
                return Err(KernelError::Cancelled {
                    operation: operation.to_string(),
                });
            }
            let remaining = self.delay.saturating_sub(started.elapsed());
            std::thread::sleep(remaining.min(Duration::from_millis(5)));
        }
        if cancel.is_cancelled() {
            return Err(KernelError::Cancelled {
                operation: operation.to_string(),
            });
        }
        Ok(())
    }

    fn check_available(&self) -> Result<(), KernelError> {
        match &self.mode {
            MockMode::Normal => Ok(()),
            MockMode::Unavailable { detail } => Err(KernelError::Unavailable {
                backend: MOCK_BACKEND.to_string(),
                detail: detail.clone(),
                remedy: "configure a real geometry backend (see GeometryKernel docs)".into(),
            }),
        }
    }
}

fn response_stub(request: &GeometryRequest) -> GeometryResponse {
    GeometryResponse {
        protocol: PROTOCOL_ID.to_string(),
        request_id: request.request_id.clone(),
        backend: MOCK_BACKEND.to_string(),
        backend_version: Some(MOCK_VERSION.to_string()),
        ok: true,
        capabilities: None,
        output_step: None,
        output_tessellation: None,
        tessellation_triangles: None,
        measured: None,
        topology: None,
        tessellation_provenance: None,
        error: None,
    }
}

impl GeometryKernel for MockKernel {
    fn info(&self) -> KernelInfo {
        KernelInfo {
            backend: MOCK_BACKEND.to_string(),
            protocol: PROTOCOL_ID.to_string(),
            executable: None,
            version_hint: Some(MOCK_VERSION.to_string()),
        }
    }

    fn probe(&self, cancel: &CancelToken) -> Result<KernelProbe, KernelError> {
        self.wait("capabilities", cancel)?;
        self.check_available()?;
        Ok(KernelProbe {
            info: self.info(),
            health: KernelHealth {
                healthy: true,
                detail: "mock backend answered the capability probe".into(),
                backend_version: Some(MOCK_VERSION.to_string()),
            },
            capabilities: self.capabilities.clone(),
        })
    }

    fn execute(
        &self,
        request: &GeometryRequest,
        cancel: &CancelToken,
    ) -> Result<GeometryResponse, KernelError> {
        let operation = request.operation.name();
        request.validate()?;
        self.wait(operation, cancel)?;
        self.check_available()?;
        if !self.capabilities.supports_operation(&request.operation) {
            return Err(KernelError::Unsupported {
                backend: MOCK_BACKEND.to_string(),
                operation: operation.to_string(),
                detail: "capability is disabled on this mock kernel".into(),
            });
        }

        let mut response = response_stub(request);
        match &request.operation {
            GeometryOperation::Capabilities => {
                response.capabilities = Some(self.capabilities.clone());
            }
            GeometryOperation::Health => {}
            GeometryOperation::MakeBox {
                width_m,
                height_m,
                depth_m,
            } => {
                let (w, h, d) = (*width_m, *height_m, *depth_m);
                response.output_step = request.output.step_path.clone();
                response.measured = Some(MeasuredProperties {
                    volume_m3: Some(w * h * d),
                    area_m2: Some(2.0 * (w * h + w * d + h * d)),
                    bbox_min_m: Some([0.0, 0.0, 0.0]),
                    bbox_max_m: Some([w, h, d]),
                });
            }
            GeometryOperation::MakeCylinder { radius_m, height_m } => {
                let (r, h) = (*radius_m, *height_m);
                response.output_step = request.output.step_path.clone();
                response.measured = Some(MeasuredProperties {
                    volume_m3: Some(std::f64::consts::PI * r * r * h),
                    area_m2: Some(2.0 * std::f64::consts::PI * r * (r + h)),
                    bbox_min_m: Some([0.0, 0.0, 0.0]),
                    bbox_max_m: Some([2.0 * r, 2.0 * r, h]),
                });
            }
            GeometryOperation::Boolean { .. }
            | GeometryOperation::Fillet { .. }
            | GeometryOperation::Chamfer { .. }
            | GeometryOperation::Shell { .. }
            | GeometryOperation::ExtrudeProfile { .. }
            | GeometryOperation::ExtrudeWire { .. }
            | GeometryOperation::PocketWire { .. }
            | GeometryOperation::Pocket { .. }
            | GeometryOperation::Hole { .. }
            | GeometryOperation::TransformSolid { .. }
            | GeometryOperation::MirrorSolid { .. }
            | GeometryOperation::LinearPatternSolid { .. }
            | GeometryOperation::RevolveProfile { .. }
            | GeometryOperation::SweepProfile { .. }
            | GeometryOperation::LoftProfiles { .. }
            | GeometryOperation::DraftSolid { .. } => {
                response.output_step = request.output.step_path.clone();
            }
            GeometryOperation::Tessellate { .. } => {
                response.output_tessellation = request.output.stl_path.clone();
            }
            GeometryOperation::Measure { .. } => {}
        }
        Ok(response)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kernel::protocol::{BooleanOp, OutputSpec, RequestLimits};

    fn make_box_request(id: &str) -> GeometryRequest {
        let mut request = GeometryRequest::new(
            id,
            GeometryOperation::MakeBox {
                width_m: 2.0,
                height_m: 3.0,
                depth_m: 4.0,
            },
        );
        request.output = OutputSpec {
            step_path: Some(format!("C:/bb-test/{id}.step")),
            stl_path: None,
        };
        request
    }

    #[test]
    fn mock_probe_reports_health_and_all_capabilities() {
        let kernel = MockKernel::new();
        let probe = kernel.probe(&CancelToken::never()).unwrap();
        assert!(probe.health.healthy);
        assert_eq!(probe.info.backend, "mock");
        assert!(probe.capabilities.make_box);
        assert!(probe.capabilities.boolean);
        let health = kernel.health(&CancelToken::never()).unwrap();
        assert!(health.healthy);
    }

    #[test]
    fn mock_make_box_reports_exact_volume_area_and_bbox() {
        let kernel = MockKernel::new();
        let request = make_box_request("box-1");
        let response = kernel.execute(&request, &CancelToken::never()).unwrap();
        assert!(response.ok);
        assert_eq!(
            response.output_step.as_deref(),
            Some("C:/bb-test/box-1.step")
        );
        let measured = response.measured.clone().expect("measured properties");
        assert_eq!(measured.volume_m3, Some(24.0));
        assert_eq!(measured.area_m2, Some(52.0));
        assert_eq!(measured.bbox_min_m, Some([0.0, 0.0, 0.0]));
        assert_eq!(measured.bbox_max_m, Some([2.0, 3.0, 4.0]));
        response.validate_for(&request).unwrap();
    }

    #[test]
    fn mock_make_cylinder_volume_matches_formula() {
        let kernel = MockKernel::new();
        let mut request = GeometryRequest::new(
            "cyl-1",
            GeometryOperation::MakeCylinder {
                radius_m: 0.5,
                height_m: 2.0,
            },
        );
        request.output = OutputSpec {
            step_path: Some("C:/bb-test/cyl.step".into()),
            stl_path: None,
        };
        let response = kernel.execute(&request, &CancelToken::never()).unwrap();
        let volume = response.measured.unwrap().volume_m3.unwrap();
        assert!((volume - std::f64::consts::PI * 0.25 * 2.0).abs() < 1e-12);
    }

    #[test]
    fn unsupported_operation_is_refused_by_name() {
        let kernel = MockKernel::unsupported("fillet");
        let mut request = GeometryRequest::new(
            "fillet-1",
            GeometryOperation::Fillet {
                input_step: "C:/bb-test/in.step".into(),
                radius_m: 0.01,
                edge_ids: None,
            },
        );
        request.output = OutputSpec {
            step_path: Some("C:/bb-test/out.step".into()),
            stl_path: None,
        };
        let err = kernel
            .execute(&request, &CancelToken::never())
            .expect_err("fillet is disabled");
        match err {
            KernelError::Unsupported {
                backend, operation, ..
            } => {
                assert_eq!(backend, "mock");
                assert_eq!(operation, "fillet");
            }
            other => panic!("expected Unsupported, got {other:?}"),
        }
        // The rest of the mock still works.
        let box_response = kernel
            .execute(&make_box_request("still-works"), &CancelToken::never())
            .unwrap();
        assert!(box_response.ok);
    }

    #[test]
    fn unavailable_mock_names_backend_and_remedy() {
        let kernel = MockKernel::unavailable();
        let err = kernel
            .probe(&CancelToken::never())
            .expect_err("mock is unavailable");
        match err {
            KernelError::Unavailable {
                backend,
                detail,
                remedy,
            } => {
                assert_eq!(backend, "mock");
                assert!(detail.contains("unavailable"));
                assert!(remedy.contains("geometry backend"));
            }
            other => panic!("expected Unavailable, got {other:?}"),
        }
    }

    #[test]
    fn slow_mock_honours_cancellation() {
        let kernel = MockKernel::slow(Duration::from_millis(500));
        let cancel = CancelToken::new();
        let cancelling = cancel.clone();
        let handle = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(30));
            cancelling.cancel();
        });
        let started = std::time::Instant::now();
        let err = kernel
            .execute(&make_box_request("cancel-1"), &cancel)
            .expect_err("cancelled request must fail");
        handle.join().unwrap();
        assert!(matches!(err, KernelError::Cancelled { operation } if operation == "make_box"));
        assert!(
            started.elapsed() < Duration::from_millis(400),
            "cancellation should be prompt, took {:?}",
            started.elapsed()
        );
    }

    #[test]
    fn mock_refuses_invalid_request_before_answering() {
        let kernel = MockKernel::new();
        let request = GeometryRequest::new(
            "no-output",
            GeometryOperation::MakeBox {
                width_m: 1.0,
                height_m: 1.0,
                depth_m: 1.0,
            },
        );
        let err = kernel
            .execute(&request, &CancelToken::never())
            .expect_err("missing step output must fail");
        assert!(
            matches!(err, KernelError::InvalidRequest { field, .. } if field == "output.step_path")
        );
    }

    #[test]
    fn mock_boolean_echoes_requested_output_and_validates_envelope() {
        let kernel = MockKernel::new();
        let mut request = GeometryRequest::new(
            "bool-1",
            GeometryOperation::Boolean {
                mode: BooleanOp::Union,
                base_step: "C:/bb-test/a.step".into(),
                tool_step: "C:/bb-test/b.step".into(),
            },
        );
        request.output = OutputSpec {
            step_path: Some("C:/bb-test/union.step".into()),
            stl_path: None,
        };
        request.limits = RequestLimits {
            timeout_ms: 5_000,
            max_output_bytes: 1024,
        };
        let response = kernel.execute(&request, &CancelToken::never()).unwrap();
        assert_eq!(
            response.output_step.as_deref(),
            Some("C:/bb-test/union.step")
        );
        response.validate_for(&request).unwrap();
    }

    #[test]
    fn pre_cancelled_mock_refuses_immediately() {
        let kernel = MockKernel::slow(Duration::from_millis(500));
        let cancel = CancelToken::new();
        cancel.cancel();
        let started = std::time::Instant::now();
        let err = kernel
            .execute(&make_box_request("pre-cancel"), &cancel)
            .expect_err("pre-cancelled must fail");
        assert!(matches!(err, KernelError::Cancelled { .. }));
        assert!(started.elapsed() < Duration::from_millis(100));
    }
}
