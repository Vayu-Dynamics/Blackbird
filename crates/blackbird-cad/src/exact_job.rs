// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Background exact-kernel recompute jobs (M2).
//!
//! An exact recompute can take seconds (external OCCT / FreeCAD worker); the
//! UI must stay responsive and the user must be able to cancel. [`ExactJobRunner`]
//! runs [`CadDocument::recompute_exact`] on a named worker thread and exposes
//! a pollable [`ExactJobStatus`] plus cooperative cancellation through the
//! shared [`CancelToken`]. A cancelled or failed job never touches the
//! caller's document: the document is cloned into the job and only the report
//! crosses back.

use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use blackbird_core::cancel::CancelToken;
use serde::{Deserialize, Serialize};

use crate::document::{CadDocument, DocumentError};
use crate::document_kernel::ExactRecomputeReport;
use crate::kernel::GeometryKernel;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "state", rename_all = "snake_case")]
#[allow(clippy::large_enum_variant)]
pub enum ExactJobStatus {
    Running,
    Completed { report: Box<ExactRecomputeReport> },
    Failed { message: String },
    Cancelled,
}

impl ExactJobStatus {
    pub fn is_finished(&self) -> bool {
        !matches!(self, Self::Running)
    }
}

#[allow(clippy::large_enum_variant)]
enum Inner {
    Running,
    Completed(Box<ExactRecomputeReport>),
    Failed(String),
    Cancelled,
}

impl Inner {
    fn to_status(&self) -> ExactJobStatus {
        match self {
            Inner::Running => ExactJobStatus::Running,
            Inner::Completed(report) => ExactJobStatus::Completed {
                report: report.clone(),
            },
            Inner::Failed(message) => ExactJobStatus::Failed {
                message: message.clone(),
            },
            Inner::Cancelled => ExactJobStatus::Cancelled,
        }
    }
}

pub struct ExactJobHandle {
    pub id: u64,
    cancel: CancelToken,
    state: Arc<Mutex<Inner>>,
    join: Mutex<Option<JoinHandle<()>>>,
}

impl ExactJobHandle {
    /// Requests cooperative cancellation; the status changes when the worker
    /// observes the token and exits (never before).
    pub fn cancel(&self) {
        self.cancel.cancel();
    }

    pub fn is_cancelled(&self) -> bool {
        self.cancel.is_cancelled()
    }

    pub fn status(&self) -> ExactJobStatus {
        let guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
        guard.to_status()
    }

    /// Joins the worker thread (if still running) and returns the final status.
    pub fn wait(&self) -> ExactJobStatus {
        let handle = {
            let mut guard = self.join.lock().unwrap_or_else(|e| e.into_inner());
            guard.take()
        };
        if let Some(handle) = handle {
            let _ = handle.join();
        }
        self.status()
    }

    /// Polls until the job finishes or `timeout` elapses. Returns `None` on
    /// timeout (the job keeps running; call [`Self::cancel`] to stop it).
    pub fn wait_timeout(&self, timeout: Duration) -> Option<ExactJobStatus> {
        let deadline = Instant::now() + timeout;
        loop {
            let status = self.status();
            if status.is_finished() {
                return Some(self.wait());
            }
            if Instant::now() >= deadline {
                return None;
            }
            thread::sleep(Duration::from_millis(2));
        }
    }
}

impl Drop for ExactJobHandle {
    fn drop(&mut self) {
        // A dropped handle asks its worker to stop and joins so the worker
        // observes `cancel` cooperatively without leaking the thread.
        self.cancel.cancel();
        if let Ok(mut guard) = self.join.lock() {
            if let Some(handle) = guard.take() {
                let _ = handle.join();
            }
        }
    }
}

/// Owns background exact-recompute jobs. Each job gets a cloned document and
/// its own output directory; job ids are unique for the runner's lifetime.
pub struct ExactJobRunner {
    next_id: AtomicU64,
    jobs: Vec<ExactJobHandle>,
}

impl Default for ExactJobRunner {
    fn default() -> Self {
        Self::new()
    }
}

impl ExactJobRunner {
    pub fn new() -> Self {
        Self {
            next_id: AtomicU64::new(1),
            jobs: Vec::new(),
        }
    }

    /// Submits a background `recompute_exact` job. The worker thread is named
    /// `bb-exact-job-<id>` and reports its result through the returned handle.
    pub fn submit(
        &mut self,
        document: CadDocument,
        part_id: impl Into<String>,
        kernel: Arc<dyn GeometryKernel>,
        out_dir: PathBuf,
    ) -> Result<u64, DocumentError> {
        let id = self.next_id.fetch_add(1, Ordering::SeqCst);
        let cancel = CancelToken::new();
        let worker_cancel = cancel.clone();
        let state = Arc::new(Mutex::new(Inner::Running));
        let worker_state = Arc::clone(&state);
        let part_id = part_id.into();
        let thread_name = format!("bb-exact-job-{id}");
        let join = thread::Builder::new()
            .name(thread_name)
            .spawn(move || {
                let result =
                    document.recompute_exact(&part_id, kernel.as_ref(), &out_dir, &worker_cancel);
                let mut guard = worker_state.lock().unwrap_or_else(|e| e.into_inner());
                match result {
                    Ok(report) => *guard = Inner::Completed(Box::new(report)),
                    Err(error) => {
                        if worker_cancel.is_cancelled() {
                            *guard = Inner::Cancelled;
                        } else {
                            *guard = Inner::Failed(error.to_string());
                        }
                    }
                }
            })
            .map_err(|e| DocumentError::Evaluation {
                feature: "exact-job".into(),
                message: format!("could not spawn background exact job thread: {e}"),
            })?;
        self.jobs.push(ExactJobHandle {
            id,
            cancel,
            state,
            join: Mutex::new(Some(join)),
        });
        Ok(id)
    }

    pub fn handle(&self, id: u64) -> Option<&ExactJobHandle> {
        self.jobs.iter().find(|job| job.id == id)
    }

    pub fn status(&self, id: u64) -> Option<ExactJobStatus> {
        self.handle(id).map(ExactJobHandle::status)
    }

    pub fn cancel(&self, id: u64) -> bool {
        match self.handle(id) {
            Some(handle) => {
                handle.cancel();
                true
            }
            None => false,
        }
    }

    pub fn wait(&self, id: u64) -> Option<ExactJobStatus> {
        self.handle(id).map(ExactJobHandle::wait)
    }

    pub fn active_count(&self) -> usize {
        self.jobs
            .iter()
            .filter(|job| !job.status().is_finished())
            .count()
    }

    pub fn job_ids(&self) -> Vec<u64> {
        self.jobs.iter().map(|job| job.id).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::document::DOCUMENT_SCHEMA_VERSION;
    use crate::kernel::MockKernel;

    fn box_document() -> CadDocument {
        let json = format!(
            r#"{{"schema_version":"{ver}","name":"exact-job","parts":[{{"id":"part-0001","name":"Part","features":[{{"id":"feat-0001","name":"Box","op":{{"kind":"box","width_m":1.0,"height_m":1.0,"depth_m":1.0}}}}]}}],"next_serial":5}}"#,
            ver = DOCUMENT_SCHEMA_VERSION
        );
        serde_json::from_str(&json).expect("test document json must parse")
    }

    fn temp_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "bb-exact-job-{tag}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_nanos())
                .unwrap_or(0)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    struct StubExactKernel;

    impl GeometryKernel for StubExactKernel {
        fn info(&self) -> crate::kernel::KernelInfo {
            MockKernel::new().info()
        }

        fn probe(
            &self,
            cancel: &CancelToken,
        ) -> Result<crate::kernel::KernelProbe, crate::kernel::KernelError> {
            MockKernel::new().probe(cancel)
        }

        fn execute(
            &self,
            request: &crate::kernel::GeometryRequest,
            cancel: &CancelToken,
        ) -> Result<crate::kernel::GeometryResponse, crate::kernel::KernelError> {
            let mut resp = MockKernel::new().execute(request, cancel)?;
            if resp.ok {
                if let Some(step) = &resp.output_step {
                    let _ = std::fs::write(
                        step,
                        b"ISO-10303-21;
END-ISO-10303-21;
",
                    );
                }
                if let Some(stl) = &resp.output_tessellation {
                    // Write a valid watertight unit-cube ASCII STL for this test only.
                    let tris: &[([f32; 3], [f32; 3], [f32; 3])] = &[
                        ([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 1.0, 0.0]),
                        ([0.0, 0.0, 0.0], [1.0, 1.0, 0.0], [1.0, 0.0, 0.0]),
                        ([0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0]),
                        ([0.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0]),
                        ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 1.0]),
                        ([0.0, 0.0, 0.0], [1.0, 0.0, 1.0], [0.0, 0.0, 1.0]),
                        ([0.0, 1.0, 0.0], [0.0, 1.0, 1.0], [1.0, 1.0, 1.0]),
                        ([0.0, 1.0, 0.0], [1.0, 1.0, 1.0], [1.0, 1.0, 0.0]),
                        ([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 1.0]),
                        ([0.0, 0.0, 0.0], [0.0, 1.0, 1.0], [0.0, 1.0, 0.0]),
                        ([1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [1.0, 1.0, 1.0]),
                        ([1.0, 0.0, 0.0], [1.0, 1.0, 1.0], [1.0, 0.0, 1.0]),
                    ];
                    let mut out = String::from(
                        "solid cube
",
                    );
                    for (a, b, c) in tris {
                        out.push_str(&format!(
                            "facet normal 0 0 0
 outer loop
  vertex {} {} {}
  vertex {} {} {}
  vertex {} {} {}
 endloop
endfacet
",
                            a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]
                        ));
                    }
                    out.push_str(
                        "endsolid cube
",
                    );
                    let _ = std::fs::write(stl, out);
                }
                resp.topology = Some(crate::kernel::KernelTopology {
                    valid: true,
                    solid_count: 1,
                    volume_m3: 1.0,
                    area_m2: 6.0,
                    bbox_min_m: [0.0, 0.0, 0.0],
                    bbox_max_m: [1.0, 1.0, 1.0],
                    faces: vec![crate::kernel::KernelFace {
                        kernel_id: 1,
                        surface_type: "plane".into(),
                        area_m2: 1.0,
                        centroid_m: [0.5, 0.5, 1.0],
                        normal: [0.0, 0.0, 1.0],
                        edge_ids: vec![],
                        adjacent_face_ids: vec![2, 3, 4, 5],
                    }],
                    edges: vec![],
                });
            }
            Ok(resp)
        }
    }

    #[test]
    fn a_stub_exact_job_completes_with_a_report_and_topology() {
        let mut runner = ExactJobRunner::new();
        let kernel: Arc<dyn GeometryKernel> = Arc::new(StubExactKernel);
        let id = runner
            .submit(box_document(), "part-0001", kernel, temp_dir("complete"))
            .unwrap();
        match runner.wait(id).unwrap() {
            ExactJobStatus::Completed { report } => {
                assert_eq!(report.part_id, "part-0001");
                assert!(report.shape.is_some());
                assert!(report.topology.is_some());
                assert_eq!(report.active_feature_count, 1);
            }
            other => panic!("expected completed job, got {other:?}"),
        }
        assert_eq!(runner.active_count(), 0);
        assert_eq!(runner.job_ids(), vec![id]);
    }

    #[test]
    fn a_mock_without_topology_fails_loudly_instead_of_faking_a_report() {
        let mut runner = ExactJobRunner::new();
        let kernel: Arc<dyn GeometryKernel> = Arc::new(MockKernel::new());
        let id = runner
            .submit(box_document(), "part-0001", kernel, temp_dir("no-topo"))
            .unwrap();
        match runner.wait(id).unwrap() {
            ExactJobStatus::Failed { message } => {
                assert!(
                    message.contains("no boundary topology"),
                    "expected named no-boundary-topology error, got: {message}"
                );
            }
            other => panic!("expected failed job, got {other:?}"),
        }
        assert_eq!(runner.active_count(), 0);
        assert_eq!(runner.job_ids(), vec![id]);
    }

    #[test]
    fn a_slow_job_can_be_cancelled_while_running() {
        let mut runner = ExactJobRunner::new();
        let kernel: Arc<dyn GeometryKernel> =
            Arc::new(MockKernel::slow(Duration::from_millis(250)));
        let id = runner
            .submit(box_document(), "part-0001", kernel, temp_dir("cancel"))
            .unwrap();
        assert!(runner.cancel(id));
        let status = runner.wait(id).unwrap();
        assert_eq!(status, ExactJobStatus::Cancelled);
        assert_eq!(runner.active_count(), 0);
        assert!(!runner.cancel(9999));
    }

    #[test]
    fn an_unsupported_mock_kernel_reports_a_named_failure() {
        let mut runner = ExactJobRunner::new();
        let kernel: Arc<dyn GeometryKernel> = Arc::new(MockKernel::unsupported("make_box"));
        let id = runner
            .submit(box_document(), "part-0001", kernel, temp_dir("fail"))
            .unwrap();
        match runner.wait(id).unwrap() {
            ExactJobStatus::Failed { message } => {
                assert!(
                    message.to_lowercase().contains("make_box")
                        || message.to_lowercase().contains("unsupported"),
                    "failure message must name the unsupported operation, got: {message}"
                );
            }
            other => panic!("expected failed job, got {other:?}"),
        }
    }

    #[test]
    fn status_serializes_with_a_named_state_tag() {
        let status = ExactJobStatus::Cancelled;
        let json = serde_json::to_value(&status).unwrap();
        assert_eq!(json["state"], "cancelled");
        let failed = ExactJobStatus::Failed {
            message: "boom".into(),
        };
        let failed_json = serde_json::to_value(&failed).unwrap();
        assert_eq!(failed_json["state"], "failed");
        assert_eq!(failed_json["message"], "boom");
    }

    #[test]
    fn waiting_with_a_timeout_returns_none_for_a_still_running_job() {
        let mut runner = ExactJobRunner::new();
        let kernel: Arc<dyn GeometryKernel> =
            Arc::new(MockKernel::slow(Duration::from_millis(250)));
        let id = runner
            .submit(box_document(), "part-0001", kernel, temp_dir("timeout"))
            .unwrap();
        let handle = runner.handle(id).unwrap();
        assert_eq!(handle.wait_timeout(Duration::from_millis(10)), None);
        handle.cancel();
        assert_eq!(handle.wait(), ExactJobStatus::Cancelled);
    }
}
