// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Background CAD/CAE workflow and mesh-study job runner for the UI.
//!
//! Thin orchestration wrapper only — zero geometry, meshing, or solver logic.
//! Runs `blackbird_structures::workflow::run_structural_workflow` and
//! `blackbird_structures::mesh_study::run_mesh_study` on named worker threads
//! with cooperative [`CancelToken`] cancellation so `egui` never freezes.
//!
//! Stage reporting is honest: the runner emits no fabricated percentage bars.
//! While an external kernel + Gmsh + solver call is in flight, it reports the
//! actual active phase (`DiscoveringKernel` -> `ExecutingWorkflow` /
//! `ExecutingMeshStudy` -> `Completed` / `Failed` / `Cancelled`).

use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};

use blackbird_cad::document::CadDocument;
use blackbird_cad::kernel::discover_external_kernel;
use blackbird_core::cancel::CancelToken;
use blackbird_structures::mesh_study::{run_mesh_study, MeshStudyConfig, MeshStudyReport};
use blackbird_structures::workflow::{run_structural_workflow, WorkflowResults};
use serde::{Deserialize, Serialize};

/// Honest lifecycle stage of a background CAD/CAE job.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "stage", rename_all = "snake_case")]
pub enum CadJobStage {
    Queued,
    DiscoveringKernel,
    ExecutingWorkflow,
    ExecutingMeshStudy,
    Completed,
    Failed { message: String },
    Cancelled,
}

impl CadJobStage {
    pub fn is_finished(&self) -> bool {
        matches!(
            self,
            Self::Completed | Self::Failed { .. } | Self::Cancelled
        )
    }

    pub fn label(&self) -> &'static str {
        match self {
            Self::Queued => "Queued",
            Self::DiscoveringKernel => "Discovering exact kernel…",
            Self::ExecutingWorkflow => "Running exact CAD → Gmsh → FEA workflow…",
            Self::ExecutingMeshStudy => "Running multi-level mesh convergence study…",
            Self::Completed => "Completed",
            Self::Failed { .. } => "Failed",
            Self::Cancelled => "Cancelled",
        }
    }
}

/// Final payload produced by a completed background job.
#[derive(Debug, Clone)]
pub enum CadJobOutput {
    Analysis {
        results_path: PathBuf,
        results: Box<WorkflowResults>,
    },
    MeshStudy {
        report: Box<MeshStudyReport>,
    },
}

struct SharedState {
    stage: CadJobStage,
    output: Option<CadJobOutput>,
}

/// Handle to one running or finished background CAD/CAE job.
pub struct CadJobHandle {
    cancel: CancelToken,
    state: Arc<Mutex<SharedState>>,
    join: Mutex<Option<JoinHandle<()>>>,
}

impl CadJobHandle {
    pub fn cancel(&self) {
        self.cancel.cancel();
    }

    pub fn is_cancelled(&self) -> bool {
        self.cancel.is_cancelled()
    }

    pub fn stage(&self) -> CadJobStage {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .stage
            .clone()
    }

    pub fn is_finished(&self) -> bool {
        self.stage().is_finished()
    }

    /// Takes the completed output once, if available.
    pub fn take_output(&self) -> Option<CadJobOutput> {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .output
            .take()
    }

    /// Joins the worker thread if it is still active.
    pub fn join(&self) -> CadJobStage {
        let handle = self.join.lock().unwrap_or_else(|e| e.into_inner()).take();
        if let Some(h) = handle {
            let _ = h.join();
        }
        self.stage()
    }

    /// Spawns a background structural analysis job (`run_structural_workflow`).
    /// Never modifies the caller's `CadDocument`.
    pub fn spawn_analysis(
        mut doc: CadDocument,
        part_id: String,
        out_dir: PathBuf,
        materials_dir: Option<PathBuf>,
    ) -> Result<Self, String> {
        let cancel = CancelToken::new();
        let worker_cancel = cancel.clone();
        let state = Arc::new(Mutex::new(SharedState {
            stage: CadJobStage::Queued,
            output: None,
        }));
        let worker_state = Arc::clone(&state);

        let join = thread::Builder::new()
            .name("bb-cad-analysis".into())
            .spawn(move || {
                set_stage(&worker_state, CadJobStage::DiscoveringKernel);
                if worker_cancel.is_cancelled() {
                    set_stage(&worker_state, CadJobStage::Cancelled);
                    return;
                }
                let Some(kernel) = discover_external_kernel() else {
                    set_stage(
                        &worker_state,
                        CadJobStage::Failed {
                            message: "No exact geometry kernel found on this host (need Python cadquery-ocp or freecadcmd).".into(),
                        },
                    );
                    return;
                };
                if worker_cancel.is_cancelled() {
                    set_stage(&worker_state, CadJobStage::Cancelled);
                    return;
                }
                set_stage(&worker_state, CadJobStage::ExecutingWorkflow);
                match run_structural_workflow(
                    &mut doc,
                    &part_id,
                    &kernel,
                    &out_dir,
                    materials_dir.as_deref(),
                    &worker_cancel,
                ) {
                    Ok(report) => {
                        match WorkflowResults::load(&report.results_path) {
                            Ok(results) => {
                                let mut guard =
                                    worker_state.lock().unwrap_or_else(|e| e.into_inner());
                                guard.output = Some(CadJobOutput::Analysis {
                                    results_path: report.results_path,
                                    results: Box::new(results),
                                });
                                guard.stage = CadJobStage::Completed;
                            }
                            Err(e) => set_stage(
                                &worker_state,
                                CadJobStage::Failed {
                                    message: format!("Analysis wrote results, but reload failed: {e}"),
                                },
                            ),
                        }
                    }
                    Err(e) => {
                        if worker_cancel.is_cancelled() {
                            set_stage(&worker_state, CadJobStage::Cancelled);
                        } else {
                            set_stage(
                                &worker_state,
                                CadJobStage::Failed {
                                    message: e.to_string(),
                                },
                            );
                        }
                    }
                }
            })
            .map_err(|e| format!("failed to spawn analysis thread: {e}"))?;

        Ok(Self {
            cancel,
            state,
            join: Mutex::new(Some(join)),
        })
    }

    /// Spawns a background multi-level mesh study job (`run_mesh_study`).
    /// Never modifies the caller's `CadDocument`.
    pub fn spawn_mesh_study(
        mut doc: CadDocument,
        part_id: String,
        config: MeshStudyConfig,
        out_dir: PathBuf,
        materials_dir: Option<PathBuf>,
    ) -> Result<Self, String> {
        let cancel = CancelToken::new();
        let worker_cancel = cancel.clone();
        let state = Arc::new(Mutex::new(SharedState {
            stage: CadJobStage::Queued,
            output: None,
        }));
        let worker_state = Arc::clone(&state);

        let join = thread::Builder::new()
            .name("bb-cad-mesh-study".into())
            .spawn(move || {
                set_stage(&worker_state, CadJobStage::DiscoveringKernel);
                if worker_cancel.is_cancelled() {
                    set_stage(&worker_state, CadJobStage::Cancelled);
                    return;
                }
                let Some(kernel) = discover_external_kernel() else {
                    set_stage(
                        &worker_state,
                        CadJobStage::Failed {
                            message: "No exact geometry kernel found on this host (need Python cadquery-ocp or freecadcmd).".into(),
                        },
                    );
                    return;
                };
                if worker_cancel.is_cancelled() {
                    set_stage(&worker_state, CadJobStage::Cancelled);
                    return;
                }
                set_stage(&worker_state, CadJobStage::ExecutingMeshStudy);
                match run_mesh_study(
                    &mut doc,
                    &part_id,
                    &kernel,
                    &config,
                    &out_dir,
                    materials_dir.as_deref(),
                    &worker_cancel,
                ) {
                    Ok(report) => {
                        let mut guard = worker_state.lock().unwrap_or_else(|e| e.into_inner());
                        guard.output = Some(CadJobOutput::MeshStudy {
                            report: Box::new(report),
                        });
                        guard.stage = CadJobStage::Completed;
                    }
                    Err(e) => {
                        if worker_cancel.is_cancelled() {
                            set_stage(&worker_state, CadJobStage::Cancelled);
                        } else {
                            set_stage(
                                &worker_state,
                                CadJobStage::Failed {
                                    message: e.to_string(),
                                },
                            );
                        }
                    }
                }
            })
            .map_err(|e| format!("failed to spawn mesh study thread: {e}"))?;

        Ok(Self {
            cancel,
            state,
            join: Mutex::new(Some(join)),
        })
    }
}

impl Drop for CadJobHandle {
    fn drop(&mut self) {
        self.cancel.cancel();
        if let Ok(mut guard) = self.join.lock() {
            if let Some(h) = guard.take() {
                let _ = h.join();
            }
        }
    }
}

fn set_stage(state: &Arc<Mutex<SharedState>>, stage: CadJobStage) {
    let mut guard = state.lock().unwrap_or_else(|e| e.into_inner());
    guard.stage = stage;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn job_stage_serializes_honestly_and_flags_finished() {
        assert!(!CadJobStage::Queued.is_finished());
        assert!(!CadJobStage::ExecutingWorkflow.is_finished());
        assert!(!CadJobStage::ExecutingMeshStudy.is_finished());
        assert!(CadJobStage::Completed.is_finished());
        assert!(CadJobStage::Cancelled.is_finished());
        let failed = CadJobStage::Failed {
            message: "kernel missing".into(),
        };
        assert!(failed.is_finished());
        let json = serde_json::to_value(&failed).unwrap();
        assert_eq!(json["stage"], "failed");
        assert_eq!(json["message"], "kernel missing");
    }

    #[test]
    fn spawn_analysis_reports_honest_failure_or_cancel_without_hanging() {
        let doc = CadDocument::new("job-test");
        let out_dir = std::env::temp_dir().join("bb_cad_job_test_analysis");
        let handle = CadJobHandle::spawn_analysis(doc, "part-0001".into(), out_dir, None).unwrap();
        let final_stage = handle.join();
        assert!(
            matches!(final_stage, CadJobStage::Failed { .. } | CadJobStage::Cancelled),
            "expected honest failure when kernel/part missing, got {final_stage:?}"
        );
    }
}
