// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Background CAD/CAE workflow and mesh-study job runner for the UI (Phase H).
//!
//! Thin orchestration wrapper only — zero geometry, meshing, or solver logic.
//! Runs `blackbird_structures::workflow::run_structural_workflow` and
//! `blackbird_structures::mesh_study::run_mesh_study` on named worker threads
//! with cooperative [`CancelToken`] cancellation so `egui` never freezes.
//!
//! Phase H contract (docs/PHASE_H_JOBS.md):
//! - Every job carries an immutable [`JobSnapshot`] captured at spawn time
//!   (monotonic [`JobId`], kind, part, geometry/setup/config hashes, per-job
//!   output directory). Completion is judged against the snapshot, never
//!   against poll-time hashes, so editing during a run ingests as Stale.
//! - Lifecycle is honest: `Queued -> DiscoveringKernel -> Executing* ->
//!   Cancelling -> Cancelled{stage_reached} | Failed | Completed`. No
//!   fabricated percentages. `Cancelling` means the token is set and the
//!   worker has not reached a checkpoint yet.
//! - Outcome is classified by cause, not by the cancel flag: a typed
//!   cancellation is `Cancelled`, any other error is `Failed` even when
//!   cancellation was also requested, and an `Ok` that returns after
//!   cancellation is `Cancelled` with its output discarded (never ingested).
//! - A panicking worker becomes `Failed` with the panic payload, never a
//!   stranded `Executing*` stage.
//! - [`JobRegistry`] is the admission state machine (classes, FIFO queue,
//!   named queue-full refusal); [`JobLimits`] holds the pre-spawn resource
//!   caps. Numeric policy values are recommendations pending Kalpajit's
//!   DEC-07-jobs answer — see docs/PHASE_H_JOBS.md.

use std::collections::VecDeque;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{SystemTime, UNIX_EPOCH};

use blackbird_cad::document::CadDocument;
use blackbird_cad::document_kernel::ExactRecomputeReport;
use blackbird_cad::kernel::discover_external_kernel;
use blackbird_core::cancel::CancelToken;
use blackbird_structures::mesh_study::{
    run_mesh_study, MeshStudyConfig, MeshStudyError, MeshStudyReport,
};
use blackbird_structures::workflow::{run_structural_workflow, WorkflowError, WorkflowResults};
use serde::{Deserialize, Serialize};

/// Monotonic per-session job identity. Never reused within a session.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct JobId(pub u64);

static NEXT_JOB_ID: AtomicU64 = AtomicU64::new(1);

impl JobId {
    pub fn next() -> Self {
        Self(NEXT_JOB_ID.fetch_add(1, Ordering::SeqCst))
    }
}

impl std::fmt::Display for JobId {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "#{}", self.0)
    }
}

/// What a job does. `Analysis`/`MeshStudy` spawn from this module; the
/// shell, workbench and extensions owners register their heavy workers
/// under the same registry (PR-36b, docs/SHELL_REGISTRY.md).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JobKind {
    Analysis,
    MeshStudy,
    ExactRecompute,
    BracketRefresh,
    SceneSolve,
    DemoSuite,
    VerifyGroups,
    WorkbenchRun,
    ExtensionBuild,
}

impl JobKind {
    pub fn label(&self) -> &'static str {
        match self {
            Self::Analysis => "analysis",
            Self::MeshStudy => "mesh study",
            Self::ExactRecompute => "exact recompute",
            Self::BracketRefresh => "bracket refresh",
            Self::SceneSolve => "scene solve",
            Self::DemoSuite => "demo suite",
            Self::VerifyGroups => "verify groups",
            Self::WorkbenchRun => "workbench run",
            Self::ExtensionBuild => "extension build",
        }
    }

    /// Resource class for admission. External-kernel/Gmsh work is the scarce
    /// slot; pure-CPU solves get their own; light work is unbounded.
    pub fn class(&self) -> JobClass {
        match self {
            Self::Analysis | Self::MeshStudy | Self::ExactRecompute | Self::BracketRefresh => {
                JobClass::HeavyExternal
            }
            Self::SceneSolve
            | Self::DemoSuite
            | Self::VerifyGroups
            | Self::WorkbenchRun
            | Self::ExtensionBuild => JobClass::HeavyCpu,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JobClass {
    HeavyExternal,
    HeavyCpu,
    Light,
}

/// Immutable spawn-time identity of one job. Hashes are basis-labelled:
/// `hash_basis` names exactly what was hashed, so a snapshot is never
/// compared against hashes from a different basis (DEC-02 pending; the
/// panel basis is interim plumbing, not a pinned hash definition).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct JobSnapshot {
    pub id: JobId,
    pub kind: JobKind,
    pub part_id: String,
    pub geometry_hash: String,
    pub setup_hash: String,
    /// Mesh-study config hash; `None` for analysis.
    pub config_hash: Option<String>,
    pub hash_basis: String,
    /// Per-job output directory: `<base>/jobs/<id>/`. No two jobs share a
    /// fixed-name output file.
    pub out_dir: PathBuf,
    pub started_unix_ms: u64,
}

impl JobSnapshot {
    pub fn capture(
        kind: JobKind,
        part_id: String,
        geometry_hash: String,
        setup_hash: String,
        config_hash: Option<String>,
        hash_basis: String,
        out_base: PathBuf,
    ) -> Self {
        let id = JobId::next();
        let out_dir = out_base.join("jobs").join(id.0.to_string());
        let started_unix_ms = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_millis() as u64)
            .unwrap_or(0);
        Self {
            id,
            kind,
            part_id,
            geometry_hash,
            setup_hash,
            config_hash,
            hash_basis,
            out_dir,
            started_unix_ms,
        }
    }

    /// Freshness of this snapshot against current hashes on the same basis.
    /// Equal on every axis present at spawn = Current; any moved axis is
    /// named. A config axis absent at spawn is not compared.
    pub fn freshness_against(
        &self,
        geometry_hash: &str,
        setup_hash: &str,
        config_hash: Option<&str>,
    ) -> SnapshotFreshness {
        let mut moved = Vec::new();
        if self.geometry_hash != geometry_hash {
            moved.push("geometry");
        }
        if self.setup_hash != setup_hash {
            moved.push("setup");
        }
        if let Some(spawn_config) = &self.config_hash {
            if config_hash != Some(spawn_config.as_str()) {
                moved.push("mesh-study config");
            }
        }
        if moved.is_empty() {
            SnapshotFreshness::Current
        } else {
            SnapshotFreshness::Stale {
                reason: format!(
                    "{} changed while job {} was running; results describe the \
                     snapshot at spawn, not the current document.",
                    moved.join(" and "),
                    self.id
                ),
            }
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SnapshotFreshness {
    Current,
    Stale { reason: String },
}

/// Honest lifecycle stage of a background CAD/CAE job.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "stage", rename_all = "snake_case")]
pub enum CadJobStage {
    Queued,
    DiscoveringKernel,
    ExecutingWorkflow,
    ExecutingMeshStudy,
    ExecutingExactRecompute,
    /// Cancellation requested; waiting for the worker's next checkpoint.
    Cancelling,
    Completed,
    Failed {
        message: String,
    },
    Cancelled {
        stage_reached: String,
    },
}

impl CadJobStage {
    pub fn is_finished(&self) -> bool {
        matches!(
            self,
            Self::Completed | Self::Failed { .. } | Self::Cancelled { .. }
        )
    }

    pub fn label(&self) -> &'static str {
        match self {
            Self::Queued => "Queued",
            Self::DiscoveringKernel => "Discovering exact kernel…",
            Self::ExecutingWorkflow => "Running exact CAD → Gmsh → FEA workflow…",
            Self::ExecutingMeshStudy => "Running multi-level mesh convergence study…",
            Self::ExecutingExactRecompute => "Running exact kernel recompute…",
            Self::Cancelling => "Cancelling… waiting for checkpoint",
            Self::Completed => "Completed",
            Self::Failed { .. } => "Failed",
            Self::Cancelled { .. } => "Cancelled",
        }
    }

    fn name(&self) -> &'static str {
        match self {
            Self::Queued => "queued",
            Self::DiscoveringKernel => "discovering_kernel",
            Self::ExecutingWorkflow => "executing_workflow",
            Self::ExecutingMeshStudy => "executing_mesh_study",
            Self::ExecutingExactRecompute => "executing_exact_recompute",
            Self::Cancelling => "cancelling",
            Self::Completed => "completed",
            Self::Failed { .. } => "failed",
            Self::Cancelled { .. } => "cancelled",
        }
    }
}

/// Final payload produced by a completed background job, carrying the
/// snapshot it was produced under.
#[derive(Debug, Clone)]
pub enum CadJobOutput {
    Analysis {
        snapshot: JobSnapshot,
        results_path: PathBuf,
        results: Box<WorkflowResults>,
        record: Option<Box<blackbird_cad::document_kernel::AnalysisRecord>>,
    },
    MeshStudy {
        snapshot: JobSnapshot,
        report: Box<MeshStudyReport>,
    },
    ExactRecompute {
        snapshot: JobSnapshot,
        report: Box<ExactRecomputeReport>,
    },
}

impl CadJobOutput {
    pub fn snapshot(&self) -> &JobSnapshot {
        match self {
            Self::Analysis { snapshot, .. }
            | Self::MeshStudy { snapshot, .. }
            | Self::ExactRecompute { snapshot, .. } => snapshot,
        }
    }
}

/// Worker failure, classified by cause. `cancelled: true` only for a typed
/// cancellation from the workflow/mesh-study/kernel chain — never inferred
/// from the token alone.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct JobFailure {
    pub message: String,
    pub cancelled: bool,
}

impl JobFailure {
    pub fn failed(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            cancelled: false,
        }
    }
    pub fn cancelled(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            cancelled: true,
        }
    }
}

/// Stage reporter handed to workers; the only way a worker moves its stage.
#[derive(Clone)]
pub struct StageSink {
    state: Arc<Mutex<SharedState>>,
}

impl StageSink {
    pub fn set(&self, stage: CadJobStage) {
        set_stage(&self.state, stage);
    }
}

struct SharedState {
    stage: CadJobStage,
    /// Last non-terminal stage, for `Cancelled{stage_reached}`.
    last_active: CadJobStage,
    output: Option<CadJobOutput>,
}

/// Handle to one running or finished background CAD/CAE job.
pub struct CadJobHandle {
    snapshot: JobSnapshot,
    cancel: CancelToken,
    state: Arc<Mutex<SharedState>>,
    join: Mutex<Option<JoinHandle<()>>>,
}

impl CadJobHandle {
    pub fn snapshot(&self) -> &JobSnapshot {
        &self.snapshot
    }

    pub fn id(&self) -> JobId {
        self.snapshot.id
    }

    /// Requests cancellation and moves the visible stage to `Cancelling`
    /// until the worker reaches a checkpoint. A second call is a no-op
    /// beyond re-setting the token.
    pub fn cancel(&self) {
        self.cancel.cancel();
        let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if !guard.stage.is_finished() {
            guard.stage = CadJobStage::Cancelling;
        }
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

    /// Injected-worker seam: production passes the real workflow, tests pass
    /// a closure. Owns outcome classification and panic safety for both.
    pub fn spawn_with<F>(snapshot: JobSnapshot, worker: F) -> Result<Self, String>
    where
        F: FnOnce(&CancelToken, &StageSink) -> Result<CadJobOutput, JobFailure> + Send + 'static,
    {
        let cancel = CancelToken::new();
        let worker_cancel = cancel.clone();
        let state = Arc::new(Mutex::new(SharedState {
            stage: CadJobStage::Queued,
            last_active: CadJobStage::Queued,
            output: None,
        }));
        let worker_state = Arc::clone(&state);
        let sink = StageSink {
            state: Arc::clone(&state),
        };
        let thread_name = format!("bb-cad-job-{}", snapshot.id.0);
        let join = thread::Builder::new()
            .name(thread_name)
            .spawn(move || {
                let outcome = catch_unwind(AssertUnwindSafe(|| worker(&worker_cancel, &sink)));
                let mut guard = worker_state.lock().unwrap_or_else(|e| e.into_inner());
                let reached = guard.last_active.name().to_string();
                match outcome {
                    Ok(Ok(output)) => {
                        if worker_cancel.is_cancelled() {
                            // Ok after cancel: never Completed, output
                            // discarded (DEC-07-cancel accept-or-fix).
                            guard.output = None;
                            guard.stage = CadJobStage::Cancelled {
                                stage_reached: reached,
                            };
                        } else {
                            guard.output = Some(output);
                            guard.stage = CadJobStage::Completed;
                        }
                    }
                    Ok(Err(failure)) if failure.cancelled => {
                        guard.output = None;
                        guard.stage = CadJobStage::Cancelled {
                            stage_reached: reached,
                        };
                    }
                    Ok(Err(failure)) => {
                        let mut message = failure.message;
                        if worker_cancel.is_cancelled() {
                            message.push_str(" (cancellation was also requested)");
                        }
                        guard.output = None;
                        guard.stage = CadJobStage::Failed { message };
                    }
                    Err(payload) => {
                        guard.output = None;
                        guard.stage = CadJobStage::Failed {
                            message: format!(
                                "worker panicked at stage {reached}: {}",
                                panic_payload_text(&payload)
                            ),
                        };
                    }
                }
            })
            .map_err(|e| format!("failed to spawn job thread: {e}"))?;
        Ok(Self {
            snapshot,
            cancel,
            state,
            join: Mutex::new(Some(join)),
        })
    }

    /// Spawns a background structural analysis job (`run_structural_workflow`)
    /// under a spawn-time snapshot. Never modifies the caller's document.
    pub fn spawn_analysis(
        snapshot: JobSnapshot,
        mut doc: CadDocument,
        materials_dir: Option<PathBuf>,
    ) -> Result<Self, String> {
        let part_id = snapshot.part_id.clone();
        let out_dir = snapshot.out_dir.clone();
        let worker_snapshot = snapshot.clone();
        Self::spawn_with(snapshot, move |cancel, sink| {
            sink.set(CadJobStage::DiscoveringKernel);
            if cancel.is_cancelled() {
                return Err(JobFailure::cancelled("cancelled before kernel discovery"));
            }
            let Some(kernel) = discover_external_kernel() else {
                return Err(JobFailure::failed(
                    "No exact geometry kernel found on this host (need Python cadquery-ocp or freecadcmd).",
                ));
            };
            if cancel.is_cancelled() {
                return Err(JobFailure::cancelled("cancelled after kernel discovery"));
            }
            sink.set(CadJobStage::ExecutingWorkflow);
            match run_structural_workflow(
                &mut doc,
                &part_id,
                &kernel,
                &out_dir,
                materials_dir.as_deref(),
                cancel,
            ) {
                Ok(report) => match WorkflowResults::load(&report.results_path) {
                    Ok(results) => {
                        let record = doc
                            .engineering
                            .as_ref()
                            .and_then(|engineering| engineering.last_analysis.clone());
                        Ok(CadJobOutput::Analysis {
                            snapshot: worker_snapshot,
                            results_path: report.results_path,
                            results: Box::new(results),
                            record: record.map(Box::new),
                        })
                    }
                    Err(e) => Err(JobFailure::failed(format!(
                        "Analysis wrote results, but reload failed: {e}"
                    ))),
                },
                Err(e) => Err(classify_workflow_error(e)),
            }
        })
    }

    /// Spawns a background multi-level mesh study job (`run_mesh_study`)
    /// under a spawn-time snapshot. Never modifies the caller's document.
    pub fn spawn_mesh_study(
        snapshot: JobSnapshot,
        mut doc: CadDocument,
        config: MeshStudyConfig,
        materials_dir: Option<PathBuf>,
    ) -> Result<Self, String> {
        let part_id = snapshot.part_id.clone();
        let out_dir = snapshot.out_dir.clone();
        let worker_snapshot = snapshot.clone();
        Self::spawn_with(snapshot, move |cancel, sink| {
            sink.set(CadJobStage::DiscoveringKernel);
            if cancel.is_cancelled() {
                return Err(JobFailure::cancelled("cancelled before kernel discovery"));
            }
            let Some(kernel) = discover_external_kernel() else {
                return Err(JobFailure::failed(
                    "No exact geometry kernel found on this host (need Python cadquery-ocp or freecadcmd).",
                ));
            };
            if cancel.is_cancelled() {
                return Err(JobFailure::cancelled("cancelled after kernel discovery"));
            }
            sink.set(CadJobStage::ExecutingMeshStudy);
            match run_mesh_study(
                &mut doc,
                &part_id,
                &kernel,
                &config,
                &out_dir,
                materials_dir.as_deref(),
                cancel,
            ) {
                Ok(report) => Ok(CadJobOutput::MeshStudy {
                    snapshot: worker_snapshot,
                    report: Box::new(report),
                }),
                Err(e) => Err(classify_mesh_study_error(e)),
            }
        })
    }

    /// Spawns a background exact-kernel recompute job (D3): the same
    /// `CadDocument::recompute_exact` the panel used to run synchronously
    /// on the UI thread, now on a worker under a spawn-time snapshot with
    /// cooperative cancellation. The document is cloned in; only the
    /// report crosses back, and the panel installs it only if the
    /// snapshot still matches (stale reports are discarded by name).
    /// Kernel discovery happens on the worker, so a missing kernel is a
    /// named job failure (`exact_kernel_unavailable`), never a mock.
    pub fn spawn_exact_recompute(
        snapshot: JobSnapshot,
        doc: CadDocument,
    ) -> Result<Self, String> {
        let part_id = snapshot.part_id.clone();
        let out_dir = snapshot.out_dir.join("exact");
        let worker_snapshot = snapshot.clone();
        Self::spawn_with(snapshot, move |cancel, sink| {
            sink.set(CadJobStage::DiscoveringKernel);
            if cancel.is_cancelled() {
                return Err(JobFailure::cancelled("cancelled before kernel discovery"));
            }
            let Some(kernel) = discover_external_kernel() else {
                return Err(JobFailure::failed(
                    "exact_kernel_unavailable: no exact geometry kernel found \
                     (FreeCAD or Python with cadquery-ocp); exact tessellation and \
                     face picking are unavailable, no mock substituted",
                ));
            };
            if cancel.is_cancelled() {
                return Err(JobFailure::cancelled("cancelled after kernel discovery"));
            }
            sink.set(CadJobStage::ExecutingExactRecompute);
            match doc.recompute_exact(&part_id, &kernel, &out_dir, cancel) {
                Ok(report) => Ok(CadJobOutput::ExactRecompute {
                    snapshot: worker_snapshot,
                    report: Box::new(report),
                }),
                Err(e) => {
                    let message = format!("exact_recompute_failed: {e}");
                    // The kernel's typed Cancelled is wrapped into the
                    // document error message; classify as cancelled only
                    // when the cause says so and cancellation was asked.
                    if cancel.is_cancelled() && message.contains("was cancelled") {
                        Err(JobFailure::cancelled(message))
                    } else {
                        Err(JobFailure::failed(message))
                    }
                }
            }
        })
    }
}

fn classify_workflow_error(e: WorkflowError) -> JobFailure {
    // Typed cancellation survives the kernel/Gmsh chain as a MeshError;
    // everything else is a failure by cause, whatever the token says.
    let cancelled = matches!(
        &e,
        WorkflowError::Mesh(blackbird_structures::mesh::MeshError::GmshCancelled { .. })
    );
    if cancelled {
        JobFailure::cancelled(e.to_string())
    } else {
        JobFailure::failed(e.to_string())
    }
}

fn classify_mesh_study_error(e: MeshStudyError) -> JobFailure {
    let cancelled = matches!(
        &e,
        MeshStudyError::Cancelled { .. }
            | MeshStudyError::Workflow(WorkflowError::Mesh(
                blackbird_structures::mesh::MeshError::GmshCancelled { .. }
            ))
    );
    if cancelled {
        JobFailure::cancelled(e.to_string())
    } else {
        JobFailure::failed(e.to_string())
    }
}

fn panic_payload_text(payload: &Box<dyn std::any::Any + Send>) -> String {
    if let Some(s) = payload.downcast_ref::<&str>() {
        (*s).to_string()
    } else if let Some(s) = payload.downcast_ref::<String>() {
        s.clone()
    } else {
        "non-string panic payload".to_string()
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
    if guard.stage.is_finished() {
        return;
    }
    if !matches!(stage, CadJobStage::Cancelling) && !stage.is_finished() {
        guard.last_active = stage.clone();
    }
    // A worker reporting progress must not resurrect a Cancelling stage.
    if guard.stage == CadJobStage::Cancelling && !stage.is_finished() {
        return;
    }
    guard.stage = stage;
}

// ---------------------------------------------------------------------------
// Admission registry + resource limits (PR-36/PR-37 mechanism; policy values
// are recommendations pending DEC-07-jobs, flagged in docs/PHASE_H_JOBS.md)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AdmissionPolicy {
    pub heavy_external: usize,
    pub heavy_cpu: usize,
    pub queue_cap: usize,
    /// `true`: excess submissions queue FIFO. `false`: refuse by name.
    pub queue_enabled: bool,
    /// Bounded registry history (outcomes retained, oldest dropped).
    pub history_cap: usize,
}

impl Default for AdmissionPolicy {
    fn default() -> Self {
        Self {
            heavy_external: 1,
            heavy_cpu: 1,
            queue_cap: 8,
            queue_enabled: true,
            history_cap: 20,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Admission {
    Running,
    Queued { position: usize },
    Refused { reason: String },
}

/// Pure admission state machine: which jobs run, which queue, which refuse.
/// Owns no threads; the panel spawns/promotes based on its verdicts.
#[derive(Debug, Clone)]
pub struct JobRegistry {
    policy: AdmissionPolicy,
    running: Vec<(JobId, JobClass)>,
    queued: VecDeque<(JobId, JobClass)>,
    history: VecDeque<JobRecord>,
}

impl JobRegistry {
    pub fn new(policy: AdmissionPolicy) -> Self {
        Self {
            policy,
            running: Vec::new(),
            queued: VecDeque::new(),
            history: VecDeque::new(),
        }
    }

    fn class_limit(&self, class: JobClass) -> usize {
        match class {
            JobClass::HeavyExternal => self.policy.heavy_external,
            JobClass::HeavyCpu => self.policy.heavy_cpu,
            JobClass::Light => usize::MAX,
        }
    }

    fn running_in_class(&self, class: JobClass) -> usize {
        self.running.iter().filter(|(_, c)| *c == class).count()
    }

    pub fn admit(&mut self, id: JobId, class: JobClass) -> Admission {
        if self.is_running(id) || self.is_queued(id) {
            return Admission::Refused {
                reason: format!(
                    "job {id} refused: already admitted to the registry; \
                     a job id takes exactly one slot"
                ),
            };
        }
        if self.running_in_class(class) < self.class_limit(class) {
            self.running.push((id, class));
            return Admission::Running;
        }
        if !self.policy.queue_enabled {
            return Admission::Refused {
                reason: format!(
                    "job {id} refused: {class:?} slot busy and queueing is disabled; \
                     cancel or wait for the running job"
                ),
            };
        }
        if self.queued.len() >= self.policy.queue_cap {
            return Admission::Refused {
                reason: format!(
                    "job {id} refused: queue full ({} waiting, cap {}); \
                     cancel a queued job or wait",
                    self.queued.len(),
                    self.policy.queue_cap
                ),
            };
        }
        self.queued.push_back((id, class));
        Admission::Queued {
            position: self.queued.len(),
        }
    }

    /// Marks a running job finished; returns queued jobs promoted to Running
    /// (FIFO within each class whose slot freed).
    pub fn finish(&mut self, id: JobId) -> Vec<JobId> {
        if !self.is_running(id) {
            // Unknown/already-finished id: no slot freed, so no promotion
            // may be manufactured from a bogus finish.
            return Vec::new();
        }
        self.running.retain(|(running_id, _)| *running_id != id);
        let mut promoted = Vec::new();
        let mut still_queued = VecDeque::new();
        while let Some((queued_id, class)) = self.queued.pop_front() {
            if self.running_in_class(class) < self.class_limit(class) {
                self.running.push((queued_id, class));
                promoted.push(queued_id);
            } else {
                still_queued.push_back((queued_id, class));
            }
        }
        self.queued = still_queued;
        promoted
    }

    /// Removes a queued job without running it. `false` if not queued.
    pub fn cancel_queued(&mut self, id: JobId) -> bool {
        let before = self.queued.len();
        self.queued.retain(|(queued_id, _)| *queued_id != id);
        self.queued.len() != before
    }

    pub fn running_count(&self) -> usize {
        self.running.len()
    }

    pub fn queued_count(&self) -> usize {
        self.queued.len()
    }

    pub fn is_running(&self, id: JobId) -> bool {
        self.running.iter().any(|(running_id, _)| *running_id == id)
    }

    pub fn queue_position(&self, id: JobId) -> Option<usize> {
        self.queued
            .iter()
            .position(|(queued_id, _)| *queued_id == id)
            .map(|index| index + 1)
    }

    pub fn is_queued(&self, id: JobId) -> bool {
        self.queued.iter().any(|(queued_id, _)| *queued_id == id)
    }

    pub fn running_ids(&self) -> Vec<JobId> {
        self.running.iter().map(|(id, _)| *id).collect()
    }

    pub fn queued_ids(&self) -> Vec<JobId> {
        self.queued.iter().map(|(id, _)| *id).collect()
    }

    /// Records one job outcome in the bounded registry history. Every
    /// admitted job lands here exactly once (completed / stale / failed /
    /// cancelled / refused); failures never overwrite freshness state,
    /// which owners keep separately.
    pub fn record(&mut self, record: JobRecord) {
        push_job_record(&mut self.history, self.policy.history_cap, record);
    }

    pub fn history(&self) -> Vec<JobRecord> {
        self.history.iter().cloned().collect()
    }
}

/// The one shell-owned admission authority, shared by every heavy-job
/// owner (CAD panel, scene solve, demo suite, verify groups, workbench,
/// extension builds). Cloning shares the same registry — that is the
/// point: a HeavyCpu slot taken by the workbench queues a scene solve,
/// and a slot freed by any owner promotes the next queued job of that
/// class, which its owner observes on poll (`is_running`).
#[derive(Debug, Clone)]
pub struct SharedJobRegistry {
    inner: Arc<Mutex<JobRegistry>>,
}

impl Default for SharedJobRegistry {
    fn default() -> Self {
        Self::new(AdmissionPolicy::default())
    }
}

impl SharedJobRegistry {
    pub fn new(policy: AdmissionPolicy) -> Self {
        Self {
            inner: Arc::new(Mutex::new(JobRegistry::new(policy))),
        }
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, JobRegistry> {
        self.inner.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// True when both handles are the same registry instance.
    pub fn same_instance(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.inner, &other.inner)
    }

    pub fn admit(&self, id: JobId, class: JobClass) -> Admission {
        self.lock().admit(id, class)
    }

    pub fn finish(&self, id: JobId) -> Vec<JobId> {
        self.lock().finish(id)
    }

    pub fn cancel_queued(&self, id: JobId) -> bool {
        self.lock().cancel_queued(id)
    }

    pub fn is_running(&self, id: JobId) -> bool {
        self.lock().is_running(id)
    }

    pub fn is_queued(&self, id: JobId) -> bool {
        self.lock().is_queued(id)
    }

    pub fn queue_position(&self, id: JobId) -> Option<usize> {
        self.lock().queue_position(id)
    }

    pub fn running_count(&self) -> usize {
        self.lock().running_count()
    }

    pub fn queued_count(&self) -> usize {
        self.lock().queued_count()
    }

    pub fn record(&self, record: JobRecord) {
        self.lock().record(record);
    }

    pub fn history(&self) -> Vec<JobRecord> {
        self.lock().history()
    }
}

/// Pre-spawn resource caps. Defaults reuse the mesh crate's existing
/// element/node budgets; the hard ceiling and history cap are
/// recommendations pending DEC-07-jobs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JobLimits {
    pub max_elements: usize,
    pub max_nodes: usize,
    pub hard_max_elements: usize,
    pub max_levels: usize,
    pub history_cap: usize,
}

impl Default for JobLimits {
    fn default() -> Self {
        Self {
            max_elements: blackbird_structures::mesh::DEFAULT_MAX_MESH_ELEMENTS,
            max_nodes: blackbird_structures::mesh::DEFAULT_MAX_MESH_NODES,
            hard_max_elements: 1_000_000,
            max_levels: blackbird_structures::mesh_study::MAX_MESH_STUDY_LEVELS,
            history_cap: 20,
        }
    }
}

impl JobLimits {
    /// Refuses a mesh-study config outside the caps, by name, before spawn.
    /// Never clamps: an out-of-bounds stored config loads and displays, and
    /// refuses here at run time.
    pub fn validate_mesh_study(&self, config: &MeshStudyConfig) -> Result<(), String> {
        config.validate().map_err(|e| e.to_string())?;
        if config.levels > self.max_levels {
            return Err(format!(
                "mesh study refused: levels {} exceeds limit {}",
                config.levels, self.max_levels
            ));
        }
        if config.max_elements > self.hard_max_elements {
            return Err(format!(
                "mesh study refused: max_elements {} exceeds hard ceiling {}",
                config.max_elements, self.hard_max_elements
            ));
        }
        if config.max_nodes == 0 {
            return Err("mesh study refused: max_nodes must be > 0".into());
        }
        Ok(())
    }
}

/// One retained job outcome (ledger entry). History is bounded by
/// `JobLimits::history_cap`; failures/cancels never overwrite freshness.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct JobRecord {
    pub id: JobId,
    pub kind: JobKind,
    pub geometry_hash_short: String,
    pub setup_hash_short: String,
    pub started_unix_ms: u64,
    pub outcome: String,
    pub message: Option<String>,
}

impl JobRecord {
    /// A record for owners without a CAD snapshot (shell/workbench/
    /// extension jobs): hashes are empty, never invented.
    pub fn new(id: JobId, kind: JobKind, outcome: &str, message: Option<String>) -> Self {
        Self {
            id,
            kind,
            geometry_hash_short: String::new(),
            setup_hash_short: String::new(),
            started_unix_ms: SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map(|d| d.as_millis() as u64)
                .unwrap_or(0),
            outcome: outcome.to_string(),
            message,
        }
    }

    pub fn from_snapshot(snapshot: &JobSnapshot, outcome: &str, message: Option<String>) -> Self {
        Self {
            id: snapshot.id,
            kind: snapshot.kind,
            geometry_hash_short: snapshot.geometry_hash.chars().take(12).collect(),
            setup_hash_short: snapshot.setup_hash.chars().take(12).collect(),
            started_unix_ms: snapshot.started_unix_ms,
            outcome: outcome.to_string(),
            message,
        }
    }
}

/// Bounded FIFO history; pushing past `cap` drops the oldest record.
pub fn push_job_record(history: &mut VecDeque<JobRecord>, cap: usize, record: JobRecord) {
    history.push_back(record);
    while history.len() > cap.max(1) {
        history.pop_front();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn snapshot(kind: JobKind) -> JobSnapshot {
        JobSnapshot::capture(
            kind,
            "part-0001".into(),
            "geom-a".into(),
            "setup-a".into(),
            None,
            "test-basis".into(),
            PathBuf::from("target/test-jobs"),
        )
    }

    #[test]
    fn job_stage_serializes_honestly_and_flags_finished() {
        assert!(!CadJobStage::Queued.is_finished());
        assert!(!CadJobStage::ExecutingWorkflow.is_finished());
        assert!(!CadJobStage::Cancelling.is_finished());
        assert!(CadJobStage::Completed.is_finished());
        assert!(CadJobStage::Cancelled {
            stage_reached: "queued".into()
        }
        .is_finished());
        let failed = CadJobStage::Failed {
            message: "kernel missing".into(),
        };
        assert!(failed.is_finished());
        let json = serde_json::to_value(&failed).unwrap();
        assert_eq!(json["stage"], "failed");
        assert_eq!(json["message"], "kernel missing");
    }

    #[test]
    fn job_ids_are_monotonic_and_never_reused_in_session() {
        let a = JobId::next();
        let b = JobId::next();
        assert!(b.0 > a.0);
    }

    #[test]
    fn snapshot_freshness_names_moved_axes() {
        let mut snap = snapshot(JobKind::MeshStudy);
        snap.config_hash = Some("cfg-a".into());
        assert_eq!(
            snap.freshness_against("geom-a", "setup-a", Some("cfg-a")),
            SnapshotFreshness::Current
        );
        match snap.freshness_against("geom-b", "setup-a", Some("cfg-a")) {
            SnapshotFreshness::Stale { reason } => assert!(reason.contains("geometry")),
            other => panic!("expected stale, got {other:?}"),
        }
        match snap.freshness_against("geom-a", "setup-b", Some("cfg-b")) {
            SnapshotFreshness::Stale { reason } => {
                assert!(reason.contains("setup"));
                assert!(reason.contains("mesh-study config"));
            }
            other => panic!("expected stale, got {other:?}"),
        }
        // Per-job dirs are disjoint.
        let other = snapshot(JobKind::Analysis);
        assert_ne!(snap.out_dir, other.out_dir);
    }

    #[test]
    fn failure_racing_cancel_stays_failed_with_detail() {
        let snap = snapshot(JobKind::Analysis);
        let handle = CadJobHandle::spawn_with(snap.clone(), move |cancel, sink| {
            sink.set(CadJobStage::ExecutingWorkflow);
            while !cancel.is_cancelled() {
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
            // Worker returns Ok despite cancellation.
            Err(JobFailure::failed("unreachable marker"))
        })
        .unwrap();
        handle.cancel();
        assert_eq!(handle.stage(), CadJobStage::Cancelling);
        let stage = handle.join();
        // Typed cause wins: this worker failed, so Failed even though the
        // token was set (failure-racing-cancel stays Failed).
        match stage {
            CadJobStage::Failed { message } => {
                assert!(message.contains("unreachable marker"));
                assert!(message.contains("cancellation was also requested"));
            }
            other => panic!("expected Failed, got {other:?}"),
        }
        assert!(handle.take_output().is_none());
        let _ = snap;
    }

    #[test]
    fn typed_cancel_reaches_cancelled_with_stage() {
        let snap = snapshot(JobKind::MeshStudy);
        let handle = CadJobHandle::spawn_with(snap, move |cancel, sink| {
            sink.set(CadJobStage::ExecutingMeshStudy);
            while !cancel.is_cancelled() {
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
            Err(JobFailure::cancelled("cancelled between levels"))
        })
        .unwrap();
        handle.cancel();
        match handle.join() {
            CadJobStage::Cancelled { stage_reached } => {
                assert_eq!(stage_reached, "executing_mesh_study");
            }
            other => panic!("expected Cancelled, got {other:?}"),
        }
        assert!(handle.take_output().is_none());
    }

    #[test]
    fn worker_panic_becomes_failed_with_payload() {
        let snap = snapshot(JobKind::Analysis);
        let handle = CadJobHandle::spawn_with(snap, move |_cancel, sink| {
            sink.set(CadJobStage::ExecutingWorkflow);
            panic!("boom-marker");
        })
        .unwrap();
        match handle.join() {
            CadJobStage::Failed { message } => {
                assert!(message.contains("worker panicked"));
                assert!(message.contains("boom-marker"));
            }
            other => panic!("expected Failed, got {other:?}"),
        }
    }

    #[test]
    fn registry_admission_queue_promotion_and_refusal() {
        let mut registry = JobRegistry::new(AdmissionPolicy {
            heavy_external: 1,
            heavy_cpu: 1,
            queue_cap: 2,
            queue_enabled: true,
            history_cap: 20,
        });
        let a = JobId::next();
        let b = JobId::next();
        let c = JobId::next();
        let d = JobId::next();
        let cpu = JobId::next();
        assert_eq!(
            registry.admit(a, JobClass::HeavyExternal),
            Admission::Running
        );
        // Class independence: HeavyCpu slot is separate.
        assert_eq!(registry.admit(cpu, JobClass::HeavyCpu), Admission::Running);
        assert_eq!(
            registry.admit(b, JobClass::HeavyExternal),
            Admission::Queued { position: 1 }
        );
        assert_eq!(
            registry.admit(c, JobClass::HeavyExternal),
            Admission::Queued { position: 2 }
        );
        match registry.admit(d, JobClass::HeavyExternal) {
            Admission::Refused { reason } => assert!(reason.contains("queue full")),
            other => panic!("expected refusal, got {other:?}"),
        }
        // Cancel queued never runs it; promotion is FIFO.
        assert!(registry.cancel_queued(b));
        assert_eq!(registry.finish(a), vec![c]);
        assert!(registry.is_running(c));
        assert_eq!(registry.queued_count(), 0);
    }

    #[test]
    fn registry_refuse_policy_names_reason() {
        let mut registry = JobRegistry::new(AdmissionPolicy {
            queue_enabled: false,
            ..AdmissionPolicy::default()
        });
        let a = JobId::next();
        let b = JobId::next();
        assert_eq!(
            registry.admit(a, JobClass::HeavyExternal),
            Admission::Running
        );
        match registry.admit(b, JobClass::HeavyExternal) {
            Admission::Refused { reason } => assert!(reason.contains("queueing is disabled")),
            other => panic!("expected refusal, got {other:?}"),
        }
    }

    #[test]
    fn job_limits_refuse_out_of_bounds_study_by_name() {
        let limits = JobLimits::default();
        let mut config = MeshStudyConfig::default();
        assert!(limits.validate_mesh_study(&config).is_ok());
        config.max_elements = limits.hard_max_elements + 1;
        let err = limits.validate_mesh_study(&config).unwrap_err();
        assert!(err.contains("hard ceiling"), "{err}");
        config = MeshStudyConfig::default();
        config.levels = limits.max_levels + 1;
        assert!(limits.validate_mesh_study(&config).is_err());
    }

    #[test]
    fn job_history_is_bounded_and_retains_outcomes() {
        let mut history = VecDeque::new();
        for outcome in ["failed", "failed", "cancelled", "completed"] {
            let snap = snapshot(JobKind::Analysis);
            push_job_record(
                &mut history,
                3,
                JobRecord::from_snapshot(&snap, outcome, None),
            );
        }
        assert_eq!(history.len(), 3);
        assert_eq!(history[0].outcome, "failed");
        assert_eq!(history[2].outcome, "completed");
    }

    #[test]
    fn spawn_analysis_reports_honest_failure_or_cancel_without_hanging() {
        let doc = CadDocument::new("job-test");
        let snap = snapshot(JobKind::Analysis);
        let handle = CadJobHandle::spawn_analysis(snap, doc, None).unwrap();
        let final_stage = handle.join();
        assert!(
            matches!(
                final_stage,
                CadJobStage::Failed { .. } | CadJobStage::Cancelled { .. }
            ),
            "expected honest failure when kernel/part missing, got {final_stage:?}"
        );
    }

    #[test]
    fn shared_registry_is_one_admission_authority_across_owners() {
        let shell = SharedJobRegistry::default();
        let panel = shell.clone();
        assert!(shell.same_instance(&panel));
        let solve = JobId::next();
        let workbench = JobId::next();
        let build = JobId::next();
        assert_eq!(shell.admit(solve, JobKind::SceneSolve.class()), Admission::Running);
        // Same HeavyCpu class through a different owner handle queues FIFO.
        assert_eq!(panel.admit(workbench, JobKind::WorkbenchRun.class()), Admission::Queued { position: 1 });
        assert_eq!(panel.admit(build, JobKind::ExtensionBuild.class()), Admission::Queued { position: 2 });
        assert!(panel.is_queued(workbench));
        // Duplicate admission and unknown finish are named/no-op, never
        // a second slot or a spurious promotion.
        match panel.admit(solve, JobClass::HeavyCpu) {
            Admission::Refused { reason } => assert!(reason.contains("already admitted"), "{reason}"),
            other => panic!("expected duplicate refusal, got {other:?}"),
        }
        assert!(panel.finish(JobId::next()).is_empty());
        assert!(panel.is_running(solve));
        // Cancel-queued never runs; finishing promotes the next FIFO job.
        assert!(panel.cancel_queued(workbench));
        assert_eq!(shell.finish(solve), vec![build]);
        assert!(shell.is_running(build));
    }

    #[test]
    fn shared_registry_history_is_bounded_with_outcomes() {
        let registry = SharedJobRegistry::new(AdmissionPolicy { history_cap: 3, ..AdmissionPolicy::default() });
        for outcome in ["failed", "failed", "cancelled", "completed"] {
            registry.record(JobRecord::new(JobId::next(), JobKind::SceneSolve, outcome, None));
        }
        let history = registry.history();
        assert_eq!(history.len(), 3);
        assert_eq!(history[2].outcome, "completed");
        assert_eq!(history[2].kind, JobKind::SceneSolve);
    }
}
