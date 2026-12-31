// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Reliable external-solver execution engine (Phase 3 of the 60–65% roadmap):
//! - Formal [`JobState`] state machine (`Queued -> Preparing -> Running ->
//!   Validating -> Completed | Failed | Cancelled`) with validated transitions
//! - Process-tree termination (Windows Job Object `KILL_ON_JOB_CLOSE` / Unix
//!   `process_group(0)` + `killpg`) so cancelling `cargo`/`gmsh`/`ccx`/`SU2`
//!   kills descendants instead of leaving orphaned compilers locking files
//! - Configurable wall-clock timeouts and cooperative [`CancelToken`] polling
//! - Isolated per-job temp workspace (cleaned on success, preserved on crash)
//! - Non-blocking stdout/stderr pipe drain on worker threads

use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::cancel::CancelToken;

/// Polling cadence when waiting for an external subprocess.
pub const JOB_POLL_INTERVAL: Duration = Duration::from_millis(20);

/// Monotonic counter for unique isolated job directories.
static JOB_SEQ: AtomicU64 = AtomicU64::new(1);

#[derive(Debug, Error)]
pub enum JobRunnerError {
    #[error("illegal job state transition: {from:?} -> {to:?}")]
    IllegalTransition { from: JobState, to: JobState },
    #[error("job '{job_id}' cancelled")]
    Cancelled { job_id: String },
    #[error("job '{job_id}' timed out after {timeout_ms} ms")]
    TimedOut { job_id: String, timeout_ms: u64 },
    #[error("failed to spawn '{program}' for job '{job_id}': {source}")]
    Spawn {
        job_id: String,
        program: String,
        source: std::io::Error,
    },
    #[error("job I/O error in '{path}': {source}")]
    Io {
        path: String,
        source: std::io::Error,
    },
}

/// Formal lifecycle states for a managed simulation job.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JobState {
    Queued,
    Preparing,
    Running,
    Validating,
    Completed,
    Failed,
    Cancelled,
}

impl JobState {
    /// Whether `self -> next` is a valid state-machine transition.
    pub fn can_transition_to(self, next: Self) -> bool {
        use JobState::*;
        matches!(
            (self, next),
            (Queued, Preparing)
                | (Queued, Cancelled)
                | (Preparing, Running)
                | (Preparing, Failed)
                | (Preparing, Cancelled)
                | (Running, Validating)
                | (Running, Failed)
                | (Running, Cancelled)
                | (Validating, Completed)
                | (Validating, Failed)
                | (Validating, Cancelled)
        )
    }

    /// True if no further transitions are allowed.
    pub fn is_terminal(self) -> bool {
        matches!(self, Self::Completed | Self::Failed | Self::Cancelled)
    }

    /// Advance the state machine, failing loudly on illegal transitions.
    pub fn transition(&mut self, next: Self) -> Result<(), JobRunnerError> {
        if !self.can_transition_to(next) {
            return Err(JobRunnerError::IllegalTransition {
                from: *self,
                to: next,
            });
        }
        *self = next;
        Ok(())
    }
}

/// Outcome of executing an external solver subprocess.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JobOutcome {
    pub job_id: String,
    pub state: JobState,
    pub exit_code: Option<i32>,
    pub elapsed_ms: u64,
    pub stdout: Vec<u8>,
    pub stderr: Vec<u8>,
    pub workdir: PathBuf,
    pub workdir_preserved: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub resources: Option<ResourceSnapshot>,
}

/// Best-effort resource snapshot captured around a managed job.
/// Unmeasured platform fields stay `None` (never fabricated zeros).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ResourceSnapshot {
    pub elapsed_ms: u64,
    pub workdir_bytes: u64,
    pub peak_rss_mb: Option<f64>,
    #[serde(default)]
    pub cpu_time_ms: Option<u64>,
}

/// Computes total regular-file bytes inside `dir` (non-failing, best effort).
pub fn measure_dir_bytes(dir: &Path) -> u64 {
    let mut total = 0_u64;
    if let Ok(entries) = std::fs::read_dir(dir) {
        for entry in entries.flatten() {
            let p = entry.path();
            if p.is_file() {
                total += entry.metadata().map(|m| m.len()).unwrap_or(0);
            } else if p.is_dir() {
                total += measure_dir_bytes(&p);
            }
        }
    }
    total
}

/// Bounded lock-free concurrency limiter preventing resource exhaustion when
/// multiple solver subprocesses are scheduled concurrently.
#[derive(Debug, Clone)]
pub struct ConcurrencySemaphore {
    max_permits: usize,
    in_flight: Arc<AtomicUsize>,
}

pub struct ConcurrencyPermit {
    in_flight: Arc<AtomicUsize>,
}

impl Drop for ConcurrencyPermit {
    fn drop(&mut self) {
        self.in_flight.fetch_sub(1, Ordering::AcqRel);
    }
}

impl ConcurrencySemaphore {
    pub fn new(max_permits: usize) -> Self {
        Self {
            max_permits: max_permits.max(1),
            in_flight: Arc::new(AtomicUsize::new(0)),
        }
    }

    pub fn try_acquire(&self) -> Option<ConcurrencyPermit> {
        loop {
            let cur = self.in_flight.load(Ordering::Acquire);
            if cur >= self.max_permits {
                return None;
            }
            if self
                .in_flight
                .compare_exchange(cur, cur + 1, Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
            {
                return Some(ConcurrencyPermit {
                    in_flight: Arc::clone(&self.in_flight),
                });
            }
        }
    }

    pub fn in_flight(&self) -> usize {
        self.in_flight.load(Ordering::Acquire)
    }
}

/// Isolated working directory for one simulation job.
pub struct JobWorkspace {
    pub job_id: String,
    pub path: PathBuf,
    preserve: bool,
}

impl JobWorkspace {
    pub fn create(prefix: &str) -> Result<Self, JobRunnerError> {
        let seq = JOB_SEQ.fetch_add(1, Ordering::Relaxed);
        let pid = std::process::id();
        let job_id = format!("{prefix}-{pid}-{seq}");
        let path = std::env::temp_dir().join("blackbird-jobs").join(&job_id);
        std::fs::create_dir_all(&path).map_err(|source| JobRunnerError::Io {
            path: path.display().to_string(),
            source,
        })?;
        Ok(Self {
            job_id,
            path,
            preserve: false,
        })
    }

    /// Keep the directory after drop (used for crash/failure post-mortem logs).
    pub fn preserve(&mut self) {
        self.preserve = true;
    }
}

impl Drop for JobWorkspace {
    fn drop(&mut self) {
        if !self.preserve {
            let _ = std::fs::remove_dir_all(&self.path);
        }
    }
}

/// Minimal platform process-tree guard ensuring descendant processes are
/// terminated when a job is cancelled or times out. On Windows this creates a
/// kernel Job Object with `JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE` and queries
/// process-tree peak memory and CPU time (falling back to `taskkill /T /F` if
/// the host denies `AssignProcessToJobObject`).
#[cfg(windows)]
mod tree {
    use std::ffi::c_void;
    use std::mem::{size_of, zeroed};
    use std::os::windows::io::AsRawHandle;
    use std::process::Child;

    type Handle = *mut c_void;
    const JOB_OBJECT_BASIC_ACCOUNTING_INFORMATION: u32 = 1;
    const JOB_OBJECT_EXTENDED_LIMIT_INFORMATION: u32 = 9;
    const JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE: u32 = 0x0000_2000;

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct IoCounters {
        read_op_count: u64,
        write_op_count: u64,
        other_op_count: u64,
        read_transfer_count: u64,
        write_transfer_count: u64,
        other_transfer_count: u64,
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct JobObjectBasicLimitInformation {
        per_process_user_time_limit: i64,
        per_job_user_time_limit: i64,
        limit_flags: u32,
        minimum_working_set_size: usize,
        maximum_working_set_size: usize,
        active_process_limit: u32,
        affinity: usize,
        priority_class: u32,
        scheduling_class: u32,
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct JobObjectExtendedLimitInformation {
        basic_limit_information: JobObjectBasicLimitInformation,
        io_info: IoCounters,
        process_memory_limit: usize,
        job_memory_limit: usize,
        peak_process_memory_used: usize,
        peak_job_memory_used: usize,
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct JobObjectBasicAccountingInformation {
        total_user_time: i64,
        total_kernel_time: i64,
        this_period_total_user_time: i64,
        this_period_total_kernel_time: i64,
        total_page_fault_count: u32,
        total_processes: u32,
        active_processes: u32,
        total_terminated_processes: u32,
    }

    extern "system" {
        fn CreateJobObjectW(security_attributes: *mut c_void, name: *const u16) -> Handle;
        fn SetInformationJobObject(
            job: Handle,
            info_class: u32,
            info: *const c_void,
            info_len: u32,
        ) -> i32;
        fn QueryInformationJobObject(
            job: Handle,
            info_class: u32,
            info: *mut c_void,
            info_len: u32,
            return_len: *mut u32,
        ) -> i32;
        fn AssignProcessToJobObject(job: Handle, process: Handle) -> i32;
        fn TerminateJobObject(job: Handle, exit_code: u32) -> i32;
        fn CloseHandle(handle: Handle) -> i32;
    }

    pub struct ProcessTree {
        job: Option<Handle>,
    }

    impl ProcessTree {
        pub fn attach(child: &Child) -> Self {
            unsafe {
                let job = CreateJobObjectW(std::ptr::null_mut(), std::ptr::null());
                if job.is_null() {
                    return Self { job: None };
                }
                let mut ext: JobObjectExtendedLimitInformation = zeroed();
                ext.basic_limit_information.limit_flags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
                let ok_set = SetInformationJobObject(
                    job,
                    JOB_OBJECT_EXTENDED_LIMIT_INFORMATION,
                    (&ext as *const JobObjectExtendedLimitInformation).cast::<c_void>(),
                    size_of::<JobObjectExtendedLimitInformation>() as u32,
                );
                if ok_set == 0 {
                    let _ = CloseHandle(job);
                    return Self { job: None };
                }
                let ok_assign = AssignProcessToJobObject(job, child.as_raw_handle().cast::<c_void>());
                if ok_assign == 0 {
                    let _ = CloseHandle(job);
                    return Self { job: None };
                }
                Self { job: Some(job) }
            }
        }

        pub fn telemetry(&self) -> (Option<f64>, Option<u64>) {
            let Some(job) = self.job else {
                return (None, None);
            };
            unsafe {
                let mut ext: JobObjectExtendedLimitInformation = zeroed();
                let mut ret_len = 0_u32;
                let peak_rss_mb = if QueryInformationJobObject(
                    job,
                    JOB_OBJECT_EXTENDED_LIMIT_INFORMATION,
                    (&mut ext as *mut JobObjectExtendedLimitInformation).cast::<c_void>(),
                    size_of::<JobObjectExtendedLimitInformation>() as u32,
                    &mut ret_len,
                ) != 0
                    && ext.peak_job_memory_used > 0
                {
                    Some(ext.peak_job_memory_used as f64 / (1024.0 * 1024.0))
                } else {
                    None
                };
                let mut acct: JobObjectBasicAccountingInformation = zeroed();
                let cpu_time_ms = if QueryInformationJobObject(
                    job,
                    JOB_OBJECT_BASIC_ACCOUNTING_INFORMATION,
                    (&mut acct as *mut JobObjectBasicAccountingInformation).cast::<c_void>(),
                    size_of::<JobObjectBasicAccountingInformation>() as u32,
                    &mut ret_len,
                ) != 0
                {
                    let total_100ns = acct
                        .total_user_time
                        .saturating_add(acct.total_kernel_time)
                        .max(0) as u64;
                    Some(total_100ns / 10_000)
                } else {
                    None
                };
                (peak_rss_mb, cpu_time_ms)
            }
        }

        pub fn kill(&self, child: &mut Child) {
            if let Some(job) = self.job {
                unsafe {
                    let _ = TerminateJobObject(job, 1);
                }
            } else {
                let pid = child.id();
                let _ = std::process::Command::new("taskkill")
                    .args(["/PID", &pid.to_string(), "/T", "/F"])
                    .stdout(std::process::Stdio::null())
                    .stderr(std::process::Stdio::null())
                    .status();
            }
            let _ = child.kill();
            let _ = child.wait();
        }
    }

    impl Drop for ProcessTree {
        fn drop(&mut self) {
            if let Some(job) = self.job.take() {
                unsafe {
                    let _ = CloseHandle(job);
                }
            }
        }
    }
}

#[cfg(unix)]
mod tree {
    use std::process::Child;

    pub struct ProcessTree;

    impl ProcessTree {
        pub fn attach(_child: &Child) -> Self {
            Self
        }

        pub fn telemetry(&self) -> (Option<f64>, Option<u64>) {
            (None, None)
        }

        pub fn kill(&self, child: &mut Child) {
            let pid = child.id();
            // Kill the child's process group (negative PID) when placed in its own group.
            let _ = std::process::Command::new("kill")
                .args(["-9", &format!("-{pid}")])
                .stdout(std::process::Stdio::null())
                .stderr(std::process::Stdio::null())
                .status();
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

/// Configure `command` to launch in its own OS process group where supported.
pub fn configure_process_group(command: &mut Command) {
    #[cfg(unix)]
    {
        use std::os::unix::process::CommandExt;
        command.process_group(0);
    }
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        const CREATE_NEW_PROCESS_GROUP: u32 = 0x0000_0200;
        command.creation_flags(CREATE_NO_WINDOW | CREATE_NEW_PROCESS_GROUP);
    }
}

/// Runs an external command with process-tree cancellation, wall-clock timeout,
/// non-blocking pipe draining, and optional workspace preservation on failure.
pub fn run_subprocess_managed(
    job_id: &str,
    program: &Path,
    args: &[String],
    workdir: &Path,
    cancel: &CancelToken,
    timeout: Option<Duration>,
) -> Result<JobOutcome, JobRunnerError> {
    let mut state = JobState::Queued;
    state.transition(JobState::Preparing)?;
    if cancel.is_cancelled() {
        state.transition(JobState::Cancelled)?;
        return Err(JobRunnerError::Cancelled {
            job_id: job_id.to_string(),
        });
    }
    let mut cmd = Command::new(program);
    cmd.args(args)
        .current_dir(workdir)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    configure_process_group(&mut cmd);

    let started = Instant::now();
    let mut child = cmd.spawn().map_err(|source| JobRunnerError::Spawn {
        job_id: job_id.to_string(),
        program: program.display().to_string(),
        source,
    })?;
    let tree = tree::ProcessTree::attach(&child);
    state.transition(JobState::Running)?;

    let mut stdout_pipe = child.stdout.take();
    let stdout_reader = std::thread::spawn(move || {
        let mut buf = Vec::new();
        if let Some(p) = stdout_pipe.as_mut() {
            let _ = p.read_to_end(&mut buf);
        }
        buf
    });
    let mut stderr_pipe = child.stderr.take();
    let stderr_reader = std::thread::spawn(move || {
        let mut buf = Vec::new();
        if let Some(p) = stderr_pipe.as_mut() {
            let _ = p.read_to_end(&mut buf);
        }
        buf
    });

    let status = loop {
        match child.try_wait() {
            Ok(Some(st)) => break st,
            Ok(None) => {
                if cancel.is_cancelled() {
                    tree.kill(&mut child);
                    drop(stdout_reader);
                    drop(stderr_reader);
                    state.transition(JobState::Cancelled)?;
                    return Err(JobRunnerError::Cancelled {
                        job_id: job_id.to_string(),
                    });
                }
                if let Some(limit) = timeout {
                    if started.elapsed() >= limit {
                        tree.kill(&mut child);
                        drop(stdout_reader);
                        drop(stderr_reader);
                        state.transition(JobState::Failed)?;
                        return Err(JobRunnerError::TimedOut {
                            job_id: job_id.to_string(),
                            timeout_ms: limit.as_millis() as u64,
                        });
                    }
                }
                std::thread::sleep(JOB_POLL_INTERVAL);
            }
            Err(source) => {
                tree.kill(&mut child);
                drop(stdout_reader);
                drop(stderr_reader);
                state.transition(JobState::Failed)?;
                return Err(JobRunnerError::Spawn {
                    job_id: job_id.to_string(),
                    program: program.display().to_string(),
                    source,
                });
            }
        }
    };

    let (peak_rss_mb, cpu_time_ms) = tree.telemetry();
    let stdout = stdout_reader.join().unwrap_or_default();
    let stderr = stderr_reader.join().unwrap_or_default();
    let elapsed_ms = started.elapsed().as_millis() as u64;
    let resources = Some(ResourceSnapshot {
        elapsed_ms,
        workdir_bytes: measure_dir_bytes(workdir),
        peak_rss_mb,
        cpu_time_ms,
    });
    if status.success() {
        state.transition(JobState::Validating)?;
        state.transition(JobState::Completed)?;
    } else {
        state.transition(JobState::Failed)?;
    }
    Ok(JobOutcome {
        job_id: job_id.to_string(),
        state,
        exit_code: status.code(),
        elapsed_ms,
        stdout,
        stderr,
        workdir: workdir.to_path_buf(),
        workdir_preserved: !status.success(),
        resources,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn job_state_machine_enforces_valid_transitions() {
        let mut s = JobState::Queued;
        assert!(s.transition(JobState::Completed).is_err());
        s.transition(JobState::Preparing).unwrap();
        s.transition(JobState::Running).unwrap();
        s.transition(JobState::Validating).unwrap();
        s.transition(JobState::Completed).unwrap();
        assert!(s.is_terminal());
        assert!(s.transition(JobState::Running).is_err());
    }

    #[test]
    fn job_workspace_cleans_on_drop_unless_preserved() {
        let clean_path;
        {
            let ws = JobWorkspace::create("unit-clean").unwrap();
            clean_path = ws.path.clone();
            assert!(clean_path.is_dir());
        }
        assert!(!clean_path.exists());

        let kept_path;
        {
            let mut ws = JobWorkspace::create("unit-keep").unwrap();
            kept_path = ws.path.clone();
            ws.preserve();
        }
        assert!(kept_path.exists());
        let _ = std::fs::remove_dir_all(&kept_path);
    }

    #[test]
    fn managed_subprocess_cancels_and_times_out() {
        let ws = JobWorkspace::create("unit-timeout").unwrap();
        #[cfg(windows)]
        let (prog, args) = (
            Path::new("powershell"),
            vec!["-NoProfile".into(), "-Command".into(), "Start-Sleep -Seconds 10".into()],
        );
        #[cfg(unix)]
        let (prog, args) = (Path::new("sleep"), vec!["10".into()]);

        let err = run_subprocess_managed(
            &ws.job_id,
            prog,
            &args,
            &ws.path,
            &CancelToken::never(),
            Some(Duration::from_millis(200)),
        )
        .expect_err("long sleep must time out");
        assert!(matches!(err, JobRunnerError::TimedOut { .. }), "got {err}");

        let token = CancelToken::new();
        token.cancel();
        let err2 = run_subprocess_managed(
            &ws.job_id,
            prog,
            &args,
            &ws.path,
            &token,
            Some(Duration::from_secs(5)),
        )
        .expect_err("pre-cancelled token must abort");
        assert!(matches!(err2, JobRunnerError::Cancelled { .. }), "got {err2}");
    }

    #[test]
    fn concurrency_semaphore_bounds_in_flight_jobs_and_releases_on_drop() {
        let sem = ConcurrencySemaphore::new(2);
        let p1 = sem.try_acquire().expect("permit 1");
        let p2 = sem.try_acquire().expect("permit 2");
        assert!(sem.try_acquire().is_none(), "3rd permit must be refused");
        assert_eq!(sem.in_flight(), 2);
        drop(p1);
        assert_eq!(sem.in_flight(), 1);
        let _p3 = sem.try_acquire().expect("permit 3 after drop");
        assert_eq!(sem.in_flight(), 2);
        drop(p2);
        assert_eq!(sem.in_flight(), 1);
    }

    #[test]
    fn dir_bytes_and_nested_grandchild_cancel_work() {
        let ws = JobWorkspace::create("unit-tree").unwrap();
        let f = ws.path.join("payload.bin");
        std::fs::write(&f, vec![0u8; 256]).unwrap();
        assert_eq!(measure_dir_bytes(&ws.path), 256);

        let token = CancelToken::new();
        let stopper = token.clone();
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(180));
            stopper.cancel();
        });
        #[cfg(windows)]
        let (prog, args) = (
            Path::new("powershell"),
            vec![
                "-NoProfile".into(),
                "-Command".into(),
                "Start-Process -NoNewWindow -Wait powershell -ArgumentList '-NoProfile','-Command','Start-Sleep -Seconds 15'".into(),
            ],
        );
        #[cfg(unix)]
        let (prog, args) = (
            Path::new("sh"),
            vec!["-c".into(), "sleep 15 & wait".into()],
        );
        let start = Instant::now();
        let err = run_subprocess_managed(
            &ws.job_id,
            prog,
            &args,
            &ws.path,
            &token,
            Some(Duration::from_secs(10)),
        )
        .expect_err("nested grandchild must cancel cleanly");
        assert!(matches!(err, JobRunnerError::Cancelled { .. }), "got {err}");
        assert!(
            start.elapsed() < Duration::from_secs(5),
            "cancel waited too long: {:?}",
            start.elapsed()
        );
    }
}
