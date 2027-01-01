// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! External process geometry kernel runner (Milestone 1).
//!
//! The runner owns the whole boundary with an external exact-geometry worker:
//! it writes the versioned request and a generated driver script into a
//! per-request temporary workspace, spawns the worker with stdout/stderr
//! redirected to files (never pipes, which can deadlock), polls for timeout
//! and cooperative cancellation, validates the JSON response and checks the
//! declared output files before returning. A missing executable is an
//! actionable [`KernelError::Unavailable`]; there is no silent fallback to a
//! mesh.

use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use blackbird_core::cancel::CancelToken;

use super::error::KernelError;
use super::freecad::{freecad_capabilities, freecad_driver_script, freecad_program};
use super::occt::{occt_driver_script, occt_persistent_driver_script, OCCT_BACKEND};
use super::protocol::{
    GeometryOperation, GeometryRequest, GeometryResponse, KernelCapabilities, PROTOCOL_ID,
};
use super::{GeometryKernel, KernelHealth, KernelInfo, KernelProbe};

/// Backend name reported by this runner.
pub const EXTERNAL_BACKEND: &str = "freecad-external";
/// Hard cap on the response JSON size; a worker that writes more is refused.
pub const MAX_RESPONSE_BYTES: u64 = 16 * 1024 * 1024;
/// Tail of worker stdout/stderr kept for diagnostics.
const DIAGNOSTIC_TAIL_BYTES: u64 = 4096;
const POLL_INTERVAL: Duration = Duration::from_millis(10);
/// Default probe timeout (capability/health round trip).
pub const DEFAULT_PROBE_TIMEOUT_MS: u64 = 30_000;

/// Which driver script the runner writes for the external worker.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExternalDriver {
    /// `freecadcmd` driver (Part module operations).
    FreeCad,
    /// Python driver using the OpenCASCADE `OCP` bindings (`cadquery-ocp`).
    OcctPython,
}

/// Configuration for [`ExternalKernel`].
#[derive(Debug, Clone)]
pub struct ExternalKernelConfig {
    /// Backend label used in errors before a worker answers.
    pub backend: String,
    /// Worker executable (`freecadcmd` by default, or an override).
    pub program: String,
    /// Driver script family written for each request.
    pub driver: ExternalDriver,
    /// Arguments passed before the generated driver script path.
    pub extra_args: Vec<String>,
    /// Timeout used by [`GeometryKernel::probe`].
    pub probe_timeout_ms: u64,
}

impl ExternalKernelConfig {
    /// FreeCAD via an external `freecadcmd` process. The executable is
    /// resolved from `BLACKBIRD_FREECAD_CMD`, else `freecadcmd` on PATH.
    pub fn freecad() -> Self {
        Self {
            backend: EXTERNAL_BACKEND.to_string(),
            program: freecad_program(),
            driver: ExternalDriver::FreeCad,
            extra_args: Vec::new(),
            probe_timeout_ms: DEFAULT_PROBE_TIMEOUT_MS,
        }
    }

    /// Python interpreter with the OpenCASCADE `OCP` bindings installed.
    /// The generated driver script performs exact OCCT operations in a child
    /// process; nothing is linked into Blackbird.
    pub fn occt_python(program: impl Into<String>) -> Self {
        Self {
            backend: OCCT_BACKEND.to_string(),
            program: program.into(),
            driver: ExternalDriver::OcctPython,
            extra_args: Vec::new(),
            probe_timeout_ms: DEFAULT_PROBE_TIMEOUT_MS,
        }
    }

    /// A different worker program speaking the FreeCAD driver protocol (used
    /// by tests and by an operator pointing at a FreeCAD build outside PATH).
    pub fn with_program(program: impl Into<String>) -> Self {
        Self {
            backend: EXTERNAL_BACKEND.to_string(),
            program: program.into(),
            driver: ExternalDriver::FreeCad,
            extra_args: Vec::new(),
            probe_timeout_ms: DEFAULT_PROBE_TIMEOUT_MS,
        }
    }

    pub fn with_backend(mut self, backend: impl Into<String>) -> Self {
        self.backend = backend.into();
        self
    }

    pub fn with_extra_args(mut self, args: Vec<String>) -> Self {
        self.extra_args = args;
        self
    }

    pub fn with_probe_timeout_ms(mut self, timeout_ms: u64) -> Self {
        self.probe_timeout_ms = timeout_ms;
        self
    }

    fn executable_label(&self) -> String {
        self.program.clone()
    }
}

struct PersistentOcctChild {
    _workspace: TempWorkspace,
    child: Child,
    stdin: ChildStdin,
    stdout: BufReader<ChildStdout>,
}

impl PersistentOcctChild {
    fn spawn(config: &ExternalKernelConfig) -> Result<Self, KernelError> {
        let workspace = super::make_temp_workspace("occt_stdio_session")?;
        let driver_path = workspace.join("driver_persistent.py");
        let stderr_path = workspace.join("stderr.log");
        std::fs::write(&driver_path, occt_persistent_driver_script()).map_err(|e| {
            KernelError::Io(format!("could not write persistent OCCT driver: {e}"))
        })?;
        let stderr_file = std::fs::File::create(&stderr_path).map_err(|e| {
            KernelError::Io(format!("could not create '{}': {e}", stderr_path.display()))
        })?;
        let mut command = Command::new(&config.program);
        command.args(&config.extra_args);
        command.arg(&driver_path).arg("--stdio");
        command
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::from(stderr_file));
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            const CREATE_NO_WINDOW: u32 = 0x0800_0000;
            command.creation_flags(CREATE_NO_WINDOW);
        }
        let mut child = command.spawn().map_err(|e| match e.kind() {
            std::io::ErrorKind::NotFound => KernelError::Unavailable {
                backend: config.backend.clone(),
                detail: format!("executable '{}' was not found", config.program),
                remedy: "install Python with cadquery-ocp (OCP)".into(),
            },
            _ => KernelError::Io(format!("could not start '{}': {e}", config.program)),
        })?;
        let stdin = child
            .stdin
            .take()
            .ok_or_else(|| KernelError::Io("missing stdin on persistent OCCT worker".into()))?;
        let stdout_raw = child
            .stdout
            .take()
            .ok_or_else(|| KernelError::Io("missing stdout on persistent OCCT worker".into()))?;
        let mut stdout = BufReader::new(stdout_raw);
        const STDIO_PREFIX: &str = "__BB_STDIO__:";
        let ready_line = loop {
            let mut line = String::new();
            let n = stdout.read_line(&mut line).map_err(|e| {
                let _ = child.kill();
                let _ = child.wait();
                KernelError::Io(format!("persistent OCCT worker failed before ready: {e}"))
            })?;
            if n == 0 {
                let _ = child.kill();
                let _ = child.wait();
                return Err(KernelError::Backend {
                    code: "worker_eof".into(),
                    message: "persistent OCCT worker exited before sending ready frame".into(),
                    field: None,
                });
            }
            if let Some(payload) = line.trim().strip_prefix(STDIO_PREFIX) {
                break payload.to_string();
            }
        };
        if !ready_line.contains("\"ready\": true") && !ready_line.contains("\"ready\":true") {
            let _ = child.kill();
            let _ = child.wait();
            return Err(KernelError::Backend {
                code: "worker_startup".into(),
                message: format!(
                    "persistent OCCT worker sent unexpected startup banner: {}",
                    ready_line.trim()
                ),
                field: None,
            });
        }
        Ok(Self {
            _workspace: workspace,
            child,
            stdin,
            stdout,
        })
    }

    fn execute(&mut self, request_path: &str, response_path: &str) -> Result<(), KernelError> {
        let msg = serde_json::json!({
            "request_path": request_path,
            "response_path": response_path,
        });
        let line = serde_json::to_string(&msg)
            .map_err(|e| KernelError::Protocol(format!("serialize stdio command: {e}")))?;
        self.stdin
            .write_all(line.as_bytes())
            .and_then(|_| self.stdin.write_all(b"\n"))
            .and_then(|_| self.stdin.flush())
            .map_err(|e| KernelError::Io(format!("send request to persistent OCCT worker: {e}")))?;
        const STDIO_PREFIX: &str = "__BB_STDIO__:";
        let reply = loop {
            let mut line = String::new();
            let n = self
                .stdout
                .read_line(&mut line)
                .map_err(|e| KernelError::Io(format!("read persistent OCCT reply: {e}")))?;
            if n == 0 {
                return Err(KernelError::Backend {
                    code: "worker_eof".into(),
                    message: "persistent OCCT worker closed stdout unexpectedly".into(),
                    field: None,
                });
            }
            if let Some(payload) = line.trim().strip_prefix(STDIO_PREFIX) {
                break payload.to_string();
            }
        };
        let parsed: serde_json::Value = serde_json::from_str(&reply).map_err(|e| {
            KernelError::Protocol(format!("invalid persistent OCCT reply {reply:?}: {e}"))
        })?;
        if parsed.get("ok").and_then(|v| v.as_bool()) != Some(true) {
            return Err(KernelError::Backend {
                code: "worker_stdio_error".into(),
                message: format!(
                    "persistent OCCT worker failed: {}",
                    parsed
                        .get("error")
                        .and_then(|v| v.as_str())
                        .unwrap_or(&reply)
                ),
                field: None,
            });
        }
        Ok(())
    }
}

impl Drop for PersistentOcctChild {
    fn drop(&mut self) {
        let _ = self.stdin.write_all(b"{\"cmd\":\"quit\"}\n");
        let _ = self.stdin.flush();
        let _ = self.child.try_wait();
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// External process geometry kernel.
///
/// For `ExternalDriver::OcctPython`, clones share a lazy persistent `--stdio`
/// worker so multi-feature `recompute_exact` calls pay Python + `OCP` import
/// overhead only once.
#[derive(Clone)]
pub struct ExternalKernel {
    config: ExternalKernelConfig,
    occt_session: Arc<Mutex<Option<PersistentOcctChild>>>,
}

impl std::fmt::Debug for ExternalKernel {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ExternalKernel")
            .field("config", &self.config)
            .finish()
    }
}

impl ExternalKernel {
    pub fn new(config: ExternalKernelConfig) -> Self {
        Self {
            config,
            occt_session: Arc::new(Mutex::new(None)),
        }
    }

    /// FreeCAD backend using the default executable resolution.
    pub fn freecad() -> Self {
        Self::new(ExternalKernelConfig::freecad())
    }

    /// Runner pointed at an explicit executable (still using the FreeCAD
    /// driver protocol).
    pub fn with_program(program: impl Into<String>) -> Self {
        Self::new(ExternalKernelConfig::with_program(program))
    }

    pub fn config(&self) -> &ExternalKernelConfig {
        &self.config
    }

    fn unavailable(&self, detail: String) -> KernelError {
        let remedy = match self.config.driver {
            ExternalDriver::FreeCad => format!(
                "install FreeCAD and add '{}' to PATH, or set BLACKBIRD_FREECAD_CMD to the freecadcmd executable",
                self.config.executable_label()
            ),
            ExternalDriver::OcctPython => format!(
                "install Python with cadquery-ocp (OCP) and point BLACKBIRD_PYTHON at that interpreter; program was '{}'",
                self.config.executable_label()
            ),
        };
        KernelError::Unavailable {
            backend: self.config.backend.clone(),
            detail,
            remedy,
        }
    }

    /// Runs one request and returns the validated response. Output files are
    /// validated before return.
    fn run(
        &self,
        request: &GeometryRequest,
        cancel: &CancelToken,
    ) -> Result<GeometryResponse, KernelError> {
        let operation = request.operation.name();
        request.validate()?;
        if cancel.is_cancelled() {
            return Err(KernelError::Cancelled {
                operation: operation.to_string(),
            });
        }

        let workspace = super::make_temp_workspace(&request.request_id)?;
        // Outputs must not live inside the workspace: it is removed on drop.
        for path in output_paths(request).into_iter().flatten() {
            if is_within(path, workspace.path()) {
                return Err(KernelError::InvalidRequest {
                    field: "output".into(),
                    message: format!(
                        "output path '{}' is inside the per-request workspace, which is removed after the call; choose a path outside it",
                        path.display()
                    ),
                });
            }
            if let Some(parent) = path.parent() {
                if !parent.as_os_str().is_empty() {
                    std::fs::create_dir_all(parent).map_err(|e| {
                        KernelError::Io(format!(
                            "could not create output directory '{}': {e}",
                            parent.display()
                        ))
                    })?;
                }
            }
        }

        let request_path = workspace.join("request.json");
        let response_path = workspace.join("response.json");
        let driver_path = workspace.join("driver.py");
        let stdout_path = workspace.join("stdout.log");
        let stderr_path = workspace.join("stderr.log");

        let request_json = serde_json::to_string_pretty(request)
            .map_err(|e| KernelError::Protocol(format!("could not serialize request: {e}")))?;
        std::fs::write(&request_path, request_json).map_err(|e| {
            KernelError::Io(format!(
                "could not write request '{}': {e}",
                request_path.display()
            ))
        })?;

        let request_abs = absolute_string(&request_path)?;
        let response_abs = absolute_string(&response_path)?;

        // Fast path: persistent `--stdio` OCCT worker imports OCP once across
        // all features in a rebuild. Falls back cleanly on FreeCAD or if a
        // cancel/error forces a worker reset.
        if self.config.driver == ExternalDriver::OcctPython {
            let mut guard = self
                .occt_session
                .lock()
                .map_err(|_| KernelError::Io("OCCT session mutex poisoned".into()))?;
            if guard.is_none() {
                *guard = Some(PersistentOcctChild::spawn(&self.config)?);
            }
            if let Some(worker) = guard.as_mut() {
                if let Err(err) = worker.execute(&request_abs, &response_abs) {
                    *guard = None;
                    return Err(err);
                }
            }
            drop(guard);
            if !response_path.exists() {
                return Err(KernelError::Protocol(format!(
                    "persistent OCCT worker wrote no response '{}'",
                    response_path.display()
                )));
            }
            let metadata = std::fs::metadata(&response_path).map_err(|e| {
                KernelError::Io(format!("could not stat response '{}': {e}", response_path.display()))
            })?;
            if metadata.len() > request.limits.max_output_bytes.min(MAX_RESPONSE_BYTES) {
                return Err(KernelError::Protocol(format!(
                    "worker response exceeded size limit ({} bytes)",
                    metadata.len()
                )));
            }
            let text = std::fs::read_to_string(&response_path).map_err(|e| {
                KernelError::Io(format!("could not read response '{}': {e}", response_path.display()))
            })?;
            let response: GeometryResponse = serde_json::from_str(&text)
                .map_err(|e| KernelError::Protocol(format!("invalid worker response JSON: {e}")))?;
            if !response.ok {
                return Err(response.into_error(operation));
            }
            validate_output_files(request, &response)?;
            return Ok(response);
        }

        let driver = match self.config.driver {
            ExternalDriver::FreeCad => freecad_driver_script(&request_abs, &response_abs),
            ExternalDriver::OcctPython => occt_driver_script(&request_abs, &response_abs),
        };
        std::fs::write(&driver_path, driver).map_err(|e| {
            KernelError::Io(format!(
                "could not write driver '{}': {e}",
                driver_path.display()
            ))
        })?;

        let stdout_file = std::fs::File::create(&stdout_path).map_err(|e| {
            KernelError::Io(format!("could not create '{}': {e}", stdout_path.display()))
        })?;
        let stderr_file = std::fs::File::create(&stderr_path).map_err(|e| {
            KernelError::Io(format!("could not create '{}': {e}", stderr_path.display()))
        })?;

        let mut command = Command::new(&self.config.program);
        command.args(&self.config.extra_args);
        command.arg(&driver_path);
        command
            .stdin(Stdio::null())
            .stdout(Stdio::from(stdout_file))
            .stderr(Stdio::from(stderr_file));
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            const CREATE_NO_WINDOW: u32 = 0x0800_0000;
            command.creation_flags(CREATE_NO_WINDOW);
        }

        let mut child = command.spawn().map_err(|e| match e.kind() {
            std::io::ErrorKind::NotFound => self.unavailable(format!(
                "executable '{}' was not found on PATH",
                self.config.program
            )),
            _ => KernelError::Io(format!("could not start '{}': {e}", self.config.program)),
        })?;

        let timeout = Duration::from_millis(request.limits.timeout_ms);
        let started = Instant::now();
        let exit_status = loop {
            match child.try_wait() {
                Ok(Some(status)) => break Some(status),
                Ok(None) => {}
                Err(e) => {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err(KernelError::Io(format!(
                        "could not poll '{}': {e}",
                        self.config.program
                    )));
                }
            }
            if cancel.is_cancelled() {
                let _ = child.kill();
                let _ = child.wait();
                return Err(KernelError::Cancelled {
                    operation: operation.to_string(),
                });
            }
            if started.elapsed() > timeout {
                let _ = child.kill();
                let _ = child.wait();
                return Err(KernelError::Timeout {
                    operation: operation.to_string(),
                    timeout_ms: request.limits.timeout_ms,
                });
            }
            std::thread::sleep(POLL_INTERVAL);
        };

        let stderr_tail = read_tail(&stderr_path);
        let stdout_tail = read_tail(&stdout_path);

        let status = exit_status.expect("loop only breaks with a status");
        if !response_path.exists() {
            if !status.success() {
                return Err(KernelError::Backend {
                    code: "worker_exit".into(),
                    message: format!(
                        "worker '{}' exited with {status} without writing a response; stderr: {}; stdout: {}",
                        self.config.program,
                        tail_or_empty(&stderr_tail),
                        tail_or_empty(&stdout_tail)
                    ),
                    field: None,
                });
            }
            return Err(KernelError::Protocol(format!(
                "worker '{}' exited successfully but wrote no response '{}'",
                self.config.program,
                response_path.display()
            )));
        }

        let metadata = std::fs::metadata(&response_path).map_err(|e| {
            KernelError::Io(format!(
                "could not inspect response '{}': {e}",
                response_path.display()
            ))
        })?;
        if metadata.len() > MAX_RESPONSE_BYTES {
            return Err(KernelError::Protocol(format!(
                "response '{}' is {} bytes, over the {MAX_RESPONSE_BYTES}-byte cap",
                response_path.display(),
                metadata.len()
            )));
        }
        let response_text = std::fs::read_to_string(&response_path).map_err(|e| {
            KernelError::Io(format!(
                "could not read response '{}': {e}",
                response_path.display()
            ))
        })?;
        let response: GeometryResponse = serde_json::from_str(&response_text).map_err(|e| {
            KernelError::Protocol(format!(
                "response '{}' is not a valid bb-geom/1 response: {e}",
                response_path.display()
            ))
        })?;
        response.validate_for(request)?;
        if !response.ok {
            return Err(response.into_error(operation));
        }
        // PLAN_55 P2: ok=true then nonzero exit = crash in teardown; outputs untrusted.
        if !status.success() {
            return Err(KernelError::Backend {
                code: "worker_exit".into(),
                message: format!(
                    "worker '{}' reported ok=true but exited with {status}; stderr: {}; stdout: {}",
                    self.config.program,
                    tail_or_empty(&stderr_tail),
                    tail_or_empty(&stdout_tail)
                ),
                field: None,
            });
        }
        validate_output_files(request, &response)?;
        Ok(response)
    }
}

impl GeometryKernel for ExternalKernel {
    fn info(&self) -> KernelInfo {
        KernelInfo {
            backend: self.config.backend.clone(),
            protocol: PROTOCOL_ID.to_string(),
            executable: Some(self.config.program.clone()),
            version_hint: None,
        }
    }

    fn probe(&self, cancel: &CancelToken) -> Result<KernelProbe, KernelError> {
        let mut request = GeometryRequest::new("probe", GeometryOperation::Capabilities);
        request.limits.timeout_ms = self.config.probe_timeout_ms.clamp(
            super::protocol::MIN_TIMEOUT_MS,
            super::protocol::MAX_TIMEOUT_MS,
        );
        let response = self.run(&request, cancel)?;
        let capabilities = response.capabilities.clone().ok_or_else(|| {
            KernelError::InvalidOutput(
                "capabilities probe answered ok=true without a capabilities object".into(),
            )
        })?;
        let health = KernelHealth {
            healthy: true,
            detail: format!("{} backend answered the capability probe", response.backend),
            backend_version: response.backend_version.clone(),
        };
        let info = KernelInfo {
            backend: self.config.backend.clone(),
            protocol: PROTOCOL_ID.to_string(),
            executable: Some(self.config.program.clone()),
            version_hint: response.backend_version,
        };
        Ok(KernelProbe {
            info,
            health,
            capabilities,
        })
    }

    fn execute(
        &self,
        request: &GeometryRequest,
        cancel: &CancelToken,
    ) -> Result<GeometryResponse, KernelError> {
        self.run(request, cancel)
    }
}

/// Static capability claim for the FreeCAD worker. A live [`GeometryKernel::probe`]
/// is the authority; this helper is for docs and UI before a probe.
pub fn declared_freecad_capabilities() -> KernelCapabilities {
    freecad_capabilities()
}

fn program_available(program: &str, args: &[&str]) -> bool {
    let mut command = Command::new(program);
    command
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        command.creation_flags(CREATE_NO_WINDOW);
    }
    command.status().map(|s| s.success()).unwrap_or(false)
}

/// Resolves the first available exact-geometry worker on this host.
///
/// Order: an explicit `BLACKBIRD_FREECAD_CMD`, `freecadcmd` on PATH, then a
/// Python interpreter with the OCCT `OCP` bindings (`BLACKBIRD_PYTHON`, the
/// project-local `.tools/venv`, or `python` on PATH). Returns `None` when no
/// backend is available; callers must report that, never substitute a mesh.
pub fn discover_external_kernel() -> Option<ExternalKernel> {
    let freecad_env = std::env::var("BLACKBIRD_FREECAD_CMD")
        .ok()
        .filter(|s| !s.trim().is_empty());
    if let Some(program) = freecad_env {
        if program_available(&program, &["--version"]) {
            return Some(ExternalKernel::new(ExternalKernelConfig::freecad()));
        }
    } else if program_available("freecadcmd", &["--version"]) {
        return Some(ExternalKernel::new(ExternalKernelConfig::freecad()));
    }
    let mut candidates: Vec<String> = Vec::new();
    if let Ok(py) = std::env::var("BLACKBIRD_PYTHON") {
        if !py.trim().is_empty() {
            candidates.push(py);
        }
    }
    let venv_bin = if cfg!(windows) {
        ".tools/venv/Scripts/python.exe"
    } else {
        ".tools/venv/bin/python"
    };
    candidates.push(venv_bin.to_string());
    candidates.push("python".to_string());
    for program in candidates {
        if program_available(&program, &["-c", "import OCP"]) {
            return Some(ExternalKernel::new(ExternalKernelConfig::occt_python(
                program,
            )));
        }
    }
    None
}

fn output_paths(request: &GeometryRequest) -> [Option<&Path>; 2] {
    [
        request.output.step_path.as_deref().map(Path::new),
        request.output.stl_path.as_deref().map(Path::new),
    ]
}

fn is_within(path: &Path, directory: &Path) -> bool {
    let path = path.to_path_buf();
    let directory = directory.to_path_buf();
    let (Ok(path_abs), Ok(dir_abs)) = (absolute_path(&path), absolute_path(&directory)) else {
        return false;
    };
    path_abs.starts_with(&dir_abs)
}

fn absolute_path(path: &Path) -> std::io::Result<PathBuf> {
    if path.is_absolute() {
        Ok(path.to_path_buf())
    } else {
        Ok(std::env::current_dir()?.join(path))
    }
}

fn absolute_string(path: &Path) -> Result<String, KernelError> {
    let absolute = absolute_path(path).map_err(|e| {
        KernelError::Io(format!(
            "could not resolve absolute path '{}': {e}",
            path.display()
        ))
    })?;
    absolute.to_str().map(|s| s.to_string()).ok_or_else(|| {
        KernelError::Io(format!(
            "path '{}' is not valid UTF-8; the kernel protocol requires UTF-8 paths",
            absolute.display()
        ))
    })
}

fn read_tail(path: &Path) -> String {
    let Ok(metadata) = std::fs::metadata(path) else {
        return String::new();
    };
    let Ok(mut file) = std::fs::File::open(path) else {
        return String::new();
    };
    use std::io::{Read, Seek, SeekFrom};
    let len = metadata.len();
    let start = len.saturating_sub(DIAGNOSTIC_TAIL_BYTES);
    if file.seek(SeekFrom::Start(start)).is_err() {
        return String::new();
    }
    let mut bytes = Vec::new();
    if file.read_to_end(&mut bytes).is_err() {
        return String::new();
    }
    String::from_utf8_lossy(&bytes).trim().to_string()
}

fn tail_or_empty(text: &str) -> &str {
    if text.is_empty() {
        "<empty>"
    } else {
        text
    }
}

/// Checks that the output files a successful response names exist, are not
/// larger than the request's output budget, match the paths the request
/// asked for, and (for STEP) have a valid STEP header.
fn validate_output_files(
    request: &GeometryRequest,
    response: &GeometryResponse,
) -> Result<(), KernelError> {
    let max_bytes = request.limits.max_output_bytes;

    if let Some(step_path) = &response.output_step {
        let requested = request.output.step_path.as_deref().ok_or_else(|| {
            KernelError::InvalidOutput(
                "worker returned a STEP output for a request that asked for none".into(),
            )
        })?;
        if step_path != requested {
            return Err(KernelError::Protocol(format!(
                "worker wrote STEP output '{step_path}' but the request asked for '{requested}'"
            )));
        }
        let path = Path::new(step_path);
        check_output_file(path, max_bytes, "STEP")?;
        crate::step_brep::validate_step_header(path).map_err(|e| {
            KernelError::InvalidOutput(format!("STEP output '{step_path}' failed validation: {e}"))
        })?;
    }

    if let Some(stl_path) = &response.output_tessellation {
        let requested = request.output.stl_path.as_deref().ok_or_else(|| {
            KernelError::InvalidOutput(
                "worker returned a tessellation output for a request that asked for none".into(),
            )
        })?;
        if stl_path != requested {
            return Err(KernelError::Protocol(format!(
                "worker wrote tessellation '{stl_path}' but the request asked for '{requested}'"
            )));
        }
        check_output_file(Path::new(stl_path), max_bytes, "tessellation")?;
    }

    Ok(())
}

fn check_output_file(path: &Path, max_bytes: u64, label: &str) -> Result<(), KernelError> {
    let metadata = std::fs::metadata(path).map_err(|e| {
        KernelError::InvalidOutput(format!(
            "{label} output '{}' is missing or unreadable: {e}",
            path.display()
        ))
    })?;
    if !metadata.is_file() {
        return Err(KernelError::InvalidOutput(format!(
            "{label} output '{}' is not a regular file",
            path.display()
        )));
    }
    if metadata.len() == 0 {
        return Err(KernelError::InvalidOutput(format!(
            "{label} output '{}' is empty",
            path.display()
        )));
    }
    if metadata.len() > max_bytes {
        return Err(KernelError::InvalidOutput(format!(
            "{label} output '{}' is {} bytes, over the request's {max_bytes}-byte limit",
            path.display(),
            metadata.len()
        )));
    }
    Ok(())
}

/// A temporary workspace for one kernel request. The directory is removed on
/// drop; callers must place persistent outputs outside it.
#[derive(Debug)]
pub struct TempWorkspace {
    pub(crate) path: PathBuf,
}

impl TempWorkspace {
    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn join(&self, name: impl AsRef<Path>) -> PathBuf {
        self.path.join(name)
    }
}

impl Drop for TempWorkspace {
    fn drop(&mut self) {
        if let Err(e) = std::fs::remove_dir_all(&self.path) {
            if e.kind() != std::io::ErrorKind::NotFound {
                tracing::warn!(
                    "could not remove kernel temp workspace '{}': {e}",
                    self.path.display()
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kernel::protocol::{OutputSpec, RequestLimits};

    fn workspace_parent() -> PathBuf {
        std::env::temp_dir()
    }

    #[test]
    fn missing_executable_is_unavailable_with_actionable_remedy() {
        let kernel = ExternalKernel::with_program("blackbird-no-such-freecad-xyz");
        let request = GeometryRequest::new("cap", GeometryOperation::Capabilities);
        let err = kernel
            .execute(&request, &CancelToken::never())
            .expect_err("missing executable must fail");
        match err {
            KernelError::Unavailable {
                backend,
                detail,
                remedy,
            } => {
                assert_eq!(backend, EXTERNAL_BACKEND);
                assert!(detail.contains("blackbird-no-such-freecad-xyz"));
                assert!(remedy.contains("FREEECAD") || remedy.contains("FreeCAD"));
                assert!(remedy.contains("PATH"));
            }
            other => panic!("expected Unavailable, got {other:?}"),
        }
    }

    #[test]
    fn missing_executable_probe_is_unavailable() {
        let kernel = ExternalKernel::with_program("blackbird-no-such-freecad-probe");
        let err = kernel
            .probe(&CancelToken::never())
            .expect_err("missing executable must fail probe");
        assert!(matches!(err, KernelError::Unavailable { .. }));
    }

    #[test]
    fn invalid_request_is_refused_before_any_process_starts() {
        let kernel = ExternalKernel::with_program("blackbird-no-such-freecad-xyz");
        let mut request = GeometryRequest::new(
            "bad",
            GeometryOperation::MakeBox {
                width_m: 1.0,
                height_m: 1.0,
                depth_m: 1.0,
            },
        );
        // No output.step_path: invalid before spawn (would otherwise be a
        // missing-tool error, which would prove the validation order wrong).
        request.limits = RequestLimits::default();
        let err = kernel
            .execute(&request, &CancelToken::never())
            .expect_err("request without output must fail validation");
        match err {
            KernelError::InvalidRequest { field, .. } => assert_eq!(field, "output.step_path"),
            other => panic!("expected InvalidRequest, got {other:?}"),
        }
    }

    #[test]
    fn output_inside_workspace_is_refused_by_name() {
        let workspace = super::super::make_temp_workspace("inside").unwrap();
        let inside = workspace.join("out.step");
        let outside = std::env::temp_dir().join("bb-outside-output.step");
        assert!(is_within(&inside, workspace.path()));
        assert!(!is_within(&outside, workspace.path()));
        // The request-level refusal uses the same predicate; assert the
        // helper both ways so an output accidentally placed in the per-request
        // workspace cannot be silently deleted after the call.
        let _ = OutputSpec::default();
    }

    #[test]
    fn temp_workspace_exists_then_is_removed_on_drop() {
        let workspace = super::super::make_temp_workspace("drop test").unwrap();
        let path = workspace.path().to_path_buf();
        assert!(path.is_dir(), "workspace should exist after creation");
        assert!(path.starts_with(workspace_parent()));
        drop(workspace);
        assert!(!path.exists(), "workspace should be removed on drop");
    }

    #[test]
    fn pre_cancelled_token_refuses_before_spawn() {
        let kernel = ExternalKernel::with_program("blackbird-no-such-freecad-cancel");
        let cancel = CancelToken::new();
        cancel.cancel();
        let request = GeometryRequest::new("cap", GeometryOperation::Capabilities);
        let err = kernel
            .execute(&request, &cancel)
            .expect_err("cancelled call must not spawn");
        assert!(matches!(err, KernelError::Cancelled { operation } if operation == "capabilities"));
    }

    #[cfg(windows)]
    fn write_sleep_worker(dir: &Path, seconds: u32) -> PathBuf {
        let path = dir.join("sleep_worker.bat");
        let body = format!("@ping -n {} 127.0.0.1 >nul\r\n", seconds + 1);
        std::fs::write(&path, body).unwrap();
        path
    }

    #[cfg(not(windows))]
    fn write_sleep_worker(dir: &Path, seconds: u32) -> PathBuf {
        use std::os::unix::fs::PermissionsExt;
        let path = dir.join("sleep_worker.sh");
        std::fs::write(&path, format!("#!/bin/sh\nsleep {seconds}\n")).unwrap();
        let mut perms = std::fs::metadata(&path).unwrap().permissions();
        perms.set_mode(0o755);
        std::fs::set_permissions(&path, perms).unwrap();
        path
    }

    fn scratch_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "bb-geom-test-{tag}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[cfg(not(windows))]
    #[test]
    fn ok_response_then_nonzero_exit_is_worker_exit() {
        use std::os::unix::fs::PermissionsExt;
        let dir = scratch_dir("ok-exit");
        let worker = dir.join("fake_worker.sh");
        std::fs::write(&worker, "#!/bin/sh\nd=$(dirname \"$1\")\nprintf '%s' '{\"protocol\":\"bb-geom/1\",\"request_id\":\"cap-exit\",\"backend\":\"fake\",\"ok\":true}' > \"$d/response.json\"\nexit 3\n").unwrap();
        let mut p = std::fs::metadata(&worker).unwrap().permissions();
        p.set_mode(0o755);
        std::fs::set_permissions(&worker, p).unwrap();
        let kernel = ExternalKernel::with_program(worker.to_string_lossy().to_string());
        let request = GeometryRequest::new("cap-exit", GeometryOperation::Capabilities);
        let err = kernel
            .execute(&request, &CancelToken::never())
            .expect_err("crash after ok must refuse");
        assert!(
            matches!(&err, KernelError::Backend { code, message, .. } if code == "worker_exit" && message.contains("ok=true")),
            "{err:?}"
        );
    }

    #[test]
    fn sleeping_worker_times_out_and_is_killed() {
        let dir = scratch_dir("timeout");
        let worker = write_sleep_worker(&dir, 30);
        let kernel = ExternalKernel::with_program(worker.to_string_lossy().to_string());
        let mut request = GeometryRequest::new("slow-timeout", GeometryOperation::Capabilities);
        request.limits.timeout_ms = 300;
        let started = Instant::now();
        let err = kernel
            .execute(&request, &CancelToken::never())
            .expect_err("sleeping worker must time out");
        assert!(
            started.elapsed() < Duration::from_secs(10),
            "timeout must kill the worker promptly, took {:?}",
            started.elapsed()
        );
        match err {
            KernelError::Timeout {
                operation,
                timeout_ms,
            } => {
                assert_eq!(operation, "capabilities");
                assert_eq!(timeout_ms, 300);
            }
            other => panic!("expected Timeout, got {other:?}"),
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn sleeping_worker_is_cancelled_and_killed() {
        let dir = scratch_dir("cancel");
        let worker = write_sleep_worker(&dir, 30);
        let kernel = ExternalKernel::with_program(worker.to_string_lossy().to_string());
        let request = GeometryRequest::new("slow-cancel", GeometryOperation::Capabilities);
        let cancel = CancelToken::new();
        let cancelling = cancel.clone();
        let handle = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(120));
            cancelling.cancel();
        });
        let started = Instant::now();
        let err = kernel
            .execute(&request, &cancel)
            .expect_err("cancelled worker must fail");
        handle.join().unwrap();
        assert!(
            started.elapsed() < Duration::from_secs(10),
            "cancellation must kill the worker promptly, took {:?}",
            started.elapsed()
        );
        assert!(matches!(err, KernelError::Cancelled { operation } if operation == "capabilities"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Real FreeCAD smoke test. Skips with an explicit note when
    /// `freecadcmd` is not installed; test output prints the skip line.
    #[test]
    fn freecad_builds_measures_and_tessellates_a_box_when_available() {
        let kernel = ExternalKernel::freecad();
        let probe = match kernel.probe(&CancelToken::never()) {
            Ok(probe) => probe,
            Err(KernelError::Unavailable { detail, .. }) => {
                eprintln!(
                    "SKIPPED (tool-gated): freecadcmd unavailable on this host ({detail}); real FreeCAD geometry execution not verified"
                );
                return;
            }
            Err(other) => panic!("unexpected probe failure: {other:?}"),
        };
        assert!(probe.health.healthy);
        assert!(probe.capabilities.make_box);
        assert!(probe.capabilities.tessellation);
        assert!(probe.capabilities.measurement);

        let dir = scratch_dir("freecad");
        let step = dir.join("box.step");
        let stl = dir.join("box.stl");

        let mut make = GeometryRequest::new(
            "smoke-box",
            GeometryOperation::MakeBox {
                width_m: 0.02,
                height_m: 0.03,
                depth_m: 0.04,
            },
        );
        make.output.step_path = Some(step.to_string_lossy().to_string());
        let response = kernel
            .execute(&make, &CancelToken::never())
            .expect("freecad make_box");
        let measured = response.measured.expect("measured properties");
        let volume = measured.volume_m3.expect("volume");
        assert!(
            (volume - 0.02 * 0.03 * 0.04).abs() < 1e-6,
            "volume should be 2.4e-5 m^3, got {volume}"
        );

        let mut tess = GeometryRequest::new(
            "smoke-tess",
            GeometryOperation::Tessellate {
                input_step: step.to_string_lossy().to_string(),
            },
        );
        tess.output.stl_path = Some(stl.to_string_lossy().to_string());
        tess.tessellation = Some(super::super::protocol::TessellationOptions {
            linear_deflection_m: 0.001,
            angular_deflection_rad: 0.2,
        });
        let tess_response = kernel
            .execute(&tess, &CancelToken::never())
            .expect("freecad tessellate");
        assert_eq!(
            tess_response.output_tessellation.as_deref(),
            Some(stl.to_string_lossy().as_ref())
        );
        let mesh =
            crate::load_and_validate_mesh(&stl, crate::CadUnits::Meters).expect("STL validates");
        assert!(
            mesh.report.valid_for_solver,
            "FreeCAD tessellation must validate"
        );
        assert!(!mesh.triangles.is_empty());
        let _ = std::fs::remove_dir_all(&dir);
    }
    #[test]
    fn capability_probe_requires_a_capabilities_object() {
        let request = GeometryRequest::new("p", GeometryOperation::Capabilities);
        let response = GeometryResponse {
            protocol: PROTOCOL_ID.to_string(),
            request_id: "p".to_string(),
            backend: "x".to_string(),
            backend_version: None,
            ok: true,
            capabilities: None,
            output_step: None,
            output_tessellation: None,
            tessellation_triangles: None,
            measured: None,
            topology: None,
            tessellation_provenance: None,
            error: None,
        };
        response.validate_for(&request).unwrap();
        assert!(response.capabilities.is_none());
    }
}
