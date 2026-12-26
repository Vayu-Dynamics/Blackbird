// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Kernel error type. Every refusal names the backend, operation or field so
//! a missing tool or unsupported capability is actionable.

use thiserror::Error;

#[derive(Debug, Error, Clone, PartialEq, Eq)]
pub enum KernelError {
    #[error("geometry backend '{backend}' is unavailable: {detail}. remedy: {remedy}")]
    Unavailable {
        backend: String,
        detail: String,
        remedy: String,
    },
    #[error("operation '{operation}' is not supported by geometry backend '{backend}': {detail}")]
    Unsupported {
        backend: String,
        operation: String,
        detail: String,
    },
    #[error("geometry operation '{operation}' timed out after {timeout_ms} ms")]
    Timeout { operation: String, timeout_ms: u64 },
    #[error("geometry operation '{operation}' was cancelled")]
    Cancelled { operation: String },
    #[error("invalid geometry output: {0}")]
    InvalidOutput(String),
    #[error("geometry protocol error: {0}")]
    Protocol(String),
    #[error("geometry backend I/O error: {0}")]
    Io(String),
    #[error("invalid geometry request field '{field}': {message}")]
    InvalidRequest { field: String, message: String },
    #[error("geometry backend error [{code}]: {message}")]
    Backend {
        code: String,
        message: String,
        field: Option<String>,
    },
}
