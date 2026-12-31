// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Hardened external SU2 subprocess adapter (Phase 4 of the 60–65% roadmap).
//!
//! SU2 is GPL-licensed and is NEVER linked, vendored, or copied into Blackbird:
//! this module only validates configs, emits case files (reusing
//! `crate::export::export_su2_case_with_temperature`), runs `SU2_CFD` as a
//! managed subprocess via `blackbird_core::job_runner`, and parses residual CSV
//! histories with structured failure diagnostics.

use std::path::Path;

use blackbird_core::cancel::CancelToken;
use blackbird_core::job_runner::{run_subprocess_managed, JobOutcome};
use serde::{Deserialize, Serialize};

use crate::comm::ClusterError;

/// One parsed row from SU2's `history.csv`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Su2ResidualRow {
    pub inner_iter: usize,
    pub rms_rho: f64,
    pub cl: Option<f64>,
    pub cd: Option<f64>,
}

/// Summary of an SU2 residual history file.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Su2HistorySummary {
    pub rows: Vec<Su2ResidualRow>,
    pub initial_rms_rho: f64,
    pub final_rms_rho: f64,
    pub converged: bool,
}

/// Parses an SU2 `history.csv` (comma-separated, quoted or unquoted header)
/// and determines convergence against `target_rms_rho` (log10 or linear positive).
pub fn parse_su2_history_csv(
    csv_text: &str,
    target_rms_rho: f64,
) -> Result<Su2HistorySummary, ClusterError> {
    if !target_rms_rho.is_finite() || target_rms_rho <= 0.0 {
        return Err(ClusterError::BadSu2Input {
            field: "target_rms_rho",
            value: target_rms_rho,
        });
    }
    let mut lines = csv_text.lines().filter(|l| !l.trim().is_empty());
    let header_line = lines.next().ok_or(ClusterError::EmptySu2CaseName)?;
    let headers: Vec<String> = header_line
        .split(',')
        .map(|h| h.trim().trim_matches('"').to_ascii_lowercase())
        .collect();
    let idx_iter = headers
        .iter()
        .position(|h| h.contains("iter"))
        .ok_or(ClusterError::BadSu2Input {
            field: "history.csv:iter_col",
            value: -1.0,
        })?;
    let idx_rho = headers
        .iter()
        .position(|h| h.contains("rms[rho]") || h.contains("rms_rho"))
        .ok_or(ClusterError::BadSu2Input {
            field: "history.csv:rms_rho_col",
            value: -1.0,
        })?;
    let idx_cl = headers.iter().position(|h| h == "cl" || h.contains("\"cl\""));
    let idx_cd = headers.iter().position(|h| h == "cd" || h.contains("\"cd\""));

    let mut rows = Vec::new();
    for line in lines {
        let cols: Vec<&str> = line.split(',').map(|c| c.trim().trim_matches('"')).collect();
        if cols.len() <= idx_iter.max(idx_rho) {
            return Err(ClusterError::BadSu2Input {
                field: "history.csv:short_row",
                value: cols.len() as f64,
            });
        }
        let inner_iter = cols[idx_iter].parse::<f64>().map_err(|_| ClusterError::BadSu2Input {
            field: "history.csv:iter",
            value: f64::NAN,
        })? as usize;
        let rms_rho = cols[idx_rho].parse::<f64>().map_err(|_| ClusterError::BadSu2Input {
            field: "history.csv:rms_rho",
            value: f64::NAN,
        })?;
        if !rms_rho.is_finite() {
            return Err(ClusterError::BadSu2Input {
                field: "history.csv:rms_rho",
                value: rms_rho,
            });
        }
        let cl = idx_cl.and_then(|i| cols.get(i)).and_then(|s| s.parse::<f64>().ok());
        let cd = idx_cd.and_then(|i| cols.get(i)).and_then(|s| s.parse::<f64>().ok());
        rows.push(Su2ResidualRow {
            inner_iter,
            rms_rho,
            cl,
            cd,
        });
    }
    if rows.is_empty() {
        return Err(ClusterError::BadSu2Input {
            field: "history.csv:empty_data",
            value: 0.0,
        });
    }
    let initial_rms_rho = rows[0].rms_rho;
    let final_rms_rho = rows[rows.len() - 1].rms_rho;
    // SU2 writes log10(rms[Rho]) in history.csv (negative values like -6.5).
    let target_log = target_rms_rho.log10();
    let converged = if final_rms_rho < 0.0 {
        final_rms_rho <= target_log
    } else {
        final_rms_rho <= target_rms_rho
    };
    Ok(Su2HistorySummary {
        rows,
        initial_rms_rho,
        final_rms_rho,
        converged,
    })
}

/// Executes an external `SU2_CFD` binary as a managed subprocess with timeout
/// and process-tree cancellation. Fails loudly if `su2_bin` fails or times out.
pub fn run_su2_managed(
    job_id: &str,
    su2_bin: &Path,
    cfg_path: &Path,
    workdir: &Path,
    cancel: &CancelToken,
    timeout: Option<std::time::Duration>,
) -> Result<JobOutcome, ClusterError> {
    let args = vec![cfg_path.display().to_string()];
    run_subprocess_managed(job_id, su2_bin, &args, workdir, cancel, timeout)
        .map_err(|_| ClusterError::ChannelClosed)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn su2_history_parser_detects_convergence_and_rejects_bad_rows() {
        let csv = "\"Inner_Iter\",\"rms[Rho]\",\"CL\",\"CD\"\n\
                   0,-1.2,0.10,0.025\n\
                   100,-4.5,0.42,0.0085\n\
                   200,-6.8,0.43,0.0081\n";
        let sum = parse_su2_history_csv(csv, 1e-6).expect("valid SU2 history");
        assert_eq!(sum.rows.len(), 3);
        assert!(sum.converged);
        assert!((sum.rows[2].cd.unwrap() - 0.0081).abs() < 1e-12);

        let unconverged = parse_su2_history_csv(csv, 1e-9).unwrap();
        assert!(!unconverged.converged);

        assert!(parse_su2_history_csv("\"Inner_Iter\",\"rms[Rho]\"\n0,nan\n", 1e-6).is_err());
    }
}
