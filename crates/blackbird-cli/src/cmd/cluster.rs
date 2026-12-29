// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! `blackbird cluster` handler extracted from `main.rs`.

use anyhow::Result;

use crate::{ClusterCommands, ExtFlags, MAX_CLI_CLUSTER_RANKS, read_input};

pub fn run(action: ClusterCommands, ext_flags: &ExtFlags) -> Result<()> {
    // --profile/--ext/--ext-dir only select the extension host a
    // command boots; `cluster inventory|partition` never boots one —
    // it probes GPUs and splits slabs through core models — so each
    // would be silently dropped (`--ext banana` ran core-only, an
    // invalid --profile was never validated, a missing --ext-dir
    // never checked). Refuse by name before the partition caps,
    // mirroring opt. A launcher-derived profile is not an explicit
    // --profile and is exempt, matching opt.
    if ext_flags.profile_explicit || !ext_flags.ext.is_empty() || !ext_flags.dirs.is_empty() {
        let mut named: Vec<String> = Vec::new();
        if ext_flags.profile_explicit {
            named.push(format!(
                "--profile ({})",
                ext_flags.profile.as_deref().unwrap_or("")
            ));
        }
        if !ext_flags.ext.is_empty() {
            named.push(format!("--ext ({})", ext_flags.ext.join(", ")));
        }
        if !ext_flags.dirs.is_empty() {
            let dirs = ext_flags
                .dirs
                .iter()
                .map(|d| d.display().to_string())
                .collect::<Vec<_>>()
                .join(", ");
            named.push(format!("--ext-dir ({dirs})"));
        }
        anyhow::bail!(
            "{} cannot be used with cluster: cluster never boots an extension host, so \
             the selection would be silently dropped; extension gates run under \
             `verify --ext <ids>` (drop the flag(s) for a core-only cluster run)",
            named.join(", ")
        );
    }
    match action {
        ClusterCommands::Inventory => {
            let inv = blackbird_cluster::probe_multi_gpu_inventory();
            println!("{}", serde_json::to_string_pretty(&inv)?);
            Ok(())
        }
        ClusterCommands::MpiProbe => {
            let report = blackbird_cluster::probe_mpi_runtime();
            println!("{}", serde_json::to_string_pretty(&report)?);
            Ok(())
        }
        ClusterCommands::Partition { nx, ny, nz, ranks } => {
            for (flag, value) in [("--nx", nx), ("--ny", ny), ("--nz", nz), ("--ranks", ranks)] {
                anyhow::ensure!(value >= 1, "{flag} must be at least 1, got {value}");
            }
            anyhow::ensure!(
                ranks <= nx,
                "--ranks {ranks} exceeds --nx {nx}: every slab must own at least one x-plane"
            );
            anyhow::ensure!(
                ranks <= MAX_CLI_CLUSTER_RANKS,
                "--ranks {ranks} exceeds the {MAX_CLI_CLUSTER_RANKS} rank \
                 budget (one output row per rank): reduce --ranks"
            );
            let slabs = blackbird_cluster::partition_lbm_slabs(nx, ny, nz, ranks);
            println!("{}", serde_json::to_string_pretty(&slabs)?);
            Ok(())
        }
        ClusterCommands::Su2Check {
            config_file,
            history,
            target_rms_rho,
        } => {
            let text = read_input(&config_file, "SU2 config")?;
            anyhow::ensure!(!text.trim().is_empty(), "SU2 config is empty");
            let parsed_history = if let Some(hist_path) = history {
                let htext = read_input(&hist_path, "SU2 history CSV")?;
                Some(blackbird_cluster::su2_adapter::parse_su2_history_csv(
                    &htext,
                    target_rms_rho,
                )?)
            } else {
                None
            };
            println!(
                "{}",
                serde_json::to_string_pretty(&serde_json::json!({
                    "config_file": config_file,
                    "config_bytes": text.len(),
                    "history": parsed_history,
                }))?
            );
            Ok(())
        }
        ClusterCommands::OpenfoamCheck {
            case_dir,
            log,
            residual_tol,
        } => {
            let control_dict = case_dir.join("system/controlDict");
            let fv_schemes = case_dir.join("system/fvSchemes");
            let has_control = control_dict.is_file();
            let has_schemes = fv_schemes.is_file();
            anyhow::ensure!(
                has_control && has_schemes,
                "OpenFOAM case '{}' missing system/controlDict ({has_control}) or system/fvSchemes ({has_schemes})",
                case_dir.display()
            );
            let parsed_log = if let Some(log_path) = log {
                let ltext = read_input(&log_path, "OpenFOAM log")?;
                let (entries, converged) =
                    blackbird_cluster::openfoam_adapter::parse_openfoam_log_residuals(
                        &ltext,
                        residual_tol,
                    )?;
                Some(serde_json::json!({ "entries": entries, "converged": converged }))
            } else {
                None
            };
            println!(
                "{}",
                serde_json::to_string_pretty(&serde_json::json!({
                    "case_dir": case_dir,
                    "control_dict": has_control,
                    "fv_schemes": has_schemes,
                    "log": parsed_log,
                }))?
            );
            Ok(())
        }
    }
}
