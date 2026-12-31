// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Hardened external OpenFOAM (`simpleFoam`) subprocess adapter (Phase 4).
//!
//! OpenFOAM is GPL-licensed and is NEVER linked, vendored, or copied into
//! Blackbird: this module writes validated case dictionaries (`controlDict`,
//! `fvSchemes`) and parses solver log residuals with structured failure checks.

use std::path::Path;

use blackbird_core::cancel::CancelToken;
use blackbird_core::job_runner::{run_subprocess_managed, JobOutcome};
use serde::{Deserialize, Serialize};

use crate::comm::ClusterError;

/// Validated minimal OpenFOAM steady incompressible case parameters.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OpenFoamCaseSpec {
    pub case_name: String,
    pub end_time: f64,
    pub delta_t: f64,
    pub write_interval: usize,
    pub residual_tol: f64,
}

impl OpenFoamCaseSpec {
    pub fn validate(&self) -> Result<(), ClusterError> {
        if self.case_name.trim().is_empty() {
            return Err(ClusterError::EmptySu2CaseName);
        }
        for (field, v) in [
            ("end_time", self.end_time),
            ("delta_t", self.delta_t),
            ("residual_tol", self.residual_tol),
        ] {
            if !v.is_finite() || v <= 0.0 {
                return Err(ClusterError::BadSu2Input { field, value: v });
            }
        }
        if self.write_interval == 0 {
            return Err(ClusterError::BadSu2Input {
                field: "write_interval",
                value: 0.0,
            });
        }
        Ok(())
    }
}

/// Writes `system/controlDict`, `system/fvSchemes`, `constant/transportProperties`,
/// `0/U`, and `0/p` inside `case_dir` for a validated laminar/RANS setup.
pub fn write_openfoam_case_dicts(
    case_dir: &Path,
    spec: &OpenFoamCaseSpec,
) -> Result<(), ClusterError> {
    spec.validate()?;
    let sys = case_dir.join("system");
    let constant = case_dir.join("constant");
    let zero = case_dir.join("0");
    std::fs::create_dir_all(&sys).map_err(|_| ClusterError::ChannelClosed)?;
    std::fs::create_dir_all(&constant).map_err(|_| ClusterError::ChannelClosed)?;
    std::fs::create_dir_all(&zero).map_err(|_| ClusterError::ChannelClosed)?;
    let control = format!(
        "FoamFile\n{{\n    version 2.0;\n    format ascii;\n    class dictionary;\n    object controlDict;\n}}\n\
         application simpleFoam;\nstartFrom startTime;\nstartTime 0;\nstopAt endTime;\n\
         endTime {};\ndeltaT {};\nwriteControl timeStep;\nwriteInterval {};\n",
        spec.end_time, spec.delta_t, spec.write_interval
    );
    let schemes = "FoamFile\n{\n    version 2.0;\n    format ascii;\n    class dictionary;\n    object fvSchemes;\n}\n\
         ddtSchemes { default steadyState; }\n\
         gradSchemes { default Gauss linear; }\n\
         divSchemes { default none; div(phi,U) bounded Gauss linearUpwind grad(U); }\n\
         laplacianSchemes { default Gauss linear corrected; }\n";
    let transport = "FoamFile\n{\n    version 2.0;\n    format ascii;\n    class dictionary;\n    object transportProperties;\n}\n\
         transportModel Newtonian;\nnu [0 2 -1 0 0 0 0] 1.5e-5;\n";
    let u_field = "FoamFile\n{\n    version 2.0;\n    format ascii;\n    class volVectorField;\n    object U;\n}\n\
         dimensions [0 1 -1 0 0 0 0];\ninternalField uniform (0 0 0);\nboundaryField {}\n";
    let p_field = "FoamFile\n{\n    version 2.0;\n    format ascii;\n    class volScalarField;\n    object p;\n}\n\
         dimensions [0 2 -2 0 0 0 0];\ninternalField uniform 0;\nboundaryField {}\n";
    std::fs::write(sys.join("controlDict"), control).map_err(|_| ClusterError::ChannelClosed)?;
    std::fs::write(sys.join("fvSchemes"), schemes).map_err(|_| ClusterError::ChannelClosed)?;
    std::fs::write(constant.join("transportProperties"), transport)
        .map_err(|_| ClusterError::ChannelClosed)?;
    std::fs::write(zero.join("U"), u_field).map_err(|_| ClusterError::ChannelClosed)?;
    std::fs::write(zero.join("p"), p_field).map_err(|_| ClusterError::ChannelClosed)?;
    Ok(())
}

/// Executes an external OpenFOAM solver binary (`simpleFoam`) as a managed
/// subprocess with timeout and process-tree cancellation.
pub fn run_openfoam_managed(
    job_id: &str,
    foam_bin: &Path,
    case_dir: &Path,
    cancel: &CancelToken,
    timeout: Option<std::time::Duration>,
) -> Result<JobOutcome, ClusterError> {
    let args = vec!["-case".into(), case_dir.display().to_string()];
    run_subprocess_managed(job_id, foam_bin, &args, case_dir, cancel, timeout)
        .map_err(|_| ClusterError::ChannelClosed)
}

/// One parsed residual entry from a `simpleFoam` log line.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FoamResidual {
    pub field: String,
    pub initial: f64,
    pub final_res: f64,
}

/// Parses `Solving for <field>, Initial residual = ..., Final residual = ...`
/// lines from OpenFOAM logs and reports whether all latest fields meet `tol`.
pub fn parse_openfoam_log_residuals(
    log_text: &str,
    tol: f64,
) -> Result<(Vec<FoamResidual>, bool), ClusterError> {
    if !tol.is_finite() || tol <= 0.0 {
        return Err(ClusterError::BadSu2Input {
            field: "residual_tol",
            value: tol,
        });
    }
    let mut entries = Vec::new();
    for line in log_text.lines() {
        let t = line.trim();
        if !t.contains("Solving for ") {
            continue;
        }
        let after = match t.split("Solving for ").nth(1) {
            Some(s) => s,
            None => continue,
        };
        let parts: Vec<&str> = after.split(',').collect();
        if parts.len() < 3 {
            continue;
        }
        let field = parts[0].trim().to_string();
        let initial = parts[1]
            .split('=')
            .nth(1)
            .and_then(|v| v.trim().parse::<f64>().ok())
            .ok_or(ClusterError::BadSu2Input {
                field: "openfoam_log:initial",
                value: f64::NAN,
            })?;
        let final_res = parts[2]
            .split('=')
            .nth(1)
            .and_then(|v| v.trim().parse::<f64>().ok())
            .ok_or(ClusterError::BadSu2Input {
                field: "openfoam_log:final",
                value: f64::NAN,
            })?;
        entries.push(FoamResidual {
            field,
            initial,
            final_res,
        });
    }
    if entries.is_empty() {
        return Err(ClusterError::BadSu2Input {
            field: "openfoam_log:empty",
            value: 0.0,
        });
    }
    let converged = entries.iter().all(|e| e.final_res.is_finite() && e.final_res <= tol);
    Ok((entries, converged))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn openfoam_dict_and_log_parser_round_trip() {
        let spec = OpenFoamCaseSpec {
            case_name: "cavity".into(),
            end_time: 100.0,
            delta_t: 1.0,
            write_interval: 20,
            residual_tol: 1e-4,
        };
        let dir = std::env::temp_dir().join("bb_of_adapter_test");
        let _ = std::fs::remove_dir_all(&dir);
        write_openfoam_case_dicts(&dir, &spec).expect("write dicts");
        assert!(dir.join("system/controlDict").is_file());
        assert!(dir.join("system/fvSchemes").is_file());
        assert!(dir.join("constant/transportProperties").is_file());
        assert!(dir.join("0/U").is_file());
        assert!(dir.join("0/p").is_file());
        let _ = std::fs::remove_dir_all(&dir);

        let log = "\
smoothSolver:  Solving for Ux, Initial residual = 0.012, Final residual = 5.1e-5, No Iterations 4
smoothSolver:  Solving for Uy, Initial residual = 0.008, Final residual = 3.2e-5, No Iterations 3
GAMG:  Solving for p, Initial residual = 0.045, Final residual = 8.9e-5, No Iterations 6
";
        let (rows, ok) = parse_openfoam_log_residuals(log, 1e-4).expect("parse log");
        assert_eq!(rows.len(), 3);
        assert!(ok);
        let (_, tight_ok) = parse_openfoam_log_residuals(log, 1e-5).unwrap();
        assert!(!tight_ok);
    }

    #[test]
    fn openfoam_managed_runner_handles_mock_success_and_crash_log_preservation() {
        use blackbird_core::job_runner::{JobState, JobWorkspace};
        let ws = JobWorkspace::create("of-mock").unwrap();
        let cancel = CancelToken::never();
        #[cfg(windows)]
        let (ok_bin, ok_args): (&Path, Vec<String>) = (
            Path::new("cmd"),
            vec![
                "/C".into(),
                "echo smoothSolver:  Solving for Ux, Initial residual = 0.01, Final residual = 1e-5, No Iterations 3".into(),
            ],
        );
        #[cfg(unix)]
        let (ok_bin, ok_args): (&Path, Vec<String>) = (
            Path::new("echo"),
            vec!["smoothSolver:  Solving for Ux, Initial residual = 0.01, Final residual = 1e-5, No Iterations 3".into()],
        );
        let ok = blackbird_core::job_runner::run_subprocess_managed(
            "of-ok",
            ok_bin,
            &ok_args,
            &ws.path,
            &cancel,
            Some(std::time::Duration::from_secs(5)),
        )
        .expect("mock OpenFOAM success");
        assert_eq!(ok.state, JobState::Completed);
        assert!(!ok.workdir_preserved);
        let stdout = String::from_utf8_lossy(&ok.stdout);
        let (rows, converged) = parse_openfoam_log_residuals(&stdout, 1e-4).expect("parse mock");
        assert_eq!(rows.len(), 1);
        assert!(converged);

        #[cfg(windows)]
        let (fail_bin, fail_args): (&Path, Vec<String>) =
            (Path::new("cmd"), vec!["/C".into(), "exit 2".into()]);
        #[cfg(unix)]
        let (fail_bin, fail_args): (&Path, Vec<String>) = (Path::new("false"), vec![]);
        let fail = blackbird_core::job_runner::run_subprocess_managed(
            "of-fail",
            fail_bin,
            &fail_args,
            &ws.path,
            &cancel,
            Some(std::time::Duration::from_secs(5)),
        )
        .expect("mock OpenFOAM crash outcome");
        assert_eq!(fail.state, JobState::Failed);
        assert!(fail.workdir_preserved);
    }
}
