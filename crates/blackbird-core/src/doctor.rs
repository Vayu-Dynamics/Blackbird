// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Cross-platform external CAD/CAE tool discovery shared by `blackbird doctor`
//! (CLI) and the GUI Launcher External Tools Doctor strip.

use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

/// Structured status for one external engineering executable/environment.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ToolCheck {
    pub name: &'static str,
    pub available: bool,
    pub path: Option<String>,
    pub install_hint: &'static str,
}

fn find_on_path(candidates: &[&str]) -> Option<PathBuf> {
    let path_var = std::env::var_os("PATH")?;
    for dir in std::env::split_paths(&path_var) {
        for &bin in candidates {
            let p = dir.join(bin);
            if p.is_file() {
                return Some(p);
            }
            #[cfg(windows)]
            {
                for ext in ["exe", "cmd", "bat"] {
                    let pe = dir.join(format!("{bin}.{ext}"));
                    if pe.is_file() {
                        return Some(pe);
                    }
                }
            }
        }
    }
    None
}

fn find_first_existing(paths: &[&str]) -> Option<PathBuf> {
    paths.iter().map(Path::new).find(|p| p.is_file()).map(Path::to_path_buf)
}

/// Probes external CAD/CAE binaries (`Gmsh`, `CalculiX`, `SU2_CFD`, `OpenFOAM`)
/// without spawning any slow subprocesses. Callers that also want OCCT/FreeCAD
/// Python module probing can pass the discovered kernel path via
/// [`probe_external_tools_with_kernel`].
pub fn probe_external_tools_with_kernel(kernel_path: Option<String>) -> Vec<ToolCheck> {
    let gmsh = find_on_path(&["gmsh"]).or_else(|| {
        find_first_existing(&[
            ".tools/venv/Scripts/gmsh.exe",
            ".tools/venv/bin/gmsh",
        ])
    });
    let ccx = find_on_path(&["ccx", "ccx_static"]).or_else(|| {
        find_first_existing(&[
            ".tools/calculix/ccx.exe",
            ".tools/calculix/ccx.cmd",
            ".tools/calculix/ccx",
        ])
    });
    let su2 = find_on_path(&["SU2_CFD", "su2_cfd"]);
    let openfoam = find_on_path(&["simpleFoam", "pimpleFoam"]);
    let ocp_available = kernel_path.is_some();

    vec![
        ToolCheck {
            name: "OCCT/FreeCAD",
            available: ocp_available,
            path: kernel_path,
            install_hint: "scripts/setup-external-tools.ps1 (or .sh)",
        },
        ToolCheck {
            name: "Gmsh",
            available: gmsh.is_some(),
            path: gmsh.map(|p| p.display().to_string()),
            install_hint: "install Gmsh >= 4.12",
        },
        ToolCheck {
            name: "CalculiX",
            available: ccx.is_some(),
            path: ccx.map(|p| p.display().to_string()),
            install_hint: "install ccx >= 2.21",
        },
        ToolCheck {
            name: "SU2_CFD",
            available: su2.is_some(),
            path: su2.map(|p| p.display().to_string()),
            install_hint: "Linux/WSL2 external oracle",
        },
        ToolCheck {
            name: "OpenFOAM",
            available: openfoam.is_some(),
            path: openfoam.map(|p| p.display().to_string()),
            install_hint: "Linux/WSL2 external oracle",
        },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn probe_reports_five_tools_and_reflects_kernel_path() {
        let off = probe_external_tools_with_kernel(None);
        assert_eq!(off.len(), 5);
        assert!(!off[0].available);
        let on = probe_external_tools_with_kernel(Some("/usr/bin/python3".to_string()));
        assert!(on[0].available);
        assert_eq!(on[0].path.as_deref(), Some("/usr/bin/python3"));
    }
}
