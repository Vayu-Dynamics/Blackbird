// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! `blackbird doctor`: cross-platform health check for external CAD/CAE tools,
//! hardware tier, and GPU adapter availability.
//!
//! Plain `doctor` is informational and exits 0. `doctor --for <profile>`
//! gates: when the requested profile is not ready it still prints the full
//! report on stdout, then fails with `doctor_not_ready` (exit 4, external
//! tool unavailable) naming what is missing, so scripts and onboarding can
//! stop before a solve discovers the gap by failing.

use anyhow::Result;
use blackbird_core::doctor::{probe_external_tools_with_kernel, ToolCheck};
use blackbird_gpu::probe_gpu;
use clap::ValueEnum;
use serde::Serialize;

use crate::cli_contract::CliError;

/// A workflow whose external requirements `doctor --for` can gate on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum DoctorProfile {
    /// CPU aerodynamics (panel/VLM scenes): no external tools required.
    Aero,
    /// L-bracket FEA: exact CAD kernel + Gmsh meshing. CalculiX is the
    /// independent cross-check oracle only, so it is reported but not gated.
    Bracket,
    /// GPU LBM: a suitable wgpu adapter.
    GpuLbm,
}

impl DoctorProfile {
    pub fn name(self) -> &'static str {
        match self {
            DoctorProfile::Aero => "aero",
            DoctorProfile::Bracket => "bracket",
            DoctorProfile::GpuLbm => "gpu-lbm",
        }
    }

    /// External tools this profile cannot run without.
    fn required_tools(self) -> &'static [&'static str] {
        match self {
            DoctorProfile::Aero | DoctorProfile::GpuLbm => &[],
            DoctorProfile::Bracket => &["OCCT/FreeCAD", "Gmsh"],
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
struct Readiness {
    profile: &'static str,
    ready: bool,
    missing: Vec<String>,
}

fn readiness(profile: DoctorProfile, tools: &[ToolCheck], gpu_available: bool) -> Readiness {
    let mut missing: Vec<String> = profile
        .required_tools()
        .iter()
        .filter(|name| !tools.iter().any(|t| t.name == **name && t.available))
        .map(|name| (*name).to_string())
        .collect();
    if profile == DoctorProfile::GpuLbm && !gpu_available {
        missing.push("GPU (wgpu non-CPU adapter)".to_string());
    }
    Readiness {
        profile: profile.name(),
        ready: missing.is_empty(),
        missing,
    }
}

#[derive(Debug, Serialize)]
struct DoctorReport {
    tools: Vec<ToolCheck>,
    gpu_adapter: Option<String>,
    hardware_tier: Option<String>,
    ok_core: bool,
    readiness: Vec<Readiness>,
}

pub fn cmd_doctor(json_output: bool, gate: Option<DoctorProfile>) -> Result<()> {
    let kernel_path = blackbird_cad::kernel::discover_external_kernel()
        .map(|k| k.config().program.clone());
    let tools = probe_external_tools_with_kernel(kernel_path);
    let gpu = probe_gpu();
    let gpu_adapter = gpu.as_ref().ok().map(|g| g.name.clone());
    let hardware_tier = gpu.as_ref().ok().map(|g| format!("{:?}", g.chosen_tier));
    let ok_core = tools
        .iter()
        .filter(|t| matches!(t.name, "OCCT/FreeCAD" | "Gmsh" | "CalculiX"))
        .all(|t| t.available);
    let readiness: Vec<Readiness> = [
        DoctorProfile::Aero,
        DoctorProfile::Bracket,
        DoctorProfile::GpuLbm,
    ]
    .into_iter()
    .map(|p| {
        readiness(
            p,
            &tools,
            // A CPU-fallback "adapter" is not a GPU: gpu-lbm must not
            // read READY on a machine with no wgpu device.
            gpu.as_ref()
                .map(|g| g.chosen_tier != blackbird_core::governor::HardwareTier::CpuFallback)
                .unwrap_or(false),
        )
    })
    .collect();
    let report = DoctorReport {
        tools,
        gpu_adapter,
        hardware_tier,
        ok_core,
        readiness,
    };
    if json_output {
        println!("{}", serde_json::to_string_pretty(&report)?);
    } else {
        println!("Blackbird External Tools & Hardware Doctor");
        println!("------------------------------------------");
        for t in &report.tools {
            if t.available {
                let loc = t.path.as_deref().unwrap_or("(found)");
                println!("  [OK]      {:14} {loc}", t.name);
            } else {
                println!("  [MISSING] {:14} hint: {}", t.name, t.install_hint);
            }
        }
        match &report.gpu_adapter {
            Some(name) => println!("  [OK]      {:14} {name}", "GPU (wgpu)"),
            None => println!("  [MISSING] {:14} no suitable wgpu adapter", "GPU (wgpu)"),
        }
        if let Some(tier) = &report.hardware_tier {
            println!("  Hardware tier: {tier}");
        }
        for r in &report.readiness {
            if r.ready {
                println!("  READY     for: {}", r.profile);
            } else {
                println!(
                    "  NOT READY for: {} (missing: {})",
                    r.profile,
                    r.missing.join(", ")
                );
            }
        }
        println!("  Gate a workflow with: blackbird doctor --for <aero|bracket|gpu-lbm>");
    }
    if let Some(profile) = gate {
        let verdict = report
            .readiness
            .iter()
            .find(|r| r.profile == profile.name())
            .expect("every profile has a readiness verdict");
        if !verdict.ready {
            return Err(CliError::external(
                "doctor_not_ready",
                format!(
                    "doctor_not_ready: not ready for {} (missing: {}); \
                     install the missing tool(s) above, then re-run \
                     `blackbird doctor --for {}`",
                    profile.name(),
                    verdict.missing.join(", "),
                    profile.name()
                ),
            )
            .into());
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tool(name: &'static str, available: bool) -> ToolCheck {
        ToolCheck {
            name,
            available,
            path: available.then(|| format!("/usr/bin/{name}")),
            install_hint: "hint",
        }
    }

    #[test]
    fn aero_needs_no_external_tools() {
        let r = readiness(DoctorProfile::Aero, &[], false);
        assert!(r.ready);
        assert!(r.missing.is_empty());
    }

    #[test]
    fn bracket_gates_on_kernel_and_gmsh_not_calculix() {
        let tools = vec![
            tool("OCCT/FreeCAD", true),
            tool("Gmsh", false),
            tool("CalculiX", false),
        ];
        let r = readiness(DoctorProfile::Bracket, &tools, false);
        assert!(!r.ready);
        assert_eq!(r.missing, vec!["Gmsh".to_string()]);

        let tools = vec![
            tool("OCCT/FreeCAD", true),
            tool("Gmsh", true),
            tool("CalculiX", false),
        ];
        assert!(readiness(DoctorProfile::Bracket, &tools, false).ready);
    }

    #[test]
    fn gpu_lbm_gates_on_adapter() {
        assert!(!readiness(DoctorProfile::GpuLbm, &[], false).ready);
        assert_eq!(
            readiness(DoctorProfile::GpuLbm, &[], false).missing,
            vec!["GPU (wgpu non-CPU adapter)".to_string()]
        );
        assert!(readiness(DoctorProfile::GpuLbm, &[], true).ready);
    }
}
