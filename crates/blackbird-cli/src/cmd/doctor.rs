// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! `blackbird doctor`: cross-platform health check for external CAD/CAE tools,
//! hardware tier, and GPU adapter availability.

use anyhow::Result;
use blackbird_core::doctor::{probe_external_tools_with_kernel, ToolCheck};
use blackbird_gpu::probe_gpu;
use serde::Serialize;

#[derive(Debug, Serialize)]
struct DoctorReport {
    tools: Vec<ToolCheck>,
    gpu_adapter: Option<String>,
    hardware_tier: Option<String>,
    ok_core: bool,
}

pub fn cmd_doctor(json_output: bool) -> Result<()> {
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
    let report = DoctorReport {
        tools,
        gpu_adapter,
        hardware_tier,
        ok_core,
    };
    if json_output {
        println!("{}", serde_json::to_string_pretty(&report)?);
        return Ok(());
    }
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
    Ok(())
}
