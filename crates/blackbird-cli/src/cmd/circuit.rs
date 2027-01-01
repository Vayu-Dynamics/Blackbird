// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! `blackbird circuit` (`dc`, `transient`, `ac`) handler.

use std::path::Path;

use anyhow::{Context, Result};

use crate::{CircuitCommands, read_input};

fn mna_labels(circuit: &blackbird_circuit::Circuit, len: usize) -> Vec<String> {
    let v_count = circuit.n_nodes.saturating_sub(1);
    let mut labels = Vec::with_capacity(len);
    for node in 1..=v_count {
        labels.push(format!("V({node})"));
    }
    let mut branch_idx = 0usize;
    for el in &circuit.elements {
        if matches!(
            el,
            blackbird_circuit::Element::VoltageSource { .. }
                | blackbird_circuit::Element::Inductor { .. }
                | blackbird_circuit::Element::OpAmp { .. }
        ) && labels.len() < len
        {
            labels.push(format!("I(branch_{branch_idx})"));
            branch_idx += 1;
        }
    }
    while labels.len() < len {
        labels.push(format!("x_{}", labels.len()));
    }
    labels
}

pub fn run(action: CircuitCommands) -> Result<()> {
    #[derive(serde::Deserialize)]
    struct CircuitNetlist {
        n_nodes: usize,
        elements: Vec<blackbird_circuit::Element>,
    }
    let load_circuit = |path: &Path| -> Result<blackbird_circuit::Circuit> {
        let text = read_input(path, "circuit netlist")?;
        let net: CircuitNetlist = serde_json::from_str(&text)
            .with_context(|| format!("parsing circuit netlist '{}'", path.display()))?;
        anyhow::ensure!(net.n_nodes >= 1, "netlist n_nodes must be >= 1");
        let mut c = blackbird_circuit::Circuit::new(net.n_nodes);
        for el in net.elements {
            c.add(el);
        }
        Ok(c)
    };
    match action {
        CircuitCommands::Dc { netlist } => {
            let circuit = load_circuit(&netlist)?;
            let voltages_v = circuit.dc_operating_point()?;
            let labels = mna_labels(&circuit, voltages_v.len());
            let mut voltages_by_node = serde_json::Map::new();
            let v_count = circuit.n_nodes.saturating_sub(1).min(voltages_v.len());
            for (i, &val) in voltages_v.iter().take(v_count).enumerate() {
                voltages_by_node.insert((i + 1).to_string(), serde_json::json!(val));
            }
            println!(
                "{}",
                serde_json::to_string_pretty(&serde_json::json!({
                    "analysis": "dc",
                    "n_nodes": circuit.n_nodes,
                    "node_labels": labels,
                    "voltages_by_node": voltages_by_node,
                    "mna_solution": voltages_v,
                }))?
            );
            Ok(())
        }
        CircuitCommands::Transient {
            netlist,
            t_stop_s,
            dt_s,
        } => {
            anyhow::ensure!(t_stop_s.is_finite() && t_stop_s > 0.0, "--t-stop-s must be > 0");
            anyhow::ensure!(
                dt_s.is_finite() && dt_s > 0.0 && dt_s <= t_stop_s,
                "--dt-s must be finite and in (0, t_stop_s]"
            );
            let steps = (t_stop_s / dt_s).ceil() as usize;
            anyhow::ensure!(steps <= 100_000, "transient exceeds 100,000 steps (got {steps})");
            let circuit = load_circuit(&netlist)?;
            let mut state = blackbird_circuit::TransientState::new();
            let mut trace = Vec::with_capacity(steps);
            let mut labels: Vec<String> = Vec::new();
            for _ in 0..steps {
                let v = circuit.transient_step(
                    &mut state,
                    dt_s,
                    blackbird_circuit::Integration::BackwardEuler,
                )?;
                if labels.is_empty() {
                    labels = mna_labels(&circuit, v.len());
                }
                trace.push(serde_json::json!({ "t_s": state.time(), "mna_solution": v }));
            }
            println!(
                "{}",
                serde_json::to_string_pretty(&serde_json::json!({
                    "analysis": "transient",
                    "dt_s": dt_s,
                    "steps": steps,
                    "node_labels": labels,
                    "trace": trace,
                }))?
            );
            Ok(())
        }
        CircuitCommands::Ac {
            netlist,
            f_start_hz,
            f_stop_hz,
            points,
        } => {
            anyhow::ensure!(f_start_hz.is_finite() && f_start_hz > 0.0, "--f-start-hz must be > 0");
            anyhow::ensure!(
                f_stop_hz.is_finite() && f_stop_hz > f_start_hz,
                "--f-stop-hz must exceed --f-start-hz"
            );
            anyhow::ensure!((2..=10_000).contains(&points), "--points must be in 2..=10000");
            let circuit = load_circuit(&netlist)?;
            let log_lo = f_start_hz.ln();
            let log_hi = f_stop_hz.ln();
            let freqs: Vec<f64> = (0..points)
                .map(|i| (log_lo + (log_hi - log_lo) * (i as f64) / ((points - 1) as f64)).exp())
                .collect();
            let resp = circuit.ac_sweep(&freqs)?;
            println!(
                "{}",
                serde_json::to_string_pretty(&serde_json::json!({
                    "analysis": "ac",
                    "frequencies_hz": freqs,
                    "response_re_im": resp,
                }))?
            );
            Ok(())
        }
    }
}
