// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Developer benchmark & diagnostic commands (`blackbird dev ...`).

use std::time::Instant;

use anyhow::Result;
use blackbird_gpu::block_linalg::GpuBlockCsr4;
use blackbird_solvers::krylov::{BlockCsr, BlockJacobi, solve_fgmres};
use serde::Serialize;

#[derive(Debug, Serialize)]
struct KrylovBenchReport {
    block_rows: usize,
    dofs: usize,
    spmv_iters: usize,
    cpu_spmv_total_ms: f64,
    cpu_spmv_per_iter_ms: f64,
    cpu_fgmres_iters: usize,
    cpu_fgmres_final_res: f64,
    cpu_fgmres_ms: f64,
    gpu_available: bool,
    gpu_f32_upload_ms: Option<f64>,
    gpu_f32_spmv_total_ms: Option<f64>,
    gpu_f32_spmv_per_iter_ms: Option<f64>,
    gpu_f16_spmv_total_ms: Option<f64>,
    gpu_f16_spmv_per_iter_ms: Option<f64>,
    gpu_max_abs_diff_f32: Option<f64>,
    gpu_note: Option<String>,
}

/// Benchmarks CPU `BlockCsr<4>` + `FGMRES` against resident VRAM `GpuBlockCsr4`
/// (FP32 and `f16`-packed) on a tridiagonal 4x4 block-CSR matrix.
pub fn cmd_krylov_bench(blocks: usize, iters: usize) -> Result<()> {
    anyhow::ensure!(blocks >= 1, "--blocks must be >= 1");
    anyhow::ensure!(iters >= 1, "--iters must be >= 1");

    let mut row_ptr = Vec::with_capacity(blocks + 1);
    let mut col_idx = Vec::new();
    let mut vals_f64: Vec<[[f64; 4]; 4]> = Vec::new();
    let mut vals_f32: Vec<f32> = Vec::new();
    row_ptr.push(0usize);
    for r in 0..blocks {
        let lo = r.saturating_sub(1);
        let hi = (r + 1).min(blocks - 1);
        for c in lo..=hi {
            col_idx.push(c);
            let mut blk = [[0.0_f64; 4]; 4];
            for (i, row) in blk.iter_mut().enumerate() {
                for (j, cell) in row.iter_mut().enumerate() {
                    *cell = if c == r {
                        if i == j { 6.0 } else { -0.2 }
                    } else if i == j {
                        -1.0
                    } else {
                        -0.05
                    };
                    vals_f32.push(*cell as f32);
                }
            }
            vals_f64.push(blk);
        }
        row_ptr.push(col_idx.len());
    }
    let mat = BlockCsr::<4> {
        n_blocks: blocks,
        row_ptr: row_ptr.clone(),
        col_idx: col_idx.clone(),
        vals: vals_f64,
    };
    let dofs = blocks * 4;
    let x_f64: Vec<f64> = (0..dofs).map(|i| ((i as f64) * 0.13).sin()).collect();
    let x_f32: Vec<f32> = x_f64.iter().map(|&v| v as f32).collect();
    let mut y_f64 = vec![0.0_f64; dofs];

    let t_cpu = Instant::now();
    for _ in 0..iters {
        mat.spmv(&x_f64, &mut y_f64).map_err(|e| anyhow::anyhow!("{e}"))?;
    }
    let cpu_spmv_ms = t_cpu.elapsed().as_secs_f64() * 1000.0;

    let jacobi = BlockJacobi::build(&mat).map_err(|e| anyhow::anyhow!("{e}"))?;
    let mut sol = vec![0.0_f64; dofs];
    let t_fg = Instant::now();
    let rep = solve_fgmres(&mat, &jacobi, &x_f64, &mut sol, 20, 60, 1e-10, Default::default())
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    let fg_ms = t_fg.elapsed().as_secs_f64() * 1000.0;

    let rp_u32: Vec<u32> = row_ptr.iter().map(|&v| v as u32).collect();
    let ci_u32: Vec<u32> = col_idx.iter().map(|&v| v as u32).collect();
    let t_up = Instant::now();
    let mut report = KrylovBenchReport {
        block_rows: blocks,
        dofs,
        spmv_iters: iters,
        cpu_spmv_total_ms: cpu_spmv_ms,
        cpu_spmv_per_iter_ms: cpu_spmv_ms / (iters as f64),
        cpu_fgmres_iters: rep.iterations,
        cpu_fgmres_final_res: rep.final_residual,
        cpu_fgmres_ms: fg_ms,
        gpu_available: false,
        gpu_f32_upload_ms: None,
        gpu_f32_spmv_total_ms: None,
        gpu_f32_spmv_per_iter_ms: None,
        gpu_f16_spmv_total_ms: None,
        gpu_f16_spmv_per_iter_ms: None,
        gpu_max_abs_diff_f32: None,
        gpu_note: None,
    };
    match GpuBlockCsr4::upload_f32(blocks, &rp_u32, &ci_u32, &vals_f32) {
        Ok(gpu_f32) => {
            report.gpu_available = true;
            report.gpu_f32_upload_ms = Some(t_up.elapsed().as_secs_f64() * 1000.0);
            let t_g32 = Instant::now();
            let mut last = Vec::new();
            for _ in 0..iters {
                last = gpu_f32.spmv(&x_f32)?;
            }
            let g32_ms = t_g32.elapsed().as_secs_f64() * 1000.0;
            let max_diff = last
                .iter()
                .zip(y_f64.iter())
                .map(|(&g, &c)| (g as f64 - c).abs())
                .fold(0.0_f64, f64::max);
            report.gpu_f32_spmv_total_ms = Some(g32_ms);
            report.gpu_f32_spmv_per_iter_ms = Some(g32_ms / (iters as f64));
            report.gpu_max_abs_diff_f32 = Some(max_diff);

            let gpu_f16 = GpuBlockCsr4::upload_f16_packed(blocks, &rp_u32, &ci_u32, &vals_f32)?;
            let t_g16 = Instant::now();
            for _ in 0..iters {
                let _ = gpu_f16.spmv(&x_f32)?;
            }
            let g16_ms = t_g16.elapsed().as_secs_f64() * 1000.0;
            report.gpu_f16_spmv_total_ms = Some(g16_ms);
            report.gpu_f16_spmv_per_iter_ms = Some(g16_ms / (iters as f64));
        }
        Err(e) => {
            report.gpu_note = Some(format!("GPU unavailable: {e}"));
        }
    }
    println!("{}", serde_json::to_string_pretty(&report)?);
    Ok(())
}
