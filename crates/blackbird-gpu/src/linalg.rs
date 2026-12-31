// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! GPU compute linear-algebra WGSL kernel (`SpMV` CSR) and VRAM-budgeted
//! resident buffer planner (`Offload` + `Resident-IO`).
//!
//! Pure WGSL (`wgpu 31`, zero CUDA/ocl/vulkano). Validated against the same
//! `5,000 MB` RTX 3050 Laptop hard budget as LBM.

use bytemuck::{Pod, Zeroable};
use wgpu::util::DeviceExt;

use crate::{GpuError, block_on_ready, request_compute_device};

/// WGSL compute shader performing `y = A * x` on a CSR matrix in `f32`
/// (one invocation per row; vectors remain resident on VRAM between steps).
pub const CSR_SPMV_WGSL: &str = r#"
struct Params {
    n_rows: u32,
    _pad0: u32,
    _pad1: u32,
    _pad2: u32,
};

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read> row_ptr: array<u32>;
@group(0) @binding(2) var<storage, read> col_idx: array<u32>;
@group(0) @binding(3) var<storage, read> values: array<f32>;
@group(0) @binding(4) var<storage, read> x_vec: array<f32>;
@group(0) @binding(5) var<storage, read_write> y_vec: array<f32>;

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    let row = gid.x;
    if (row >= params.n_rows) {
        return;
    }
    let start = row_ptr[row];
    let end = row_ptr[row + 1u];
    var sum: f32 = 0.0;
    for (var k: u32 = start; k < end; k = k + 1u) {
        sum = sum + values[k] * x_vec[col_idx[k]];
    }
    y_vec[row] = sum;
}
"#;

/// WGSL compute shader performing `y = a * x + b * y` in `f32`.
pub const AXPY_WGSL: &str = r#"
struct AxpyParams {
    n: u32,
    a: f32,
    b: f32,
    _pad: u32,
};

@group(0) @binding(0) var<uniform> params: AxpyParams;
@group(0) @binding(1) var<storage, read> x_vec: array<f32>;
@group(0) @binding(2) var<storage, read_write> y_vec: array<f32>;

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    let i = gid.x;
    if (i >= params.n) {
        return;
    }
    y_vec[i] = params.a * x_vec[i] + params.b * y_vec[i];
}
"#;

/// WGSL workgroup-reduced dot product shader producing one partial sum per
/// 64-element workgroup so only `n_groups * 4` bytes are read back to CPU.
pub const DOT_REDUCE_WGSL: &str = r#"
struct DotParams {
    n: u32,
    _pad0: u32,
    _pad1: u32,
    _pad2: u32,
};

@group(0) @binding(0) var<uniform> params: DotParams;
@group(0) @binding(1) var<storage, read> a_vec: array<f32>;
@group(0) @binding(2) var<storage, read> b_vec: array<f32>;
@group(0) @binding(3) var<storage, read_write> partials: array<f32>;

var<workgroup> shared_sum: array<f32, 64>;

@compute @workgroup_size(64)
fn main(
    @builtin(global_invocation_id) gid: vec3<u32>,
    @builtin(local_invocation_id) lid: vec3<u32>,
    @builtin(workgroup_id) wid: vec3<u32>,
) {
    let i = gid.x;
    if (i < params.n) {
        shared_sum[lid.x] = a_vec[i] * b_vec[i];
    } else {
        shared_sum[lid.x] = 0.0;
    }
    workgroupBarrier();
    var stride: u32 = 32u;
    loop {
        if (stride == 0u) {
            break;
        }
        if (lid.x < stride) {
            shared_sum[lid.x] = shared_sum[lid.x] + shared_sum[lid.x + stride];
        }
        workgroupBarrier();
        stride = stride >> 1u;
    }
    if (lid.x == 0u) {
        partials[wid.x] = shared_sum[0];
    }
}
"#;

/// Hard VRAM budget for resident GPU linear-algebra buffers (5,000 MB,
/// matching the RTX 3050 6 GB baseline rule in `AGENTS.md`).
pub const GPU_LINALG_VRAM_BUDGET_BYTES: u64 = 5_000_u64 * 1024 * 1024;

/// Estimate the resident VRAM footprint in bytes for CSR PCG (`x, r, p, Ap, partials`
/// plus CSR arrays).
pub fn estimate_pcg_vram_bytes(n: usize, nnz: usize) -> u64 {
    let n_u64 = n as u64;
    let nnz_u64 = nnz as u64;
    let n_groups = n_u64.div_ceil(64);
    (n_u64 + 1) * 4 + nnz_u64 * 8 + n_u64 * 4 * 4 + n_groups * 4
}

/// Result of a resident-VRAM GPU Conjugate Gradient solve in `f32`.
#[derive(Debug, Clone)]
pub struct GpuPcgResult {
    pub x: Vec<f32>,
    pub iterations: usize,
    pub final_residual: f32,
    pub converged: bool,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct AxpyParams {
    n: u32,
    a: f32,
    b: f32,
    _pad: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct SpmvParams {
    n_rows: u32,
    _pad0: u32,
    _pad1: u32,
    _pad2: u32,
}

/// Run CSR SpMV `y = A * x` on the `wgpu` compute device (falls back loudly
/// via [`GpuError`] when no adapter is available).
pub fn gpu_csr_spmv_f32(
    n: usize,
    row_ptr: &[u32],
    col_idx: &[u32],
    values: &[f32],
    x: &[f32],
) -> Result<Vec<f32>, GpuError> {
    if n == 0 {
        return Ok(Vec::new());
    }
    let instance = wgpu::Instance::default();
    let adapter = block_on_ready(instance.request_adapter(&wgpu::RequestAdapterOptions {
        power_preference: wgpu::PowerPreference::HighPerformance,
        force_fallback_adapter: false,
        compatible_surface: None,
        apply_limit_buckets: false,
    }))
    .map_err(|_| GpuError::NoAdapter)?;
    let (device, queue, _f16) = request_compute_device(&adapter)?;
    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("bb_csr_spmv"),
        source: wgpu::ShaderSource::Wgsl(CSR_SPMV_WGSL.into()),
    });

    let params = SpmvParams {
        n_rows: n as u32,
        _pad0: 0,
        _pad1: 0,
        _pad2: 0,
    };
    let params_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("spmv_params"),
        contents: bytemuck::bytes_of(&params),
        usage: wgpu::BufferUsages::UNIFORM,
    });
    let rp_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("spmv_row_ptr"),
        contents: bytemuck::cast_slice(row_ptr),
        usage: wgpu::BufferUsages::STORAGE,
    });
    let ci_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("spmv_col_idx"),
        contents: bytemuck::cast_slice(col_idx),
        usage: wgpu::BufferUsages::STORAGE,
    });
    let val_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("spmv_values"),
        contents: bytemuck::cast_slice(values),
        usage: wgpu::BufferUsages::STORAGE,
    });
    let x_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("spmv_x"),
        contents: bytemuck::cast_slice(x),
        usage: wgpu::BufferUsages::STORAGE,
    });
    let out_bytes = (n * 4) as u64;
    let y_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("spmv_y"),
        size: out_bytes,
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
        mapped_at_creation: false,
    });
    let staging = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("spmv_staging"),
        size: out_bytes,
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });

    let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
        label: Some("spmv_pipe"),
        layout: None,
        module: &shader,
        entry_point: Some("main"),
        compilation_options: Default::default(),
        cache: None,
    });
    let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("spmv_bg"),
        layout: &pipeline.get_bind_group_layout(0),
        entries: &[
            wgpu::BindGroupEntry { binding: 0, resource: params_buf.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 1, resource: rp_buf.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 2, resource: ci_buf.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 3, resource: val_buf.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 4, resource: x_buf.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 5, resource: y_buf.as_entire_binding() },
        ],
    });

    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("spmv_enc"),
    });
    {
        let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
            label: Some("spmv_pass"),
            timestamp_writes: None,
        });
        pass.set_pipeline(&pipeline);
        pass.set_bind_group(0, &bind_group, &[]);
        pass.dispatch_workgroups((n as u32).div_ceil(64), 1, 1);
    }
    encoder.copy_buffer_to_buffer(&y_buf, 0, &staging, 0, out_bytes);
    queue.submit(Some(encoder.finish()));

    let slice = staging.slice(..);
    let (tx, rx) = std::sync::mpsc::channel();
    slice.map_async(wgpu::MapMode::Read, move |res| {
        let _ = tx.send(res);
    });
    let _ = device.poll(wgpu::PollType::Wait {
        submission_index: None,
        timeout: None,
    });
    block_on_ready(async {
        rx.recv()
            .map_err(|e| GpuError::DeviceRequest(format!("channel closed: {e}")))?
            .map_err(|e| GpuError::DeviceRequest(format!("{e:?}")))
    })?;
    let data = slice
        .get_mapped_range()
        .map_err(|e| GpuError::DeviceRequest(format!("map range: {e:?}")))?;
    let out: Vec<f32> = bytemuck::cast_slice(&data).to_vec();
    drop(data);
    staging.unmap();
    Ok(out)
}

/// Solve symmetric positive-definite `A * x = b` in `f32` using Conjugate
/// Gradient with vectors (`x, r, p, Ap`) resident on VRAM across iterations.
/// Only workgroup-reduced dot-product partial sums (`n_groups * 4` bytes) are
/// read back per iteration. Fails loudly with [`GpuError::DeviceRequest`] if
/// the estimated VRAM footprint exceeds [`GPU_LINALG_VRAM_BUDGET_BYTES`].
#[allow(clippy::too_many_arguments)]
pub fn gpu_pcg_solve_f32(
    n: usize,
    row_ptr: &[u32],
    col_idx: &[u32],
    values: &[f32],
    rhs: &[f32],
    tol: f32,
    max_iters: usize,
) -> Result<GpuPcgResult, GpuError> {
    if n == 0 {
        return Ok(GpuPcgResult {
            x: Vec::new(),
            iterations: 0,
            final_residual: 0.0,
            converged: true,
        });
    }
    if row_ptr.len() != n + 1 || col_idx.len() != values.len() || rhs.len() != n {
        return Err(GpuError::DeviceRequest(
            "CSR PCG dimension mismatch".into(),
        ));
    }
    let est = estimate_pcg_vram_bytes(n, values.len());
    if est > GPU_LINALG_VRAM_BUDGET_BYTES {
        return Err(GpuError::DeviceRequest(format!(
            "estimated VRAM footprint {est} B exceeds hard limit {GPU_LINALG_VRAM_BUDGET_BYTES} B"
        )));
    }
    let instance = wgpu::Instance::default();
    let adapter = block_on_ready(instance.request_adapter(&wgpu::RequestAdapterOptions {
        power_preference: wgpu::PowerPreference::HighPerformance,
        force_fallback_adapter: false,
        compatible_surface: None,
        apply_limit_buckets: false,
    }))
    .map_err(|_| GpuError::NoAdapter)?;
    let (device, queue, _f16) = request_compute_device(&adapter)?;

    let spmv_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("bb_pcg_spmv"),
        source: wgpu::ShaderSource::Wgsl(CSR_SPMV_WGSL.into()),
    });
    let axpy_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("bb_pcg_axpy"),
        source: wgpu::ShaderSource::Wgsl(AXPY_WGSL.into()),
    });
    let dot_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("bb_pcg_dot"),
        source: wgpu::ShaderSource::Wgsl(DOT_REDUCE_WGSL.into()),
    });

    let spmv_pipe = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
        label: Some("pcg_spmv_pipe"),
        layout: None,
        module: &spmv_shader,
        entry_point: Some("main"),
        compilation_options: Default::default(),
        cache: None,
    });
    let axpy_pipe = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
        label: Some("pcg_axpy_pipe"),
        layout: None,
        module: &axpy_shader,
        entry_point: Some("main"),
        compilation_options: Default::default(),
        cache: None,
    });
    let dot_pipe = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
        label: Some("pcg_dot_pipe"),
        layout: None,
        module: &dot_shader,
        entry_point: Some("main"),
        compilation_options: Default::default(),
        cache: None,
    });

    let n_groups = (n as u32).div_ceil(64);
    let vec_bytes = (n * 4) as u64;
    let partial_bytes = (n_groups as usize * 4) as u64;
    let zeros = vec![0.0_f32; n];

    let rp_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("pcg_rp"),
        contents: bytemuck::cast_slice(row_ptr),
        usage: wgpu::BufferUsages::STORAGE,
    });
    let ci_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("pcg_ci"),
        contents: bytemuck::cast_slice(col_idx),
        usage: wgpu::BufferUsages::STORAGE,
    });
    let val_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("pcg_val"),
        contents: bytemuck::cast_slice(values),
        usage: wgpu::BufferUsages::STORAGE,
    });
    let x_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("pcg_x"),
        contents: bytemuck::cast_slice(&zeros),
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
    });
    let r_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("pcg_r"),
        contents: bytemuck::cast_slice(rhs),
        usage: wgpu::BufferUsages::STORAGE,
    });
    let p_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("pcg_p"),
        contents: bytemuck::cast_slice(rhs),
        usage: wgpu::BufferUsages::STORAGE,
    });
    let ap_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("pcg_ap"),
        contents: bytemuck::cast_slice(&zeros),
        usage: wgpu::BufferUsages::STORAGE,
    });
    let partial_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("pcg_partials"),
        size: partial_bytes,
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
        mapped_at_creation: false,
    });
    let partial_staging = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("pcg_partial_staging"),
        size: partial_bytes,
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let spmv_params_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("pcg_spmv_params"),
        contents: bytemuck::bytes_of(&SpmvParams {
            n_rows: n as u32,
            _pad0: 0,
            _pad1: 0,
            _pad2: 0,
        }),
        usage: wgpu::BufferUsages::UNIFORM,
    });
    let axpy_params_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("pcg_axpy_params"),
        size: std::mem::size_of::<AxpyParams>() as u64,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });

    let read_dot = |a_buf: &wgpu::Buffer, b_buf: &wgpu::Buffer| -> Result<f32, GpuError> {
        let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("pcg_dot_bg"),
            layout: &dot_pipe.get_bind_group_layout(0),
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: spmv_params_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: a_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 2, resource: b_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 3, resource: partial_buf.as_entire_binding() },
            ],
        });
        let mut enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("pcg_dot_enc"),
        });
        {
            let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("pcg_dot_pass"),
                timestamp_writes: None,
            });
            pass.set_pipeline(&dot_pipe);
            pass.set_bind_group(0, &bg, &[]);
            pass.dispatch_workgroups(n_groups, 1, 1);
        }
        enc.copy_buffer_to_buffer(&partial_buf, 0, &partial_staging, 0, partial_bytes);
        queue.submit(Some(enc.finish()));
        let slice = partial_staging.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |res| {
            let _ = tx.send(res);
        });
        let _ = device.poll(wgpu::PollType::Wait {
            submission_index: None,
            timeout: None,
        });
        block_on_ready(async {
            rx.recv()
                .map_err(|e| GpuError::DeviceRequest(format!("dot recv: {e}")))?
                .map_err(|e| GpuError::DeviceRequest(format!("dot map: {e:?}")))
        })?;
        let data = slice
            .get_mapped_range()
            .map_err(|e| GpuError::DeviceRequest(format!("dot range: {e:?}")))?;
        let sum: f32 = bytemuck::cast_slice::<u8, f32>(&data).iter().sum();
        drop(data);
        partial_staging.unmap();
        Ok(sum)
    };

    let run_spmv = || {
        let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("pcg_spmv_bg"),
            layout: &spmv_pipe.get_bind_group_layout(0),
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: spmv_params_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: rp_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 2, resource: ci_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 3, resource: val_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 4, resource: p_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 5, resource: ap_buf.as_entire_binding() },
            ],
        });
        let mut enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("pcg_spmv_enc"),
        });
        {
            let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("pcg_spmv_pass"),
                timestamp_writes: None,
            });
            pass.set_pipeline(&spmv_pipe);
            pass.set_bind_group(0, &bg, &[]);
            pass.dispatch_workgroups(n_groups, 1, 1);
        }
        queue.submit(Some(enc.finish()));
    };

    let run_axpy = |x_in: &wgpu::Buffer, y_io: &wgpu::Buffer, a: f32, b: f32| {
        let params = AxpyParams {
            n: n as u32,
            a,
            b,
            _pad: 0,
        };
        queue.write_buffer(&axpy_params_buf, 0, bytemuck::bytes_of(&params));
        let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("pcg_axpy_bg"),
            layout: &axpy_pipe.get_bind_group_layout(0),
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: axpy_params_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: x_in.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 2, resource: y_io.as_entire_binding() },
            ],
        });
        let mut enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("pcg_axpy_enc"),
        });
        {
            let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("pcg_axpy_pass"),
                timestamp_writes: None,
            });
            pass.set_pipeline(&axpy_pipe);
            pass.set_bind_group(0, &bg, &[]);
            pass.dispatch_workgroups(n_groups, 1, 1);
        }
        queue.submit(Some(enc.finish()));
    };

    let mut rs_old = read_dot(&r_buf, &r_buf)?;
    let b_norm = rs_old.sqrt().max(1e-30);
    let mut final_res = rs_old.sqrt() / b_norm;
    let mut iterations = 0usize;
    let mut converged = rs_old.sqrt() <= tol * b_norm;

    if !converged {
        for iter in 0..max_iters {
            iterations = iter + 1;
            run_spmv();
            let p_ap = read_dot(&p_buf, &ap_buf)?;
            if !p_ap.is_finite() || p_ap.abs() <= 1e-30 {
                break;
            }
            let alpha = rs_old / p_ap;
            run_axpy(&p_buf, &x_buf, alpha, 1.0);
            run_axpy(&ap_buf, &r_buf, -alpha, 1.0);
            let rs_new = read_dot(&r_buf, &r_buf)?;
            final_res = rs_new.sqrt() / b_norm;
            if final_res <= tol {
                converged = true;
                break;
            }
            let beta = rs_new / rs_old;
            run_axpy(&r_buf, &p_buf, 1.0, beta);
            rs_old = rs_new;
        }
    }

    let x_staging = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("pcg_x_staging"),
        size: vec_bytes,
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let mut enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("pcg_x_copy"),
    });
    enc.copy_buffer_to_buffer(&x_buf, 0, &x_staging, 0, vec_bytes);
    queue.submit(Some(enc.finish()));
    let slice = x_staging.slice(..);
    let (tx, rx) = std::sync::mpsc::channel();
    slice.map_async(wgpu::MapMode::Read, move |res| {
        let _ = tx.send(res);
    });
    let _ = device.poll(wgpu::PollType::Wait {
        submission_index: None,
        timeout: None,
    });
    block_on_ready(async {
        rx.recv()
            .map_err(|e| GpuError::DeviceRequest(format!("x recv: {e}")))?
            .map_err(|e| GpuError::DeviceRequest(format!("x map: {e:?}")))
    })?;
    let data = slice
        .get_mapped_range()
        .map_err(|e| GpuError::DeviceRequest(format!("x range: {e:?}")))?;
    let x_out: Vec<f32> = bytemuck::cast_slice(&data).to_vec();
    drop(data);
    x_staging.unmap();

    Ok(GpuPcgResult {
        x: x_out,
        iterations,
        final_residual: final_res,
        converged,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gpu_csr_spmv_matches_cpu_when_adapter_present() {
        let row_ptr = vec![0u32, 2, 5, 8, 10];
        let col_idx = vec![0u32, 1, 0, 1, 2, 1, 2, 3, 2, 3];
        let values = vec![2.0f32, -1.0, -1.0, 2.0, -1.0, -1.0, 2.0, -1.0, -1.0, 2.0];
        let x = vec![1.0f32, 2.0, 3.0, 4.0];
        match gpu_csr_spmv_f32(4, &row_ptr, &col_idx, &values, &x) {
            Ok(y) => {
                // [0, 0, 0, 5]
                let expected = [0.0f32, 0.0, 0.0, 5.0];
                for i in 0..4 {
                    assert!((y[i] - expected[i]).abs() < 1e-5, "row {i}: {} vs {}", y[i], expected[i]);
                }
            }
            Err(GpuError::NoAdapter) => {
                eprintln!("skipping gpu_csr_spmv_matches_cpu_when_adapter_present: no GPU adapter");
            }
            Err(e) => panic!("unexpected GPU error: {e}"),
        }
    }

    #[test]
    fn gpu_pcg_rejects_budget_overflow() {
        let err = gpu_pcg_solve_f32(250_000_000, &[], &[], &[], &[], 1e-5, 10)
            .expect_err("dimension/budget check must reject");
        assert!(matches!(err, GpuError::DeviceRequest(_)));
        assert!(estimate_pcg_vram_bytes(250_000_000, 1_000_000_000) > GPU_LINALG_VRAM_BUDGET_BYTES);
    }

    #[test]
    fn gpu_pcg_matches_cpu_spd_poisson_1d() {
        let row_ptr = vec![0u32, 2, 5, 8, 10];
        let col_idx = vec![0u32, 1, 0, 1, 2, 1, 2, 3, 2, 3];
        let values = vec![2.0f32, -1.0, -1.0, 2.0, -1.0, -1.0, 2.0, -1.0, -1.0, 2.0];
        let rhs = vec![1.0f32, 0.0, 0.0, 1.0];
        // Exact solution of tridiag(-1, 2, -1) * x = [1,0,0,1] is [1,1,1,1].
        match gpu_pcg_solve_f32(4, &row_ptr, &col_idx, &values, &rhs, 1e-5, 20) {
            Ok(res) => {
                assert!(res.converged, "did not converge: res={}", res.final_residual);
                for (i, &xi) in res.x.iter().enumerate() {
                    assert!((xi - 1.0).abs() < 1e-4, "x[{i}] = {xi} vs 1.0");
                }
            }
            Err(GpuError::NoAdapter) => {
                eprintln!("skipping gpu_pcg_matches_cpu_spd_poisson_1d: no GPU adapter");
            }
            Err(e) => panic!("unexpected GPU error: {e}"),
        }
    }
}
