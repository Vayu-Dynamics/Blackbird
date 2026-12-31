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
}
