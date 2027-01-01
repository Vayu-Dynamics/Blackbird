// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! GPU compute kernels for `4x4` block-CSR (`BlockCsr<4>`) sparse matrix-vector
//! products in both `f32` and `f16`-packed quantized storage (`Q_SPMV`), plus a
//! host-preconditioner bridge for mixed-precision GPU-accelerated Krylov solves.
//!
//! Pure WGSL (`wgpu 31`, zero `rust-cuda`/`cust`/`ocl`/`vulkano`). Memory
//! allocations respect [`GPU_LINALG_VRAM_BUDGET_BYTES`].

use bytemuck::{Pod, Zeroable};
use wgpu::util::DeviceExt;

use crate::linalg::GPU_LINALG_VRAM_BUDGET_BYTES;
use crate::{GpuError, block_on_ready, request_compute_device};

/// WGSL `4x4` block-CSR SpMV in `f32` (`y = A * x`, one invocation per block row).
///
/// Each block occupies 16 consecutive `f32` values in row-major order.
/// Each vector block occupies 4 consecutive `f32` values.
pub const BLOCK4_SPMV_WGSL: &str = r#"
struct Params {
    n_block_rows: u32,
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
    let br = gid.x;
    if (br >= params.n_block_rows) {
        return;
    }
    let start = row_ptr[br];
    let end = row_ptr[br + 1u];
    var s0: f32 = 0.0;
    var s1: f32 = 0.0;
    var s2: f32 = 0.0;
    var s3: f32 = 0.0;
    for (var k: u32 = start; k < end; k = k + 1u) {
        let bc = col_idx[k] * 4u;
        let x0 = x_vec[bc];
        let x1 = x_vec[bc + 1u];
        let x2 = x_vec[bc + 2u];
        let x3 = x_vec[bc + 3u];
        let bo = k * 16u;
        s0 = s0 + values[bo +  0u] * x0 + values[bo +  1u] * x1 + values[bo +  2u] * x2 + values[bo +  3u] * x3;
        s1 = s1 + values[bo +  4u] * x0 + values[bo +  5u] * x1 + values[bo +  6u] * x2 + values[bo +  7u] * x3;
        s2 = s2 + values[bo +  8u] * x0 + values[bo +  9u] * x1 + values[bo + 10u] * x2 + values[bo + 11u] * x3;
        s3 = s3 + values[bo + 12u] * x0 + values[bo + 13u] * x1 + values[bo + 14u] * x2 + values[bo + 15u] * x3;
    }
    let out_base = br * 4u;
    y_vec[out_base]      = s0;
    y_vec[out_base + 1u] = s1;
    y_vec[out_base + 2u] = s2;
    y_vec[out_base + 3u] = s3;
}
"#;

/// WGSL `4x4` block-CSR SpMV using IEEE-754 binary16 values packed two-per-`u32`
/// (`unpack2x16float`) with `f32` accumulation and `f32` vectors.
///
/// Halves matrix bandwidth relative to [`BLOCK4_SPMV_WGSL`] while keeping
/// accumulation in FP32. Each `4x4` block occupies 8 consecutive `u32` words.
pub const BLOCK4_SPMV_F16_PACKED_WGSL: &str = r#"
struct Params {
    n_block_rows: u32,
    _pad0: u32,
    _pad1: u32,
    _pad2: u32,
};

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read> row_ptr: array<u32>;
@group(0) @binding(2) var<storage, read> col_idx: array<u32>;
@group(0) @binding(3) var<storage, read> values_f16: array<u32>;
@group(0) @binding(4) var<storage, read> x_vec: array<f32>;
@group(0) @binding(5) var<storage, read_write> y_vec: array<f32>;

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    let br = gid.x;
    if (br >= params.n_block_rows) {
        return;
    }
    let start = row_ptr[br];
    let end = row_ptr[br + 1u];
    var s0: f32 = 0.0;
    var s1: f32 = 0.0;
    var s2: f32 = 0.0;
    var s3: f32 = 0.0;
    for (var k: u32 = start; k < end; k = k + 1u) {
        let bc = col_idx[k] * 4u;
        let x0 = x_vec[bc];
        let x1 = x_vec[bc + 1u];
        let x2 = x_vec[bc + 2u];
        let x3 = x_vec[bc + 3u];
        let bo = k * 8u;
        let r0a = unpack2x16float(values_f16[bo + 0u]);
        let r0b = unpack2x16float(values_f16[bo + 1u]);
        let r1a = unpack2x16float(values_f16[bo + 2u]);
        let r1b = unpack2x16float(values_f16[bo + 3u]);
        let r2a = unpack2x16float(values_f16[bo + 4u]);
        let r2b = unpack2x16float(values_f16[bo + 5u]);
        let r3a = unpack2x16float(values_f16[bo + 6u]);
        let r3b = unpack2x16float(values_f16[bo + 7u]);
        s0 = s0 + r0a.x * x0 + r0a.y * x1 + r0b.x * x2 + r0b.y * x3;
        s1 = s1 + r1a.x * x0 + r1a.y * x1 + r1b.x * x2 + r1b.y * x3;
        s2 = s2 + r2a.x * x0 + r2a.y * x1 + r2b.x * x2 + r2b.y * x3;
        s3 = s3 + r3a.x * x0 + r3a.y * x1 + r3b.x * x2 + r3b.y * x3;
    }
    let out_base = br * 4u;
    y_vec[out_base]      = s0;
    y_vec[out_base + 1u] = s1;
    y_vec[out_base + 2u] = s2;
    y_vec[out_base + 3u] = s3;
}
"#;

pub use blackbird_core::f16::f32_to_f16_bits;

/// Packs pairs of `f32` values into IEEE-754 binary16 `u32` words
/// (`low 16 bits = val[2i]`, `high 16 bits = val[2i+1]`), matching WGSL
/// `unpack2x16float`.
pub fn pack_f32_to_f16_u32(vals: &[f32]) -> Result<Vec<u32>, GpuError> {
    blackbird_core::f16::pack_f32_to_f16_u32(vals).ok_or_else(|| GpuError::BadInput {
        field: "values",
        message: format!("expected even length for f16 packing, got {}", vals.len()),
    })
}

/// Validates dimensions and VRAM budget for a `4x4` block-CSR matrix.
fn validate_block4_inputs(
    n_block_rows: usize,
    row_ptr: &[u32],
    col_idx: &[u32],
    n_values_words: usize,
    words_per_block: usize,
    x: &[f32],
) -> Result<(), GpuError> {
    if row_ptr.len() != n_block_rows + 1 {
        return Err(GpuError::BadInput {
            field: "row_ptr",
            message: format!("expected {} entries, got {}", n_block_rows + 1, row_ptr.len()),
        });
    }
    let nnz_blocks = col_idx.len();
    if row_ptr[n_block_rows] as usize != nnz_blocks {
        return Err(GpuError::BadInput {
            field: "row_ptr",
            message: format!(
                "row_ptr[last]={} does not match col_idx.len()={nnz_blocks}",
                row_ptr[n_block_rows]
            ),
        });
    }
    if n_values_words != nnz_blocks * words_per_block {
        return Err(GpuError::BadInput {
            field: "values",
            message: format!(
                "expected {} words ({nnz_blocks} blocks x {words_per_block}), got {n_values_words}",
                nnz_blocks * words_per_block
            ),
        });
    }
    if x.len() != n_block_rows * 4 {
        return Err(GpuError::BadInput {
            field: "x",
            message: format!("expected {} entries, got {}", n_block_rows * 4, x.len()),
        });
    }
    let bytes = ((row_ptr.len() + col_idx.len() + n_values_words + x.len() * 2) as u64) * 4;
    if bytes > GPU_LINALG_VRAM_BUDGET_BYTES {
        return Err(GpuError::DeviceRequest(format!(
            "block4 SpMV needs {bytes} bytes, exceeds budget {GPU_LINALG_VRAM_BUDGET_BYTES}"
        )));
    }
    Ok(())
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Block4Params {
    n_block_rows: u32,
    _pad0: u32,
    _pad1: u32,
    _pad2: u32,
}

use std::sync::OnceLock;

struct GpuBlockContext {
    device: wgpu::Device,
    queue: wgpu::Queue,
    pipe_f32: wgpu::ComputePipeline,
    pipe_f16: wgpu::ComputePipeline,
}

static GPU_BLOCK_CTX: OnceLock<Result<GpuBlockContext, String>> = OnceLock::new();

fn cached_block_ctx() -> Result<&'static GpuBlockContext, GpuError> {
    let res = GPU_BLOCK_CTX.get_or_init(|| {
        let instance = wgpu::Instance::default();
        let adapter = block_on_ready(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            force_fallback_adapter: false,
            compatible_surface: None,
            apply_limit_buckets: false,
        }))
        .map_err(|_| "no suitable GPU adapter found via wgpu".to_string())?;
        let (device, queue, _f16) =
            request_compute_device(&adapter).map_err(|e| e.to_string())?;
        let make_pipe = |label: &str, wgsl: &str| {
            let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
                label: Some(label),
                source: wgpu::ShaderSource::Wgsl(wgsl.into()),
            });
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some(label),
                layout: None,
                module: &shader,
                entry_point: Some("main"),
                compilation_options: Default::default(),
                cache: None,
            })
        };
        let pipe_f32 = make_pipe("bb_block4_spmv_f32", BLOCK4_SPMV_WGSL);
        let pipe_f16 = make_pipe("bb_block4_spmv_f16", BLOCK4_SPMV_F16_PACKED_WGSL);
        Ok(GpuBlockContext {
            device,
            queue,
            pipe_f32,
            pipe_f16,
        })
    });
    match res {
        Ok(ctx) => Ok(ctx),
        Err(msg) if msg.contains("no suitable GPU adapter") => Err(GpuError::NoAdapter),
        Err(msg) => Err(GpuError::DeviceRequest(msg.clone())),
    }
}

/// Resident `4x4` block-CSR matrix kept in GPU VRAM across Krylov iterations.
///
/// Uploading `row_ptr`, `col_idx`, and `values` once avoids re-sending the
/// entire matrix over PCIe and re-allocating 7 GPU buffers on every SpMV call.
pub struct GpuBlockCsr4 {
    n_block_rows: usize,
    use_f16: bool,
    out_bytes: u64,
    // Kept alive for the bind group's lifetime.
    _params_buf: wgpu::Buffer,
    _rp_buf: wgpu::Buffer,
    _ci_buf: wgpu::Buffer,
    _val_buf: wgpu::Buffer,
    x_buf: wgpu::Buffer,
    y_buf: wgpu::Buffer,
    staging_buf: wgpu::Buffer,
    bind_group: wgpu::BindGroup,
}

impl GpuBlockCsr4 {
    fn upload_raw(
        use_f16: bool,
        n_block_rows: usize,
        row_ptr: &[u32],
        col_idx: &[u32],
        values_bytes: &[u8],
    ) -> Result<Self, GpuError> {
        let ctx = cached_block_ctx()?;
        let device = &ctx.device;
        let pipeline = if use_f16 { &ctx.pipe_f16 } else { &ctx.pipe_f32 };
        let params = Block4Params {
            n_block_rows: n_block_rows as u32,
            _pad0: 0,
            _pad1: 0,
            _pad2: 0,
        };
        let params_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("b4_res_params"),
            contents: bytemuck::bytes_of(&params),
            usage: wgpu::BufferUsages::UNIFORM,
        });
        let rp_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("b4_res_row_ptr"),
            contents: bytemuck::cast_slice(row_ptr),
            usage: wgpu::BufferUsages::STORAGE,
        });
        let ci_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("b4_res_col_idx"),
            contents: bytemuck::cast_slice(col_idx),
            usage: wgpu::BufferUsages::STORAGE,
        });
        let val_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("b4_res_values"),
            contents: values_bytes,
            usage: wgpu::BufferUsages::STORAGE,
        });
        let out_bytes = (n_block_rows.max(1) * 4 * 4) as u64;
        let x_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("b4_res_x"),
            size: out_bytes,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let y_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("b4_res_y"),
            size: out_bytes,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
            mapped_at_creation: false,
        });
        let staging_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("b4_res_staging"),
            size: out_bytes,
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("b4_res_bg"),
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
        Ok(Self {
            n_block_rows,
            use_f16,
            out_bytes,
            _params_buf: params_buf,
            _rp_buf: rp_buf,
            _ci_buf: ci_buf,
            _val_buf: val_buf,
            x_buf,
            y_buf,
            staging_buf,
            bind_group,
        })
    }

    /// Uploads an FP32 `4x4` block-CSR matrix to GPU VRAM once.
    pub fn upload_f32(
        n_block_rows: usize,
        row_ptr: &[u32],
        col_idx: &[u32],
        values: &[f32],
    ) -> Result<Self, GpuError> {
        let dummy_x = vec![0.0_f32; n_block_rows * 4];
        validate_block4_inputs(n_block_rows, row_ptr, col_idx, values.len(), 16, &dummy_x)?;
        Self::upload_raw(false, n_block_rows, row_ptr, col_idx, bytemuck::cast_slice(values))
    }

    /// Uploads an `f16`-packed `4x4` block-CSR matrix (FP32 accumulation) to GPU VRAM once.
    pub fn upload_f16_packed(
        n_block_rows: usize,
        row_ptr: &[u32],
        col_idx: &[u32],
        values_f32: &[f32],
    ) -> Result<Self, GpuError> {
        let dummy_x = vec![0.0_f32; n_block_rows * 4];
        validate_block4_inputs(n_block_rows, row_ptr, col_idx, values_f32.len(), 16, &dummy_x)?;
        let packed = pack_f32_to_f16_u32(values_f32)?;
        Self::upload_raw(true, n_block_rows, row_ptr, col_idx, bytemuck::cast_slice(&packed))
    }

    /// Executes `y = A * x` reusing the resident matrix, output, staging, and bind-group buffers.
    pub fn spmv(&self, x: &[f32]) -> Result<Vec<f32>, GpuError> {
        if self.n_block_rows == 0 {
            return Ok(Vec::new());
        }
        let expected = self.n_block_rows * 4;
        if x.len() != expected {
            return Err(GpuError::BadInput {
                field: "x",
                message: format!("expected {expected} entries, got {}", x.len()),
            });
        }
        let ctx = cached_block_ctx()?;
        let device = &ctx.device;
        let queue = &ctx.queue;
        let pipeline = if self.use_f16 { &ctx.pipe_f16 } else { &ctx.pipe_f32 };
        queue.write_buffer(&self.x_buf, 0, bytemuck::cast_slice(x));
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("b4_res_enc"),
        });
        {
            let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("b4_res_pass"),
                timestamp_writes: None,
            });
            pass.set_pipeline(pipeline);
            pass.set_bind_group(0, &self.bind_group, &[]);
            pass.dispatch_workgroups((self.n_block_rows as u32).div_ceil(64), 1, 1);
        }
        encoder.copy_buffer_to_buffer(&self.y_buf, 0, &self.staging_buf, 0, self.out_bytes);
        queue.submit(Some(encoder.finish()));

        let slice = self.staging_buf.slice(..);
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
        self.staging_buf.unmap();
        Ok(out)
    }
}

/// Runs `4x4` block-CSR SpMV in FP32 on the cached `wgpu` compute device.
pub fn gpu_block4_spmv_f32(
    n_block_rows: usize,
    row_ptr: &[u32],
    col_idx: &[u32],
    values: &[f32],
    x: &[f32],
) -> Result<Vec<f32>, GpuError> {
    if n_block_rows == 0 {
        return Ok(Vec::new());
    }
    GpuBlockCsr4::upload_f32(n_block_rows, row_ptr, col_idx, values)?.spmv(x)
}

/// Runs `4x4` block-CSR SpMV with `f16`-packed matrix entries (FP32 accumulation)
/// on the cached `wgpu` compute device, halving matrix VRAM bandwidth.
pub fn gpu_block4_spmv_f16_packed(
    n_block_rows: usize,
    row_ptr: &[u32],
    col_idx: &[u32],
    values_f32: &[f32],
    x: &[f32],
) -> Result<Vec<f32>, GpuError> {
    if n_block_rows == 0 {
        return Ok(Vec::new());
    }
    GpuBlockCsr4::upload_f16_packed(n_block_rows, row_ptr, col_idx, values_f32)?.spmv(x)
}

/// Host-preconditioned mixed-precision restarted GMRES bridge:
/// computes outer FP64 residuals using `gpu_block4_spmv_f32` (or `f16`-packed)
/// when available and applies a caller-supplied CPU preconditioner `apply_m_inv`.
#[allow(clippy::too_many_arguments)]
pub fn gpu_block4_spmv_residual_f64<F>(
    n_block_rows: usize,
    row_ptr: &[u32],
    col_idx: &[u32],
    values_f64: &[f64],
    x: &[f64],
    b: &[f64],
    use_f16: bool,
    apply_m_inv: F,
) -> Result<(Vec<f64>, Vec<f64>), GpuError>
where
    F: Fn(&[f64]) -> Vec<f64>,
{
    let n = n_block_rows * 4;
    if b.len() != n {
        return Err(GpuError::BadInput {
            field: "b",
            message: format!("expected {n} entries, got {}", b.len()),
        });
    }
    let vals_f32: Vec<f32> = values_f64.iter().map(|&v| v as f32).collect();
    let x_f32: Vec<f32> = x.iter().map(|&v| v as f32).collect();
    let ax = if use_f16 {
        gpu_block4_spmv_f16_packed(n_block_rows, row_ptr, col_idx, &vals_f32, &x_f32)?
    } else {
        gpu_block4_spmv_f32(n_block_rows, row_ptr, col_idx, &vals_f32, &x_f32)?
    };
    let r: Vec<f64> = b.iter().zip(ax.iter()).map(|(&bi, &ai)| bi - ai as f64).collect();
    let z = apply_m_inv(&r);
    Ok((r, z))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn validate_wgsl(src: &str) {
        let module = naga::front::wgsl::parse_str(src).expect("valid WGSL");
        let mut validator = naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::all(),
        );
        validator.validate(&module).expect("naga validation pass");
    }

    #[test]
    fn block4_shaders_pass_naga_validation() {
        validate_wgsl(BLOCK4_SPMV_WGSL);
        validate_wgsl(BLOCK4_SPMV_F16_PACKED_WGSL);
    }

    #[test]
    fn f16_packing_round_trips_exact_values() {
        let src = [1.0_f32, -2.5, 0.0, 0.25];
        let packed = pack_f32_to_f16_u32(&src).unwrap();
        assert_eq!(packed.len(), 2);
        // 1.0 in f16 = 0x3C00, -2.5 in f16 = 0xC100
        assert_eq!(packed[0], 0x3C00 | (0xC100 << 16));
        assert_eq!(packed[1], 0x3400 << 16);
    }

    #[test]
    fn gpu_block4_spmv_f32_and_f16_match_cpu_reference() {
        let n_block_rows = 2usize;
        let row_ptr = [0u32, 2, 4];
        let col_idx = [0u32, 1, 0, 1];
        // 4 blocks of 4x4 = 64 floats
        let mut values = vec![0.0_f32; 64];
        for b in 0..4 {
            let scale = (b + 1) as f32 * 0.5;
            for r in 0..4 {
                for c in 0..4 {
                    values[b * 16 + r * 4 + c] = if r == c { scale + 2.0 } else { -0.25 * scale };
                }
            }
        }
        let x = [1.0_f32, -0.5, 2.0, 0.25, -1.5, 0.75, 1.0, 2.0];
        let mut y_ref = [0.0_f32; 8];
        for br in 0..n_block_rows {
            for k in row_ptr[br] as usize..row_ptr[br + 1] as usize {
                let bc = col_idx[k] as usize * 4;
                for r in 0..4 {
                    for c in 0..4 {
                        y_ref[br * 4 + r] += values[k * 16 + r * 4 + c] * x[bc + c];
                    }
                }
            }
        }
        let res = GpuBlockCsr4::upload_f32(n_block_rows, &row_ptr, &col_idx, &values);
        let mat_f32 = match res {
            Ok(v) => v,
            Err(GpuError::NoAdapter) => return,
            Err(e) => panic!("unexpected GPU error: {e}"),
        };
        let y_f32 = mat_f32.spmv(&x).expect("resident f32 spmv");
        let y_f32_second = mat_f32.spmv(&x).expect("resident f32 spmv reuse");
        let mat_f16 = GpuBlockCsr4::upload_f16_packed(n_block_rows, &row_ptr, &col_idx, &values)
            .expect("upload f16");
        let y_f16 = mat_f16.spmv(&x).expect("resident f16 spmv");
        for i in 0..8 {
            assert!((y_f32[i] - y_ref[i]).abs() < 1e-5, "f32 mismatch at {i}: {} vs {}", y_f32[i], y_ref[i]);
            assert!((y_f32_second[i] - y_ref[i]).abs() < 1e-5, "f32 reuse mismatch at {i}");
            assert!((y_f16[i] - y_ref[i]).abs() < 1e-3, "f16 mismatch at {i}: {} vs {}", y_f16[i], y_ref[i]);
        }
    }
}
