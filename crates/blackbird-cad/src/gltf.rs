// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Clean-room glTF 2.0 / binary GLB importer.
//!
//! Pure Rust, no external crate. Supports:
//! - `.glb` (binary container: JSON chunk first, then BIN chunk)
//! - `.gltf` (JSON with `data:` base64 URIs or sibling relative `.bin` URIs)
//! - Scene node hierarchy: nested nodes, `matrix` or TRS transforms
//!   composed down the tree, several meshes and several primitives per
//!   mesh merged into one validated mesh with transforms applied
//! - Indexed (u8/u16/u32) and non-indexed primitives; TRIANGLES,
//!   TRIANGLE_STRIP and TRIANGLE_FAN modes
//! - Accessors: every glTF component type, interleaved `byteStride`,
//!   `normalized` integer decoding, and sparse accessors
//! - pbrMetallicRoughness factors and alphaMode (recorded in the report)
//!
//! Unsupported features are refused by name, never silently dropped:
//! skins / skinned attributes, animations, morph targets, point/line
//! primitive modes, required extensions other than
//! `KHR_mesh_quantization` (integer POSITION accessors, which the
//! accessor decoder handles), Draco/meshopt-compressed geometry, GPU
//! instancing, non-affine node matrices, and cyclic/shared node graphs.
//! Appearance-only content that geometry import cannot carry (textures,
//! cameras, non-required extensions) is named in the report warnings.
//!
//! All geometry is returned in metres (glTF specifies metres) and goes
//! through the same mandatory validation as every other mesh format.
//! Mirroring transforms (negative determinant) swap triangle winding so
//! outward normals stay outward.

use std::collections::BTreeSet;
use std::path::Path;

use serde_json::Value;

use crate::CadError;

/// Material record extracted from a glTF material (for reporting).
#[derive(Debug, Clone, PartialEq)]
pub struct GltfMaterial {
    pub name: String,
    pub base_color: [f64; 4],
    pub metallic: f64,
    pub roughness: f64,
    pub alpha_mode: String,
}

fn parse_err(path: &Path, msg: impl Into<String>) -> CadError {
    CadError::Parse {
        path: path.display().to_string(),
        message: msg.into(),
    }
}

fn b64_decode(input: &str) -> Result<Vec<u8>, String> {
    let mut table = [255u8; 256];
    let alphabet = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for (i, &c) in alphabet.iter().enumerate() {
        table[c as usize] = i as u8;
    }
    let bytes: Vec<u8> = input.bytes().filter(|b| !b.is_ascii_whitespace()).collect();
    let mut out = Vec::with_capacity(bytes.len() * 3 / 4);
    let mut acc: u32 = 0;
    let mut bits = 0u32;
    for b in bytes {
        if b == b'=' {
            break;
        }
        let v = table[b as usize];
        if v == 255 {
            return Err(format!("invalid base64 byte 0x{b:02x}"));
        }
        acc = (acc << 6) | v as u32;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((acc >> bits) as u8);
        }
    }
    Ok(out)
}

fn percent_decode(uri: &str) -> Result<String, String> {
    let bytes = uri.as_bytes();
    let mut out: Vec<u8> = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' {
            let hex = uri
                .get(i + 1..i + 3)
                .ok_or_else(|| format!("truncated percent escape in buffer uri '{uri}'"))?;
            let v = u8::from_str_radix(hex, 16)
                .map_err(|_| format!("invalid percent escape '%{hex}' in buffer uri '{uri}'"))?;
            out.push(v);
            i += 3;
        } else {
            out.push(bytes[i]);
            i += 1;
        }
    }
    String::from_utf8(out)
        .map_err(|_| format!("buffer uri '{uri}' is not valid UTF-8 after percent-decoding"))
}

fn split_glb(data: &[u8], path: &Path) -> Result<(Value, Vec<u8>), CadError> {
    if data.len() < 12 || &data[0..4] != b"glTF" {
        return Err(parse_err(path, "not a binary GLB: missing 'glTF' magic"));
    }
    let version = u32::from_le_bytes(data[4..8].try_into().unwrap_or([0; 4]));
    if version != 2 {
        return Err(parse_err(
            path,
            format!("unsupported GLB container version {version}; expected 2"),
        ));
    }
    let declared_len = u32::from_le_bytes(data[8..12].try_into().unwrap_or([0; 4])) as usize;
    if declared_len > data.len() {
        return Err(parse_err(
            path,
            format!(
                "GLB header declares {declared_len} bytes but the file has {}",
                data.len()
            ),
        ));
    }
    let data = &data[..declared_len.max(12).min(data.len())];
    let mut json: Option<Value> = None;
    let mut bin: Option<Vec<u8>> = None;
    let mut off = 12usize;
    let mut first = true;
    while off + 8 <= data.len() {
        let len = u32::from_le_bytes(data[off..off + 4].try_into().unwrap()) as usize;
        let kind = &data[off + 4..off + 8];
        let start = off + 8;
        // Per the GLB spec, chunkLength already includes padding bytes.
        let end = start
            .checked_add(len)
            .ok_or_else(|| parse_err(path, "GLB chunk length overflow"))?;
        if end > data.len() {
            return Err(parse_err(path, "GLB chunk extends past end of file"));
        }
        let chunk = &data[start..end];
        if first && kind != b"JSON" {
            return Err(parse_err(path, "first GLB chunk is not the JSON chunk"));
        }
        first = false;
        if kind == b"JSON" {
            if json.is_some() {
                return Err(parse_err(path, "GLB has more than one JSON chunk"));
            }
            let text = std::str::from_utf8(chunk)
                .map_err(|e| parse_err(path, format!("GLB JSON chunk is not UTF-8: {e}")))?;
            json = Some(
                serde_json::from_str(text)
                    .map_err(|e| parse_err(path, format!("GLB JSON parse error: {e}")))?,
            );
        } else if kind == b"BIN\0" {
            if bin.is_some() {
                return Err(parse_err(path, "GLB has more than one BIN chunk"));
            }
            bin = Some(chunk.to_vec());
        }
        // Unknown chunk types are skipped, as the spec requires.
        off = end;
    }
    let json = json.ok_or_else(|| parse_err(path, "GLB has no JSON chunk"))?;
    Ok((json, bin.unwrap_or_default()))
}

fn resolve_buffer(
    gltf: &Value,
    bin: &[u8],
    idx: usize,
    base_dir: &Path,
    path: &Path,
) -> Result<Vec<u8>, CadError> {
    let buffers = gltf["buffers"]
        .as_array()
        .ok_or_else(|| parse_err(path, "glTF has no buffers array"))?;
    let buf = buffers
        .get(idx)
        .ok_or_else(|| parse_err(path, format!("buffer index {idx} out of range")))?;
    let declared = buf["byteLength"].as_u64().map(|n| n as usize);
    let mut bytes = if let Some(uri) = buf["uri"].as_str() {
        if let Some(rest) = uri.strip_prefix("data:") {
            let (meta, payload) = rest
                .split_once(',')
                .ok_or_else(|| parse_err(path, "malformed data URI buffer"))?;
            if !meta.ends_with(";base64") && meta != "base64" {
                return Err(parse_err(
                    path,
                    format!(
                        "buffer {idx}: only base64 data URIs are supported (got 'data:{meta},…')"
                    ),
                ));
            }
            b64_decode(payload).map_err(|e| parse_err(path, format!("buffer {idx} base64: {e}")))?
        } else if uri.contains("://") {
            return Err(parse_err(
                path,
                format!("buffer {idx}: external URI '{uri}' is not fetched; only data URIs and sibling files are supported"),
            ));
        } else {
            let rel = percent_decode(uri).map_err(|e| parse_err(path, e))?;
            let rel_path = Path::new(&rel);
            if rel_path.is_absolute() {
                return Err(parse_err(
                    path,
                    format!("buffer {idx}: absolute buffer uri '{uri}' refused; glTF buffer URIs are relative"),
                ));
            }
            let buf_path = base_dir.join(rel_path);
            std::fs::read(&buf_path).map_err(|e| CadError::Io {
                path: buf_path.display().to_string(),
                source: e,
            })?
        }
    } else if idx == 0 && !bin.is_empty() {
        bin.to_vec()
    } else {
        return Err(parse_err(
            path,
            format!("buffer {idx} has neither uri nor a BIN chunk"),
        ));
    };
    if let Some(declared) = declared {
        if declared > bytes.len() {
            return Err(parse_err(
                path,
                format!(
                    "buffer {idx} declares byteLength {declared} but only {} bytes are present",
                    bytes.len()
                ),
            ));
        }
        // A GLB BIN chunk may be padded past byteLength; the buffer is
        // exactly byteLength long.
        bytes.truncate(declared);
    }
    Ok(bytes)
}

/// Component byte width for a glTF `componentType`, or a named refusal.
fn component_width(comp_type: u32, path: &Path) -> Result<usize, CadError> {
    match comp_type {
        5120 | 5121 => Ok(1),
        5122 | 5123 => Ok(2),
        5125 | 5126 => Ok(4),
        other => Err(parse_err(
            path,
            format!("unsupported accessor componentType {other}"),
        )),
    }
}

fn component_count(type_name: &str, path: &Path) -> Result<usize, CadError> {
    match type_name {
        "SCALAR" => Ok(1),
        "VEC2" => Ok(2),
        "VEC3" => Ok(3),
        "VEC4" => Ok(4),
        "MAT4" => Ok(16),
        other => Err(parse_err(
            path,
            format!("unsupported accessor type '{other}'"),
        )),
    }
}

fn decode_component(buf: &[u8], offset: usize, comp_type: u32, normalized: bool) -> f64 {
    // Callers bounds-check `offset + width` before decoding.
    let raw = match comp_type {
        5120 => buf[offset] as i8 as f64,
        5121 => buf[offset] as f64,
        5122 => i16::from_le_bytes([buf[offset], buf[offset + 1]]) as f64,
        5123 => u16::from_le_bytes([buf[offset], buf[offset + 1]]) as f64,
        5125 => u32::from_le_bytes([
            buf[offset],
            buf[offset + 1],
            buf[offset + 2],
            buf[offset + 3],
        ]) as f64,
        5126 => f32::from_le_bytes([
            buf[offset],
            buf[offset + 1],
            buf[offset + 2],
            buf[offset + 3],
        ]) as f64,
        _ => f64::NAN,
    };
    if !normalized {
        return raw;
    }
    match comp_type {
        5120 => (raw / 127.0).max(-1.0),
        5121 => raw / 255.0,
        5122 => (raw / 32767.0).max(-1.0),
        5123 => raw / 65535.0,
        5125 => raw / 4294967295.0,
        _ => raw,
    }
}

/// Resolve a bufferView to (buffer bytes, view offset, view length),
/// refusing views that run past their buffer.
fn buffer_view<'a>(
    gltf: &Value,
    buffers: &'a [Vec<u8>],
    view_idx: usize,
    path: &Path,
) -> Result<(&'a [u8], usize, usize), CadError> {
    let views = gltf["bufferViews"]
        .as_array()
        .ok_or_else(|| parse_err(path, "no bufferViews"))?;
    let view = views
        .get(view_idx)
        .ok_or_else(|| parse_err(path, format!("bufferView {view_idx} out of range")))?;
    if view["extensions"]["EXT_meshopt_compression"].is_object() {
        return Err(parse_err(
            path,
            format!("bufferView {view_idx} uses EXT_meshopt_compression, which is not supported"),
        ));
    }
    let buf_idx = view["buffer"].as_u64().unwrap_or(0) as usize;
    let buf = buffers
        .get(buf_idx)
        .ok_or_else(|| parse_err(path, format!("buffer {buf_idx} out of range")))?;
    let view_off = view["byteOffset"].as_u64().unwrap_or(0) as usize;
    let view_len = view["byteLength"]
        .as_u64()
        .map(|n| n as usize)
        .unwrap_or_else(|| buf.len().saturating_sub(view_off));
    if view_off
        .checked_add(view_len)
        .is_none_or(|end| end > buf.len())
    {
        return Err(parse_err(
            path,
            format!(
                "bufferView {view_idx} (offset {view_off}, length {view_len}) extends past buffer {buf_idx} ({} bytes)",
                buf.len()
            ),
        ));
    }
    Ok((buf, view_off, view_len))
}

/// Read `count` tightly packed elements from a bufferView (sparse
/// indices/values are always tightly packed).
#[allow(clippy::too_many_arguments)]
fn read_packed(
    gltf: &Value,
    buffers: &[Vec<u8>],
    view_idx: usize,
    byte_offset: usize,
    count: usize,
    comps: usize,
    comp_type: u32,
    normalized: bool,
    what: &str,
    path: &Path,
) -> Result<Vec<f64>, CadError> {
    let width = component_width(comp_type, path)?;
    let elem = comps * width;
    let (buf, view_off, view_len) = buffer_view(gltf, buffers, view_idx, path)?;
    let needed = count
        .checked_mul(elem)
        .and_then(|n| n.checked_add(byte_offset))
        .ok_or_else(|| parse_err(path, format!("{what} size overflow")))?;
    if needed > view_len {
        return Err(parse_err(
            path,
            format!("{what} reads past end of bufferView {view_idx}"),
        ));
    }
    let mut out = Vec::with_capacity(count * comps);
    for i in 0..count {
        for c in 0..comps {
            out.push(decode_component(
                buf,
                view_off + byte_offset + i * elem + c * width,
                comp_type,
                normalized,
            ));
        }
    }
    Ok(out)
}

/// (type, componentType, count) of an accessor, with named refusals for
/// missing fields.
fn accessor_info(gltf: &Value, idx: usize, path: &Path) -> Result<(String, u32, usize), CadError> {
    let accessors = gltf["accessors"]
        .as_array()
        .ok_or_else(|| parse_err(path, "no accessors"))?;
    let acc = accessors
        .get(idx)
        .ok_or_else(|| parse_err(path, format!("accessor {idx} out of range")))?;
    let type_name = acc["type"]
        .as_str()
        .ok_or_else(|| parse_err(path, format!("accessor {idx} has no type")))?
        .to_string();
    let comp_type = acc["componentType"]
        .as_u64()
        .ok_or_else(|| parse_err(path, format!("accessor {idx} has no componentType")))?
        as u32;
    let count = acc["count"]
        .as_u64()
        .ok_or_else(|| parse_err(path, format!("accessor {idx} has no count")))?
        as usize;
    Ok((type_name, comp_type, count))
}

/// Upper bound on decoded accessor elements, so a corrupt count cannot
/// force a multi-gigabyte allocation before any bounds check runs.
const MAX_ACCESSOR_ELEMENTS: usize = 100_000_000;

fn read_accessor(
    gltf: &Value,
    buffers: &[Vec<u8>],
    idx: usize,
    path: &Path,
) -> Result<Vec<f64>, CadError> {
    let accessors = gltf["accessors"]
        .as_array()
        .ok_or_else(|| parse_err(path, "no accessors"))?;
    let acc = accessors
        .get(idx)
        .ok_or_else(|| parse_err(path, format!("accessor {idx} out of range")))?;
    let (type_name, comp_type, count) = accessor_info(gltf, idx, path)?;
    let comps = component_count(&type_name, path)?;
    let width = component_width(comp_type, path)?;
    let elem = comps * width;
    let normalized = acc["normalized"].as_bool().unwrap_or(false);
    if count
        .checked_mul(comps)
        .is_none_or(|n| n > MAX_ACCESSOR_ELEMENTS)
    {
        return Err(parse_err(
            path,
            format!("accessor {idx} count {count} exceeds the {MAX_ACCESSOR_ELEMENTS}-element import limit"),
        ));
    }

    let mut out = if let Some(view_idx) = acc["bufferView"].as_u64() {
        let views = gltf["bufferViews"]
            .as_array()
            .ok_or_else(|| parse_err(path, "no bufferViews"))?;
        let view = views
            .get(view_idx as usize)
            .ok_or_else(|| parse_err(path, format!("bufferView {view_idx} out of range")))?;
        let (buf, view_off, view_len) = buffer_view(gltf, buffers, view_idx as usize, path)?;
        let acc_off = acc["byteOffset"].as_u64().unwrap_or(0) as usize;
        let stride = match view["byteStride"].as_u64() {
            Some(s) => {
                let s = s as usize;
                if s < elem {
                    return Err(parse_err(
                        path,
                        format!(
                            "bufferView {view_idx} byteStride {s} is smaller than the {elem}-byte accessor element"
                        ),
                    ));
                }
                s
            }
            None => elem,
        };
        if count > 0 {
            let needed = (count - 1)
                .checked_mul(stride)
                .and_then(|n| n.checked_add(acc_off))
                .and_then(|n| n.checked_add(elem))
                .ok_or_else(|| parse_err(path, format!("accessor {idx} size overflow")))?;
            if needed > view_len {
                return Err(parse_err(
                    path,
                    format!("accessor {idx} reads past end of bufferView {view_idx}"),
                ));
            }
        }
        let mut vals = Vec::with_capacity(count * comps);
        for i in 0..count {
            let base = view_off + acc_off + i * stride;
            for c in 0..comps {
                vals.push(decode_component(
                    buf,
                    base + c * width,
                    comp_type,
                    normalized,
                ));
            }
        }
        vals
    } else {
        // No bufferView: the spec defines the base values as zeros
        // (meaningful with a sparse override below).
        vec![0.0; count * comps]
    };

    if let Some(sparse) = acc.get("sparse") {
        let sparse_count = sparse["count"]
            .as_u64()
            .ok_or_else(|| parse_err(path, format!("accessor {idx} sparse block has no count")))?
            as usize;
        let indices = &sparse["indices"];
        let values = &sparse["values"];
        let idx_view = indices["bufferView"].as_u64().ok_or_else(|| {
            parse_err(
                path,
                format!("accessor {idx} sparse indices have no bufferView"),
            )
        })? as usize;
        let idx_comp = indices["componentType"].as_u64().ok_or_else(|| {
            parse_err(
                path,
                format!("accessor {idx} sparse indices have no componentType"),
            )
        })? as u32;
        if !matches!(idx_comp, 5121 | 5123 | 5125) {
            return Err(parse_err(
                path,
                format!("accessor {idx} sparse index componentType {idx_comp} is not an unsigned integer type"),
            ));
        }
        let val_view = values["bufferView"].as_u64().ok_or_else(|| {
            parse_err(
                path,
                format!("accessor {idx} sparse values have no bufferView"),
            )
        })? as usize;
        let sparse_indices = read_packed(
            gltf,
            buffers,
            idx_view,
            indices["byteOffset"].as_u64().unwrap_or(0) as usize,
            sparse_count,
            1,
            idx_comp,
            false,
            &format!("accessor {idx} sparse indices"),
            path,
        )?;
        let sparse_values = read_packed(
            gltf,
            buffers,
            val_view,
            values["byteOffset"].as_u64().unwrap_or(0) as usize,
            sparse_count,
            comps,
            comp_type,
            normalized,
            &format!("accessor {idx} sparse values"),
            path,
        )?;
        for (k, &target) in sparse_indices.iter().enumerate() {
            let target = target as usize;
            if target >= count {
                return Err(parse_err(
                    path,
                    format!("accessor {idx} sparse index {target} is outside its count {count}"),
                ));
            }
            out[target * comps..(target + 1) * comps]
                .copy_from_slice(&sparse_values[k * comps..(k + 1) * comps]);
        }
    }
    Ok(out)
}

/// 4x4 column-major matrix helpers (glTF stores column-major arrays).
type Mat4 = [f64; 16];

fn mat_identity() -> Mat4 {
    [
        1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
    ]
}

fn mat_mul(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut m = [0.0; 16];
    for col in 0..4 {
        for row in 0..4 {
            let mut s = 0.0;
            for k in 0..4 {
                s += a[k * 4 + row] * b[col * 4 + k];
            }
            m[col * 4 + row] = s;
        }
    }
    m
}

fn mat_from_trs(t: [f64; 3], r: [f64; 4], s: [f64; 3]) -> Mat4 {
    let (x, y, z, w) = (r[0], r[1], r[2], r[3]);
    let xx = x * x;
    let yy = y * y;
    let zz = z * z;
    let xy = x * y;
    let xz = x * z;
    let yz = y * z;
    let wx = w * x;
    let wy = w * y;
    let wz = w * z;
    [
        (1.0 - 2.0 * (yy + zz)) * s[0],
        (2.0 * (xy + wz)) * s[0],
        (2.0 * (xz - wy)) * s[0],
        0.0,
        (2.0 * (xy - wz)) * s[1],
        (1.0 - 2.0 * (xx + zz)) * s[1],
        (2.0 * (yz + wx)) * s[1],
        0.0,
        (2.0 * (xz + wy)) * s[2],
        (2.0 * (yz - wx)) * s[2],
        (1.0 - 2.0 * (xx + yy)) * s[2],
        0.0,
        t[0],
        t[1],
        t[2],
        1.0,
    ]
}

fn node_array<const N: usize>(
    node: &Value,
    field: &str,
    default: [f64; N],
    node_idx: usize,
    path: &Path,
) -> Result<[f64; N], CadError> {
    match node.get(field) {
        None => Ok(default),
        Some(v) => {
            let arr = v.as_array().ok_or_else(|| {
                parse_err(path, format!("node {node_idx} {field} is not an array"))
            })?;
            if arr.len() != N {
                return Err(parse_err(
                    path,
                    format!(
                        "node {node_idx} {field} has {} components; expected {N}",
                        arr.len()
                    ),
                ));
            }
            let mut out = default;
            for (i, item) in arr.iter().enumerate() {
                let n = item.as_f64().ok_or_else(|| {
                    parse_err(
                        path,
                        format!("node {node_idx} {field}[{i}] is not a number"),
                    )
                })?;
                if !n.is_finite() {
                    return Err(parse_err(
                        path,
                        format!("node {node_idx} {field}[{i}] is not finite"),
                    ));
                }
                out[i] = n;
            }
            Ok(out)
        }
    }
}

fn node_matrix(node: &Value, node_idx: usize, path: &Path) -> Result<Mat4, CadError> {
    if let Some(m) = node.get("matrix") {
        let arr = m
            .as_array()
            .ok_or_else(|| parse_err(path, format!("node {node_idx} matrix is not an array")))?;
        if arr.len() != 16 {
            return Err(parse_err(
                path,
                format!(
                    "node {node_idx} matrix has {} components; expected 16",
                    arr.len()
                ),
            ));
        }
        let mut out = mat_identity();
        for (i, v) in arr.iter().enumerate() {
            let n = v.as_f64().ok_or_else(|| {
                parse_err(path, format!("node {node_idx} matrix[{i}] is not a number"))
            })?;
            if !n.is_finite() {
                return Err(parse_err(
                    path,
                    format!("node {node_idx} matrix[{i}] is not finite"),
                ));
            }
            out[i] = n;
        }
        // Column-major last row must be [0, 0, 0, 1] for an affine
        // transform; a perspective row would silently distort geometry
        // if only the upper 3x4 were applied.
        let last_row = [out[3], out[7], out[11], out[15]];
        if last_row[0].abs() > 1e-6
            || last_row[1].abs() > 1e-6
            || last_row[2].abs() > 1e-6
            || (last_row[3] - 1.0).abs() > 1e-6
        {
            return Err(parse_err(
                path,
                format!(
                    "node {node_idx} matrix is non-affine (last row {last_row:?}); perspective node transforms are not supported"
                ),
            ));
        }
        return Ok(out);
    }
    let t = node_array(node, "translation", [0.0; 3], node_idx, path)?;
    let mut r = node_array(node, "rotation", [0.0, 0.0, 0.0, 1.0], node_idx, path)?;
    let s = node_array(node, "scale", [1.0; 3], node_idx, path)?;
    let norm = (r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3]).sqrt();
    if !norm.is_finite() || norm <= 1e-12 {
        return Err(parse_err(
            path,
            format!("node {node_idx} rotation quaternion has near-zero norm {norm}"),
        ));
    }
    for c in &mut r {
        *c /= norm;
    }
    Ok(mat_from_trs(t, r, s))
}

fn det3(m: &Mat4) -> f64 {
    m[0] * (m[5] * m[10] - m[6] * m[9]) - m[4] * (m[1] * m[10] - m[2] * m[9])
        + m[8] * (m[1] * m[6] - m[2] * m[5])
}

fn transform_point(m: &Mat4, p: [f64; 3]) -> [f64; 3] {
    [
        m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12],
        m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13],
        m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14],
    ]
}

/// Refuse document-level features geometry import cannot honour, and
/// collect warnings for appearance-only content it cannot carry.
fn check_document(gltf: &Value, path: &Path) -> Result<Vec<String>, CadError> {
    let version = gltf["asset"]["version"].as_str().ok_or_else(|| {
        parse_err(
            path,
            "glTF has no asset.version; only glTF 2.0 is supported",
        )
    })?;
    let major: u32 = version
        .split('.')
        .next()
        .and_then(|m| m.parse().ok())
        .unwrap_or(0);
    if major != 2 {
        return Err(parse_err(
            path,
            format!("unsupported glTF asset version '{version}'; only 2.x is supported"),
        ));
    }
    if let Some(required) = gltf["extensionsRequired"].as_array() {
        // KHR_mesh_quantization only relaxes POSITION to integer
        // accessors, which the decoder already handles exactly.
        let unsupported: Vec<&str> = required
            .iter()
            .filter_map(|e| e.as_str())
            .filter(|e| *e != "KHR_mesh_quantization")
            .collect();
        if !unsupported.is_empty() {
            return Err(parse_err(
                path,
                format!(
                    "glTF requires unsupported extension(s): {}",
                    unsupported.join(", ")
                ),
            ));
        }
    }
    if let Some(skins) = gltf["skins"].as_array() {
        if !skins.is_empty() {
            return Err(parse_err(
                path,
                format!(
                    "glTF skins are not supported ({} skin(s) present); skinned geometry would be imported in bind pose only, so it is refused rather than silently flattened",
                    skins.len()
                ),
            ));
        }
    }
    if let Some(animations) = gltf["animations"].as_array() {
        if !animations.is_empty() {
            return Err(parse_err(
                path,
                format!(
                    "glTF animations are not supported ({} animation(s) present); animated node transforms would be silently dropped, so the file is refused",
                    animations.len()
                ),
            ));
        }
    }
    let mut notes = Vec::new();
    if let Some(used) = gltf["extensionsUsed"].as_array() {
        let names: Vec<&str> = used.iter().filter_map(|e| e.as_str()).collect();
        if !names.is_empty() {
            notes.push(format!(
                "glTF extensionsUsed not applied to imported geometry: {}",
                names.join(", ")
            ));
        }
    }
    let texture_count = gltf["textures"].as_array().map_or(0, |a| a.len());
    if texture_count > 0 {
        notes.push(format!(
            "{texture_count} glTF texture(s) not imported; geometry and material factors only"
        ));
    }
    let camera_count = gltf["cameras"].as_array().map_or(0, |a| a.len());
    if camera_count > 0 {
        notes.push(format!("{camera_count} glTF camera(s) not imported"));
    }
    Ok(notes)
}

#[allow(clippy::too_many_arguments)]
fn collect_meshes(
    gltf: &Value,
    buffers: &[Vec<u8>],
    node_idx: usize,
    parent: &Mat4,
    visited: &mut BTreeSet<usize>,
    verts: &mut Vec<[f64; 3]>,
    tris: &mut Vec<[usize; 3]>,
    materials_used: &mut Vec<GltfMaterial>,
    path: &Path,
) -> Result<(), CadError> {
    if !visited.insert(node_idx) {
        return Err(parse_err(
            path,
            format!(
                "node {node_idx} is reached more than once (cycle or shared child); glTF node graphs must be trees"
            ),
        ));
    }
    let nodes = gltf["nodes"]
        .as_array()
        .ok_or_else(|| parse_err(path, "glTF has no nodes"))?;
    let node = nodes
        .get(node_idx)
        .ok_or_else(|| parse_err(path, format!("node {node_idx} out of range")))?;
    if node.get("skin").is_some() {
        return Err(parse_err(
            path,
            format!("node {node_idx} references a skin; skinned meshes are not supported"),
        ));
    }
    if node.get("weights").is_some() {
        return Err(parse_err(
            path,
            format!("node {node_idx} has morph target weights; morph targets are not supported"),
        ));
    }
    if node["extensions"]["EXT_mesh_gpu_instancing"].is_object() {
        return Err(parse_err(
            path,
            format!(
                "node {node_idx} uses EXT_mesh_gpu_instancing, which is not supported; instances would be silently dropped"
            ),
        ));
    }
    let local = node_matrix(node, node_idx, path)?;
    let world = mat_mul(parent, &local);
    let mirrored = det3(&world) < 0.0;
    if let Some(mesh_val) = node.get("mesh") {
        let mesh_idx = mesh_val.as_u64().ok_or_else(|| {
            parse_err(
                path,
                format!("node {node_idx} mesh is not an integer index"),
            )
        })? as usize;
        let meshes = gltf["meshes"]
            .as_array()
            .ok_or_else(|| parse_err(path, "glTF has no meshes"))?;
        let mesh = meshes
            .get(mesh_idx)
            .ok_or_else(|| parse_err(path, format!("mesh {mesh_idx} out of range")))?;
        let prims = mesh["primitives"]
            .as_array()
            .ok_or_else(|| parse_err(path, format!("mesh {mesh_idx} has no primitives")))?;
        for (prim_idx, prim) in prims.iter().enumerate() {
            collect_primitive(
                gltf,
                buffers,
                prim,
                mesh_idx,
                prim_idx,
                &world,
                mirrored,
                verts,
                tris,
                materials_used,
                path,
            )?;
        }
    }
    if let Some(children) = node.get("children") {
        let children = children
            .as_array()
            .ok_or_else(|| parse_err(path, format!("node {node_idx} children is not an array")))?;
        for ch in children {
            let ci = ch.as_u64().ok_or_else(|| {
                parse_err(
                    path,
                    format!("node {node_idx} has a non-integer child index"),
                )
            })? as usize;
            collect_meshes(
                gltf,
                buffers,
                ci,
                &world,
                visited,
                verts,
                tris,
                materials_used,
                path,
            )?;
        }
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn collect_primitive(
    gltf: &Value,
    buffers: &[Vec<u8>],
    prim: &Value,
    mesh_idx: usize,
    prim_idx: usize,
    world: &Mat4,
    mirrored: bool,
    verts: &mut Vec<[f64; 3]>,
    tris: &mut Vec<[usize; 3]>,
    materials_used: &mut Vec<GltfMaterial>,
    path: &Path,
) -> Result<(), CadError> {
    let where_ = format!("mesh {mesh_idx} primitive {prim_idx}");
    if prim["extensions"]["KHR_draco_mesh_compression"].is_object() {
        return Err(parse_err(
            path,
            format!("{where_} uses KHR_draco_mesh_compression, which is not supported"),
        ));
    }
    if let Some(targets) = prim["targets"].as_array() {
        if !targets.is_empty() {
            return Err(parse_err(
                path,
                format!(
                    "{where_} has {} morph target(s); morph targets are not supported",
                    targets.len()
                ),
            ));
        }
    }
    let attrs = &prim["attributes"];
    for skin_attr in ["JOINTS_0", "WEIGHTS_0", "JOINTS_1", "WEIGHTS_1"] {
        if attrs.get(skin_attr).is_some() {
            return Err(parse_err(
                path,
                format!(
                    "{where_} has {skin_attr} skinning attributes; skinned meshes are not supported"
                ),
            ));
        }
    }
    let mode = prim["mode"].as_u64().unwrap_or(4);
    if !(4..=6).contains(&mode) {
        let name = match mode {
            0 => "POINTS",
            1 => "LINES",
            2 => "LINE_LOOP",
            3 => "LINE_STRIP",
            _ => "unknown",
        };
        return Err(parse_err(
            path,
            format!(
                "{where_} has primitive mode {mode} ({name}); only TRIANGLES (4), TRIANGLE_STRIP (5) and TRIANGLE_FAN (6) carry surface geometry"
            ),
        ));
    }
    let pos_idx = attrs["POSITION"]
        .as_u64()
        .ok_or_else(|| parse_err(path, format!("{where_} has no POSITION")))?
        as usize;
    let (pos_type, _, _) = accessor_info(gltf, pos_idx, path)?;
    if pos_type != "VEC3" {
        return Err(parse_err(
            path,
            format!("{where_} POSITION accessor {pos_idx} has type '{pos_type}'; expected VEC3"),
        ));
    }
    let pos = read_accessor(gltf, buffers, pos_idx, path)?;
    let n = pos.len() / 3;
    let base = verts.len();
    for i in 0..n {
        let p = [pos[i * 3], pos[i * 3 + 1], pos[i * 3 + 2]];
        if !p.iter().all(|c| c.is_finite()) {
            return Err(parse_err(
                path,
                format!("{where_} POSITION vertex {i} is not finite: {p:?}"),
            ));
        }
        verts.push(transform_point(world, p));
    }
    if let Some(mat_val) = prim.get("material") {
        let mat_idx = mat_val
            .as_u64()
            .ok_or_else(|| parse_err(path, format!("{where_} material is not an integer index")))?
            as usize;
        let mats = gltf["materials"].as_array().ok_or_else(|| {
            parse_err(
                path,
                format!("{where_} references material {mat_idx} but the file has no materials"),
            )
        })?;
        let mat = mats
            .get(mat_idx)
            .ok_or_else(|| parse_err(path, format!("{where_} material {mat_idx} out of range")))?;
        let pbr = &mat["pbrMetallicRoughness"];
        let bc = pbr["baseColorFactor"].as_array();
        let get = |i: usize, d: f64| {
            bc.and_then(|a| a.get(i))
                .and_then(|v| v.as_f64())
                .unwrap_or(d)
        };
        let rec = GltfMaterial {
            name: mat["name"].as_str().unwrap_or("").to_string(),
            base_color: [get(0, 1.0), get(1, 1.0), get(2, 1.0), get(3, 1.0)],
            metallic: pbr["metallicFactor"].as_f64().unwrap_or(1.0),
            roughness: pbr["roughnessFactor"].as_f64().unwrap_or(1.0),
            alpha_mode: mat["alphaMode"].as_str().unwrap_or("OPAQUE").to_string(),
        };
        if !materials_used.contains(&rec) {
            materials_used.push(rec);
        }
    }
    let sequence: Vec<usize> = if let Some(indices_val) = prim.get("indices") {
        let indices_idx = indices_val
            .as_u64()
            .ok_or_else(|| parse_err(path, format!("{where_} indices is not an integer index")))?
            as usize;
        let (idx_type, idx_comp, _) = accessor_info(gltf, indices_idx, path)?;
        if idx_type != "SCALAR" || !matches!(idx_comp, 5121 | 5123 | 5125) {
            return Err(parse_err(
                path,
                format!(
                    "{where_} index accessor {indices_idx} has type '{idx_type}' componentType {idx_comp}; expected SCALAR unsigned integer (5121/5123/5125)"
                ),
            ));
        }
        read_accessor(gltf, buffers, indices_idx, path)?
            .into_iter()
            .map(|v| v as usize)
            .collect()
    } else {
        (0..n).collect()
    };
    for &i in &sequence {
        if i >= n {
            return Err(parse_err(
                path,
                format!("{where_} triangle index {i} out of vertex range 0..{n}"),
            ));
        }
    }
    let mut push_tri = |a: usize, b: usize, c: usize| {
        if a == b || b == c || a == c {
            // Degenerate strip/fan joints carry no surface.
            return;
        }
        if mirrored {
            tris.push([base + a, base + c, base + b]);
        } else {
            tris.push([base + a, base + b, base + c]);
        }
    };
    match mode {
        4 => {
            if !sequence.len().is_multiple_of(3) {
                return Err(parse_err(
                    path,
                    format!(
                        "{where_} TRIANGLES index count {} is not a multiple of 3",
                        sequence.len()
                    ),
                ));
            }
            for t in sequence.chunks(3) {
                push_tri(t[0], t[1], t[2]);
            }
        }
        5 => {
            if sequence.len() < 3 {
                return Err(parse_err(
                    path,
                    format!(
                        "{where_} TRIANGLE_STRIP has {} vertices; at least 3 required",
                        sequence.len()
                    ),
                ));
            }
            for i in 0..sequence.len() - 2 {
                if i % 2 == 0 {
                    push_tri(sequence[i], sequence[i + 1], sequence[i + 2]);
                } else {
                    push_tri(sequence[i + 1], sequence[i], sequence[i + 2]);
                }
            }
        }
        _ => {
            if sequence.len() < 3 {
                return Err(parse_err(
                    path,
                    format!(
                        "{where_} TRIANGLE_FAN has {} vertices; at least 3 required",
                        sequence.len()
                    ),
                ));
            }
            for i in 1..sequence.len() - 1 {
                push_tri(sequence[0], sequence[i], sequence[i + 1]);
            }
        }
    }
    Ok(())
}

/// Parse a `.glb` or `.gltf` file and return a validated mesh plus the
/// material records found in the file. glTF coordinates are metres.
type GltfRaw = (
    Vec<[f64; 3]>,
    Vec<[usize; 3]>,
    Vec<GltfMaterial>,
    Vec<String>,
);

fn read_gltf_mesh(path: &Path) -> Result<GltfRaw, CadError> {
    let bytes = std::fs::read(path).map_err(|e| CadError::Io {
        path: path.display().to_string(),
        source: e,
    })?;
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let base_dir = path.parent().unwrap_or_else(|| Path::new("."));
    let (gltf, bin) = if ext == "glb" || bytes.starts_with(b"glTF") {
        split_glb(&bytes, path)?
    } else {
        let text = std::str::from_utf8(&bytes)
            .map_err(|e| parse_err(path, format!("gltf is not UTF-8: {e}")))?;
        let v: Value = serde_json::from_str(text)
            .map_err(|e| parse_err(path, format!("gltf JSON parse error: {e}")))?;
        (v, Vec::new())
    };
    let notes = check_document(&gltf, path)?;
    let buffer_count = gltf["buffers"].as_array().map_or(0, |a| a.len());
    let mut buffers = Vec::with_capacity(buffer_count);
    for i in 0..buffer_count {
        buffers.push(resolve_buffer(&gltf, &bin, i, base_dir, path)?);
    }
    let mut verts: Vec<[f64; 3]> = Vec::new();
    let mut tris: Vec<[usize; 3]> = Vec::new();
    let mut materials = Vec::new();
    let parent = mat_identity();
    let roots: Vec<usize> = if let Some(scenes) = gltf["scenes"].as_array() {
        let scene_idx = gltf["scene"].as_u64().unwrap_or(0) as usize;
        let scene = scenes.get(scene_idx).ok_or_else(|| {
            parse_err(
                path,
                format!(
                    "default scene {scene_idx} out of range ({} scene(s))",
                    scenes.len()
                ),
            )
        })?;
        let nodes = scene["nodes"]
            .as_array()
            .ok_or_else(|| parse_err(path, format!("scene {scene_idx} has no nodes array")))?;
        let mut roots = Vec::with_capacity(nodes.len());
        for r in nodes {
            roots.push(r.as_u64().ok_or_else(|| {
                parse_err(
                    path,
                    format!("scene {scene_idx} has a non-integer root node"),
                )
            })? as usize);
        }
        roots
    } else {
        // No scenes: treat every node without a parent as a root.
        let mut roots = Vec::new();
        if let Some(nodes) = gltf["nodes"].as_array() {
            let mut child_set = BTreeSet::new();
            for n in nodes {
                if let Some(ch) = n["children"].as_array() {
                    for c in ch {
                        if let Some(i) = c.as_u64() {
                            child_set.insert(i as usize);
                        }
                    }
                }
            }
            for i in 0..nodes.len() {
                if !child_set.contains(&i) {
                    roots.push(i);
                }
            }
        }
        roots
    };
    let mut visited = BTreeSet::new();
    for ri in roots {
        collect_meshes(
            &gltf,
            &buffers,
            ri,
            &parent,
            &mut visited,
            &mut verts,
            &mut tris,
            &mut materials,
            path,
        )?;
    }
    if verts.is_empty() || tris.is_empty() {
        return Err(parse_err(path, "glTF contains no mesh geometry"));
    }
    Ok((verts, tris, materials, notes))
}

/// Parse a `.glb` or `.gltf` file and return a validated mesh plus the
/// material records found in the file. Coordinates are metres.
pub fn parse_gltf_with_materials(
    path: &Path,
) -> Result<(crate::ValidatedMesh, Vec<GltfMaterial>), CadError> {
    let (verts, tris, materials, notes) = read_gltf_mesh(path)?;
    let raw = crate::RawMesh {
        vertices: verts,
        triangles: tris,
        notes,
    };
    let mesh = crate::validate_generated(
        path.file_stem().and_then(|s| s.to_str()).unwrap_or("gltf"),
        &serde_json::json!({ "format": "gltf", "source": path.display().to_string(), "materials": materials.len() }),
        raw,
    )?;
    Ok((mesh, materials))
}

/// Parse a `.glb` or `.gltf` file into a validated mesh. Units are the
/// glTF-specified metres; material factors are available through
/// [`parse_gltf_with_materials`].
pub(crate) fn parse_gltf_raw(path: &Path, _raw_bytes: &[u8]) -> Result<crate::RawMesh, CadError> {
    let (verts, tris, _materials, notes) = read_gltf_mesh(path)?;
    Ok(crate::RawMesh {
        vertices: verts,
        triangles: tris,
        notes,
    })
}

pub fn parse_gltf(path: &Path) -> Result<crate::ValidatedMesh, CadError> {
    parse_gltf_with_materials(path).map(|(m, _)| m)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn build_glb(json: &str, bin: &[u8]) -> Vec<u8> {
        let json_bytes = json.as_bytes();
        let json_pad = (4 - json_bytes.len() % 4) % 4;
        let bin_pad = (4 - bin.len() % 4) % 4;
        let total = 12 + 8 + json_bytes.len() + json_pad + 8 + bin.len() + bin_pad;
        let mut out = Vec::with_capacity(total);
        out.extend_from_slice(b"glTF");
        out.extend_from_slice(&2u32.to_le_bytes());
        out.extend_from_slice(&(total as u32).to_le_bytes());
        out.extend_from_slice(&((json_bytes.len() + json_pad) as u32).to_le_bytes());
        out.extend_from_slice(b"JSON");
        out.extend_from_slice(json_bytes);
        out.extend(std::iter::repeat_n(b' ', json_pad));
        out.extend_from_slice(&((bin.len() + bin_pad) as u32).to_le_bytes());
        out.extend_from_slice(b"BIN\0");
        out.extend_from_slice(bin);
        out.extend(std::iter::repeat_n(0u8, bin_pad));
        out
    }

    fn tetra_bin() -> Vec<u8> {
        let mut bin = Vec::new();
        for p in [
            [0.0f32, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ] {
            for c in p {
                bin.extend_from_slice(&c.to_le_bytes());
            }
        }
        for i in [0u32, 2, 1, 0, 1, 3, 1, 2, 3, 0, 3, 2] {
            bin.extend_from_slice(&i.to_le_bytes());
        }
        bin
    }

    fn tri_json(with_material: bool) -> String {
        let mat = if with_material {
            r#","materials":[{"name":"glass","pbrMetallicRoughness":{"baseColorFactor":[0.2,0.4,0.6,0.5],"metallicFactor":0.1,"roughnessFactor":0.3},"alphaMode":"BLEND"}]"#
        } else {
            ""
        };
        let prim_mat = if with_material {
            r#","material":0"#
        } else {
            ""
        };
        format!(
            r#"{{"asset":{{"version":"2.0"}},"buffers":[{{"byteLength":96}}],"bufferViews":[{{"buffer":0,"byteOffset":0,"byteLength":48}},{{"buffer":0,"byteOffset":48,"byteLength":48}}],"accessors":[{{"bufferView":0,"componentType":5126,"count":4,"type":"VEC3"}},{{"bufferView":1,"componentType":5125,"count":12,"type":"SCALAR"}}],"meshes":[{{"primitives":[{{"attributes":{{"POSITION":0}},"indices":1{prim_mat}}}]}}],"nodes":[{{"mesh":0}}],"scenes":[{{"nodes":[0]}}],"scene":0{mat}}}"#
        )
    }

    fn write_temp_glb(name: &str, json: &str, bin: &[u8]) -> std::path::PathBuf {
        let path = std::env::temp_dir().join(format!("bb_gltf_{name}_{}.glb", std::process::id()));
        std::fs::write(&path, build_glb(json, bin)).unwrap();
        path
    }

    fn assert_vertex_present(verts: &[[f64; 3]], want: [f64; 3]) {
        assert!(
            verts
                .iter()
                .any(|v| (0..3).all(|k| (v[k] - want[k]).abs() < 1e-9)),
            "vertex {want:?} not in {verts:?}"
        );
    }

    fn assert_bbox(mesh: &crate::ValidatedMesh, min: [f64; 3], max: [f64; 3]) {
        for k in 0..3 {
            assert!(
                (mesh.report.bbox_min_m[k] - min[k]).abs() < 1e-9,
                "bbox min[{k}] {} != {}",
                mesh.report.bbox_min_m[k],
                min[k]
            );
            assert!(
                (mesh.report.bbox_max_m[k] - max[k]).abs() < 1e-9,
                "bbox max[{k}] {} != {}",
                mesh.report.bbox_max_m[k],
                max[k]
            );
        }
    }

    #[test]
    fn glb_round_trip_reads_geometry_and_material() {
        let path = std::env::temp_dir().join(format!("bb_gltf_test_{}.glb", std::process::id()));
        let bytes = build_glb(&tri_json(true), &tetra_bin());
        std::fs::write(&path, &bytes).unwrap();
        let (mesh, mats) = parse_gltf_with_materials(&path).unwrap();
        let _ = std::fs::remove_file(&path);
        assert_eq!(mesh.triangles.len(), 4);
        assert_eq!(mesh.vertices_m.len(), 4);
        assert_eq!(mats.len(), 1);
        assert_eq!(mats[0].name, "glass");
        assert_eq!(mats[0].alpha_mode, "BLEND");
        assert!((mats[0].base_color[3] - 0.5).abs() < 1e-12);
        assert!((mats[0].metallic - 0.1).abs() < 1e-12);
        assert!((mats[0].roughness - 0.3).abs() < 1e-12);
    }

    #[test]
    fn gltf_without_mesh_geometry_is_refused() {
        let path = std::env::temp_dir().join(format!("bb_gltf_empty_{}.glb", std::process::id()));
        let json = r#"{"asset":{"version":"2.0"},"nodes":[]}"#;
        let bytes = build_glb(json, &[]);
        std::fs::write(&path, &bytes).unwrap();
        let err = parse_gltf(&path).unwrap_err();
        let _ = std::fs::remove_file(&path);
        assert!(err.to_string().contains("no mesh geometry"), "{err}");
    }

    /// Gate: nested TRS root (translate + 90° Z rotation + non-uniform
    /// scale) over two child meshes — one indexed u16, one with a
    /// non-indexed primitive plus an indexed u32 primitive under a
    /// `matrix` node — merges with analytic positions, bounds, volume.
    ///
    /// Root maps p -> (10 - y, 2x, z), |det| = 2, so the unit tetra
    /// (V = 1/6) becomes V = 1/3. The matrix child first maps
    /// p -> 0.5p + (0,3,0), giving (7 - 0.5y, x, 0.5z) and
    /// V = 2 * 0.125 / 6 = 1/24 per primitive, two primitives = 1/12.
    /// Total V = 1/3 + 1/12 = 5/12.
    #[test]
    fn hierarchical_glb_nested_transforms_two_meshes_match_analytic() {
        let tetra: [[f32; 3]; 4] = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        let faces: [usize; 12] = [0, 2, 1, 0, 1, 3, 1, 2, 3, 0, 3, 2];
        let mut bin: Vec<u8> = Vec::new();
        // posA @0 (48), idxA u16 @48 (24), posB non-indexed @72 (144),
        // posC @216 (48), idxC u32 @264 (48). Total 312.
        for p in tetra {
            for c in p {
                bin.extend_from_slice(&c.to_le_bytes());
            }
        }
        for i in faces {
            bin.extend_from_slice(&(i as u16).to_le_bytes());
        }
        for i in faces {
            for c in tetra[i] {
                bin.extend_from_slice(&c.to_le_bytes());
            }
        }
        for p in tetra {
            for c in p {
                bin.extend_from_slice(&c.to_le_bytes());
            }
        }
        for i in faces {
            bin.extend_from_slice(&(i as u32).to_le_bytes());
        }
        assert_eq!(bin.len(), 312);
        let json = r#"{
          "asset":{"version":"2.0"},
          "buffers":[{"byteLength":312}],
          "bufferViews":[
            {"buffer":0,"byteOffset":0,"byteLength":48},
            {"buffer":0,"byteOffset":48,"byteLength":24},
            {"buffer":0,"byteOffset":72,"byteLength":144},
            {"buffer":0,"byteOffset":216,"byteLength":48},
            {"buffer":0,"byteOffset":264,"byteLength":48}],
          "accessors":[
            {"bufferView":0,"componentType":5126,"count":4,"type":"VEC3"},
            {"bufferView":1,"componentType":5123,"count":12,"type":"SCALAR"},
            {"bufferView":2,"componentType":5126,"count":12,"type":"VEC3"},
            {"bufferView":3,"componentType":5126,"count":4,"type":"VEC3"},
            {"bufferView":4,"componentType":5125,"count":12,"type":"SCALAR"}],
          "meshes":[
            {"primitives":[{"attributes":{"POSITION":0},"indices":1}]},
            {"primitives":[
              {"attributes":{"POSITION":2}},
              {"attributes":{"POSITION":3},"indices":4}]}],
          "nodes":[
            {"translation":[10,0,0],
             "rotation":[0,0,0.7071067811865476,0.7071067811865476],
             "scale":[2,1,1],"children":[1,2]},
            {"mesh":0},
            {"matrix":[0.5,0,0,0, 0,0.5,0,0, 0,0,0.5,0, 0,3,0,1],"mesh":1}],
          "scenes":[{"nodes":[0]}],"scene":0}"#;
        let path = write_temp_glb("hier", json, &bin);
        let mesh = parse_gltf(&path).unwrap();
        let _ = std::fs::remove_file(&path);
        assert_eq!(mesh.vertices_m.len(), 20, "4 + 12 + 4 merged vertices");
        assert_eq!(mesh.triangles.len(), 12, "4 + 4 + 4 merged triangles");
        assert_bbox(&mesh, [6.5, 0.0, 0.0], [10.0, 2.0, 1.0]);
        assert!(
            (mesh.report.volume_m3 - 5.0 / 12.0).abs() < 1e-9,
            "volume {} != 5/12",
            mesh.report.volume_m3
        );
        assert!(!mesh.report.normals_auto_flipped);
        // Mesh 0 under the TRS root.
        assert_vertex_present(&mesh.vertices_m, [10.0, 0.0, 0.0]);
        assert_vertex_present(&mesh.vertices_m, [10.0, 2.0, 0.0]);
        assert_vertex_present(&mesh.vertices_m, [9.0, 0.0, 0.0]);
        assert_vertex_present(&mesh.vertices_m, [10.0, 0.0, 1.0]);
        // Mesh 1 under the matrix child of the TRS root.
        assert_vertex_present(&mesh.vertices_m, [7.0, 0.0, 0.0]);
        assert_vertex_present(&mesh.vertices_m, [7.0, 1.0, 0.0]);
        assert_vertex_present(&mesh.vertices_m, [6.5, 0.0, 0.0]);
        assert_vertex_present(&mesh.vertices_m, [7.0, 0.0, 0.5]);
    }

    /// A mirroring node (negative determinant) keeps outward winding:
    /// signed volume stays positive without the validator's auto-flip.
    #[test]
    fn mirrored_node_keeps_outward_winding() {
        let mut doc: Value = serde_json::from_str(&tri_json(false)).unwrap();
        doc["nodes"][0]["scale"] = serde_json::json!([-1.0, 1.0, 1.0]);
        let path = write_temp_glb("mirror", &doc.to_string(), &tetra_bin());
        let mesh = parse_gltf(&path).unwrap();
        let _ = std::fs::remove_file(&path);
        assert_bbox(&mesh, [-1.0, 0.0, 0.0], [0.0, 1.0, 1.0]);
        assert!((mesh.report.volume_m3 - 1.0 / 6.0).abs() < 1e-12);
        assert!(!mesh.report.normals_auto_flipped);
        assert_vertex_present(&mesh.vertices_m, [-1.0, 0.0, 0.0]);
    }

    /// TRIANGLE_STRIP with interleaved POSITION/NORMAL (byteStride)
    /// and u8 indices, plus a TRIANGLE_FAN mesh, merge correctly.
    #[test]
    fn strip_fan_interleaved_and_u8_indices_import() {
        let mut bin: Vec<u8> = Vec::new();
        // Interleaved pos+normal @0 (96), u8 strip indices @96 (4),
        // fan positions @100 (48), u16 fan indices @148 (8). Total 156.
        for p in [
            [0.0f32, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ] {
            for c in p {
                bin.extend_from_slice(&c.to_le_bytes());
            }
            for c in [0.0f32, 0.0, 1.0] {
                bin.extend_from_slice(&c.to_le_bytes());
            }
        }
        bin.extend_from_slice(&[0u8, 1, 2, 3]);
        for p in [
            [2.0f32, 0.0, 0.0],
            [3.0, 0.0, 0.0],
            [3.0, 1.0, 0.0],
            [2.0, 1.0, 0.0],
        ] {
            for c in p {
                bin.extend_from_slice(&c.to_le_bytes());
            }
        }
        for i in [0u16, 1, 2, 3] {
            bin.extend_from_slice(&i.to_le_bytes());
        }
        assert_eq!(bin.len(), 156);
        let json = r#"{
          "asset":{"version":"2.0"},
          "buffers":[{"byteLength":156}],
          "bufferViews":[
            {"buffer":0,"byteOffset":0,"byteLength":96,"byteStride":24},
            {"buffer":0,"byteOffset":96,"byteLength":4},
            {"buffer":0,"byteOffset":100,"byteLength":48},
            {"buffer":0,"byteOffset":148,"byteLength":8}],
          "accessors":[
            {"bufferView":0,"componentType":5126,"count":4,"type":"VEC3"},
            {"bufferView":0,"byteOffset":12,"componentType":5126,"count":4,"type":"VEC3"},
            {"bufferView":1,"componentType":5121,"count":4,"type":"SCALAR"},
            {"bufferView":2,"componentType":5126,"count":4,"type":"VEC3"},
            {"bufferView":3,"componentType":5123,"count":4,"type":"SCALAR"}],
          "meshes":[
            {"primitives":[{"attributes":{"POSITION":0,"NORMAL":1},"indices":2,"mode":5}]},
            {"primitives":[{"attributes":{"POSITION":3},"indices":4,"mode":6}]}],
          "nodes":[{"mesh":0},{"mesh":1}],
          "scenes":[{"nodes":[0,1]}],"scene":0}"#;
        let path = write_temp_glb("stripfan", json, &bin);
        let mesh = parse_gltf(&path).unwrap();
        let _ = std::fs::remove_file(&path);
        assert_eq!(mesh.vertices_m.len(), 8);
        assert_eq!(mesh.triangles.len(), 4, "2 strip + 2 fan triangles");
        assert_bbox(&mesh, [0.0, 0.0, 0.0], [3.0, 1.0, 0.0]);
        // Strip winding: (0,1,2) then (2,1,3) — both CCW seen from +Z.
        assert_eq!(mesh.triangles[0], [0, 1, 2]);
        assert_eq!(mesh.triangles[1], [2, 1, 3]);
        assert_eq!(mesh.triangles[2], [4, 5, 6]);
        assert_eq!(mesh.triangles[3], [4, 6, 7]);
    }

    /// Sparse accessor: base tetra with vertex 3 zeroed in the buffer,
    /// overridden to (0,0,2) by the sparse block. V = 2/6 = 1/3.
    #[test]
    fn sparse_accessor_override_imports() {
        let mut bin: Vec<u8> = Vec::new();
        // pos @0 (48), u32 indices @48 (48), sparse u16 index @96 (2,
        // padded to 100), sparse f32 value @100 (12). Total 112.
        for p in [
            [0.0f32, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0],
        ] {
            for c in p {
                bin.extend_from_slice(&c.to_le_bytes());
            }
        }
        for i in [0u32, 2, 1, 0, 1, 3, 1, 2, 3, 0, 3, 2] {
            bin.extend_from_slice(&i.to_le_bytes());
        }
        bin.extend_from_slice(&3u16.to_le_bytes());
        bin.extend_from_slice(&[0u8, 0]);
        for c in [0.0f32, 0.0, 2.0] {
            bin.extend_from_slice(&c.to_le_bytes());
        }
        assert_eq!(bin.len(), 112);
        let json = r#"{
          "asset":{"version":"2.0"},
          "buffers":[{"byteLength":112}],
          "bufferViews":[
            {"buffer":0,"byteOffset":0,"byteLength":48},
            {"buffer":0,"byteOffset":48,"byteLength":48},
            {"buffer":0,"byteOffset":96,"byteLength":2},
            {"buffer":0,"byteOffset":100,"byteLength":12}],
          "accessors":[
            {"bufferView":0,"componentType":5126,"count":4,"type":"VEC3",
             "sparse":{"count":1,
               "indices":{"bufferView":2,"byteOffset":0,"componentType":5123},
               "values":{"bufferView":3,"byteOffset":0}}},
            {"bufferView":1,"componentType":5125,"count":12,"type":"SCALAR"}],
          "meshes":[{"primitives":[{"attributes":{"POSITION":0},"indices":1}]}],
          "nodes":[{"mesh":0}],
          "scenes":[{"nodes":[0]}],"scene":0}"#;
        let path = write_temp_glb("sparse", json, &bin);
        let mesh = parse_gltf(&path).unwrap();
        let _ = std::fs::remove_file(&path);
        assert_vertex_present(&mesh.vertices_m, [0.0, 0.0, 2.0]);
        assert!((mesh.report.volume_m3 - 1.0 / 3.0).abs() < 1e-12);
        assert_bbox(&mesh, [0.0, 0.0, 0.0], [1.0, 1.0, 2.0]);
    }

    /// Normalized u16 POSITION (65535 -> 1.0) under the allowed
    /// KHR_mesh_quantization required extension.
    #[test]
    fn normalized_integer_positions_import() {
        let mut bin: Vec<u8> = Vec::new();
        // pos u16 @0 (24), indices u16 @24 (24). Total 48.
        for p in [[0u16, 0, 0], [65535, 0, 0], [0, 65535, 0], [0, 0, 65535]] {
            for c in p {
                bin.extend_from_slice(&c.to_le_bytes());
            }
        }
        for i in [0u16, 2, 1, 0, 1, 3, 1, 2, 3, 0, 3, 2] {
            bin.extend_from_slice(&i.to_le_bytes());
        }
        let json = r#"{
          "asset":{"version":"2.0"},
          "extensionsUsed":["KHR_mesh_quantization"],
          "extensionsRequired":["KHR_mesh_quantization"],
          "buffers":[{"byteLength":48}],
          "bufferViews":[
            {"buffer":0,"byteOffset":0,"byteLength":24},
            {"buffer":0,"byteOffset":24,"byteLength":24}],
          "accessors":[
            {"bufferView":0,"componentType":5123,"count":4,"type":"VEC3","normalized":true},
            {"bufferView":1,"componentType":5123,"count":12,"type":"SCALAR"}],
          "meshes":[{"primitives":[{"attributes":{"POSITION":0},"indices":1}]}],
          "nodes":[{"mesh":0}],
          "scenes":[{"nodes":[0]}],"scene":0}"#;
        let path = write_temp_glb("normalized", json, &bin);
        let mesh = parse_gltf(&path).unwrap();
        let _ = std::fs::remove_file(&path);
        assert!((mesh.report.volume_m3 - 1.0 / 6.0).abs() < 1e-12);
        assert_bbox(&mesh, [0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
    }

    /// Text `.gltf` with a base64 data-URI buffer and with a sibling
    /// `.bin` buffer both import the same tetra.
    #[test]
    fn text_gltf_data_uri_and_sibling_bin_import() {
        fn b64_encode(data: &[u8]) -> String {
            let alphabet = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
            let mut out = String::new();
            for chunk in data.chunks(3) {
                let b = [
                    chunk[0],
                    *chunk.get(1).unwrap_or(&0),
                    *chunk.get(2).unwrap_or(&0),
                ];
                let n = ((b[0] as u32) << 16) | ((b[1] as u32) << 8) | b[2] as u32;
                out.push(alphabet[(n >> 18) as usize & 63] as char);
                out.push(alphabet[(n >> 12) as usize & 63] as char);
                out.push(if chunk.len() > 1 {
                    alphabet[(n >> 6) as usize & 63] as char
                } else {
                    '='
                });
                out.push(if chunk.len() > 2 {
                    alphabet[n as usize & 63] as char
                } else {
                    '='
                });
            }
            out
        }
        let dir = std::env::temp_dir().join(format!("bb_gltf_text_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let bin = tetra_bin();
        let base: Value = serde_json::from_str(&tri_json(false)).unwrap();

        let mut doc = base.clone();
        doc["buffers"][0]["uri"] = Value::from(format!(
            "data:application/octet-stream;base64,{}",
            b64_encode(&bin)
        ));
        let data_path = dir.join("data_uri.gltf");
        std::fs::write(&data_path, doc.to_string()).unwrap();
        let mesh = parse_gltf(&data_path).unwrap();
        assert!((mesh.report.volume_m3 - 1.0 / 6.0).abs() < 1e-12);

        let mut doc = base;
        doc["buffers"][0]["uri"] = Value::from("tetra%20buffer.bin");
        std::fs::write(dir.join("tetra buffer.bin"), &bin).unwrap();
        let sibling_path = dir.join("sibling.gltf");
        std::fs::write(&sibling_path, doc.to_string()).unwrap();
        let mesh = parse_gltf(&sibling_path).unwrap();
        assert!((mesh.report.volume_m3 - 1.0 / 6.0).abs() < 1e-12);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Unsupported features are refused by name, never silently dropped.
    #[test]
    fn unsupported_features_are_refused_by_name() {
        let base: Value = serde_json::from_str(&tri_json(false)).unwrap();
        let cases: Vec<(&str, Value, &str)> = {
            let mut v: Vec<(&str, Value, &str)> = Vec::new();
            let mut doc = base.clone();
            doc["skins"] = serde_json::json!([{"joints": [0]}]);
            v.push(("skins", doc, "skins are not supported"));
            let mut doc = base.clone();
            doc["animations"] = serde_json::json!([{"channels": [], "samplers": []}]);
            v.push(("animations", doc, "animations are not supported"));
            let mut doc = base.clone();
            doc["extensionsRequired"] = serde_json::json!(["KHR_draco_mesh_compression"]);
            v.push(("draco_required", doc, "KHR_draco_mesh_compression"));
            let mut doc = base.clone();
            doc["meshes"][0]["primitives"][0]["extensions"] =
                serde_json::json!({"KHR_draco_mesh_compression": {"bufferView": 0}});
            v.push(("draco_prim", doc, "KHR_draco_mesh_compression"));
            let mut doc = base.clone();
            doc["meshes"][0]["primitives"][0]["targets"] = serde_json::json!([{"POSITION": 0}]);
            v.push(("morph", doc, "morph target"));
            let mut doc = base.clone();
            doc["meshes"][0]["primitives"][0]["mode"] = serde_json::json!(1);
            v.push(("lines", doc, "LINES"));
            let mut doc = base.clone();
            doc["meshes"][0]["primitives"][0]["attributes"]["JOINTS_0"] = serde_json::json!(1);
            v.push(("joints", doc, "JOINTS_0"));
            let mut doc = base.clone();
            doc["nodes"][0]["skin"] = serde_json::json!(0);
            v.push(("node_skin", doc, "skin"));
            let mut doc = base.clone();
            doc["nodes"][0]["children"] = serde_json::json!([0]);
            v.push(("cycle", doc, "cycle"));
            let mut doc = base.clone();
            doc["nodes"][0]["extensions"] =
                serde_json::json!({"EXT_mesh_gpu_instancing": {"attributes": {}}});
            v.push(("instancing", doc, "EXT_mesh_gpu_instancing"));
            let mut doc = base.clone();
            let mut matrix = vec![0.0; 16];
            matrix[0] = 1.0;
            matrix[5] = 1.0;
            matrix[10] = 1.0;
            matrix[11] = 0.5; // perspective last row
            matrix[15] = 1.0;
            doc["nodes"][0]["matrix"] = serde_json::json!(matrix);
            v.push(("perspective", doc, "non-affine"));
            let mut doc = base.clone();
            doc["asset"]["version"] = serde_json::json!("1.0");
            v.push(("version", doc, "asset version '1.0'"));
            let mut doc = base;
            doc["bufferViews"][0]["extensions"] =
                serde_json::json!({"EXT_meshopt_compression": {"buffer": 0}});
            v.push(("meshopt", doc, "EXT_meshopt_compression"));
            v
        };
        for (name, doc, needle) in cases {
            let path = write_temp_glb(&format!("refuse_{name}"), &doc.to_string(), &tetra_bin());
            let err = parse_gltf(&path).unwrap_err();
            let _ = std::fs::remove_file(&path);
            assert!(
                err.to_string().contains(needle),
                "case {name}: error '{err}' does not name '{needle}'"
            );
        }
    }

    /// Gate: the vehicle GLB export (drone + airplane, one mesh/node
    /// per part) re-imports with identical triangle/vertex counts and
    /// matching bounds and total signed volume (f32 export tolerance).
    #[test]
    fn vehicle_glb_export_reimports_with_matching_bounds() {
        use crate::vehicles::{
            build_airplane, build_drone, write_vehicle_glb, AirplaneParams, DroneParams,
            VehicleAppearance,
        };
        let dir = std::env::temp_dir().join(format!("bb_gltf_vehicle_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let cases: Vec<(&str, Vec<crate::vehicles::VehiclePart>)> = vec![
            ("drone", build_drone(&DroneParams::default()).unwrap()),
            (
                "airplane",
                build_airplane(&AirplaneParams::default()).unwrap(),
            ),
        ];
        for (name, parts) in cases {
            let path = dir.join(format!("{name}.glb"));
            write_vehicle_glb(&path, &parts, &|_name| {
                Some(VehicleAppearance::opaque([0.8, 0.8, 0.8], 0.5))
            })
            .unwrap();
            let (mesh, mats) = parse_gltf_with_materials(&path).unwrap();
            let want_tris: usize = parts.iter().map(|p| p.mesh.triangles.len()).sum();
            let want_verts: usize = parts.iter().map(|p| p.mesh.vertices_m.len()).sum();
            assert_eq!(mesh.triangles.len(), want_tris, "{name} triangle count");
            assert_eq!(mesh.vertices_m.len(), want_verts, "{name} vertex count");
            assert!(!mats.is_empty(), "{name} materials re-imported");
            let mut min = [f64::INFINITY; 3];
            let mut max = [f64::NEG_INFINITY; 3];
            let mut volume = 0.0;
            for part in &parts {
                for k in 0..3 {
                    min[k] = min[k].min(part.mesh.report.bbox_min_m[k]);
                    max[k] = max[k].max(part.mesh.report.bbox_max_m[k]);
                }
                volume += part.mesh.report.volume_m3;
            }
            for k in 0..3 {
                assert!(
                    (mesh.report.bbox_min_m[k] - min[k]).abs() < 1e-5,
                    "{name} bbox min[{k}] {} vs parts {min:?}",
                    mesh.report.bbox_min_m[k]
                );
                assert!(
                    (mesh.report.bbox_max_m[k] - max[k]).abs() < 1e-5,
                    "{name} bbox max[{k}] {} vs parts {max:?}",
                    mesh.report.bbox_max_m[k]
                );
            }
            assert!(
                (mesh.report.volume_m3 - volume).abs() < 1e-4 * volume.abs().max(1.0),
                "{name} volume {} vs parts sum {volume}",
                mesh.report.volume_m3
            );
        }
        let _ = std::fs::remove_dir_all(&dir);
    }
}
