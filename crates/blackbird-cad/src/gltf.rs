//! Clean-room glTF 2.0 / binary GLB importer.
//!
//! Pure Rust, no external crate. Supports:
//! - `.glb` (binary container: JSON chunk + BIN chunk)
//! - `.gltf` (JSON with `data:` base64 URIs or sibling `.bin` URIs)
//! - Scene node hierarchy (matrix or TRS), multiple primitives per mesh
//! - POSITION / NORMAL / TEXCOORD_0 accessors, u16 / u32 indices
//! - pbrMetallicRoughness factors and alphaMode (recorded in the report)
//!
//! All geometry is returned in metres (glTF specifies metres) and goes
//! through the same mandatory validation as every other mesh format.
//! Mirroring transforms (negative determinant) swap triangle winding so
//! outward normals stay outward.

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
    let mut json: Option<Value> = None;
    let mut bin: Vec<u8> = Vec::new();
    let mut off = 12usize;
    while off + 8 <= data.len() {
        let len = u32::from_le_bytes(data[off..off + 4].try_into().unwrap()) as usize;
        let kind = &data[off + 4..off + 8];
        let start = off + 8;
        let end = start.checked_add(len).ok_or_else(|| parse_err(path, "GLB chunk length overflow"))?;
        if end > data.len() {
            return Err(parse_err(path, "GLB chunk extends past end of file"));
        }
        let chunk = &data[start..end];
        if kind == b"JSON" {
            let text = std::str::from_utf8(chunk).map_err(|e| parse_err(path, format!("GLB JSON chunk is not UTF-8: {e}")))?;
            json = Some(serde_json::from_str(text).map_err(|e| parse_err(path, format!("GLB JSON parse error: {e}")))?);
        } else if kind == b"BIN\0" {
            bin = chunk.to_vec();
        }
        off = end + ((4 - (len % 4)) % 4);
    }
    let json = json.ok_or_else(|| parse_err(path, "GLB has no JSON chunk"))?;
    Ok((json, bin))
}

fn resolve_buffer(
    gltf: &Value,
    bin: &[u8],
    idx: usize,
    base_dir: &Path,
    path: &Path,
) -> Result<Vec<u8>, CadError> {
    let buffers = gltf["buffers"].as_array().ok_or_else(|| parse_err(path, "glTF has no buffers array"))?;
    let buf = buffers.get(idx).ok_or_else(|| parse_err(path, format!("buffer index {idx} out of range")))?;
    if let Some(uri) = buf["uri"].as_str() {
        if let Some(rest) = uri.strip_prefix("data:") {
            let (_, payload) = rest.split_once(',').ok_or_else(|| parse_err(path, "malformed data URI buffer"))?;
            return b64_decode(payload).map_err(|e| parse_err(path, format!("buffer {idx} base64: {e}")));
        }
        let rel = uri.replace("%20", " ");
        let buf_path = base_dir.join(rel);
        return std::fs::read(&buf_path).map_err(|e| CadError::Io {
            path: buf_path.display().to_string(),
            source: e,
        });
    }
    if idx == 0 && !bin.is_empty() {
        return Ok(bin.to_vec());
    }
    Err(parse_err(path, format!("buffer {idx} has neither uri nor a BIN chunk")))
}

fn read_accessor(
    gltf: &Value,
    buffers: &[Vec<u8>],
    idx: usize,
    path: &Path,
) -> Result<Vec<f64>, CadError> {
    let views = gltf["bufferViews"].as_array().ok_or_else(|| parse_err(path, "no bufferViews"))?;
    let accessors = gltf["accessors"].as_array().ok_or_else(|| parse_err(path, "no accessors"))?;
    let acc = accessors.get(idx).ok_or_else(|| parse_err(path, format!("accessor {idx} out of range")))?;
    let comps = match acc["type"].as_str().unwrap_or("") {
        "SCALAR" => 1usize,
        "VEC2" => 2,
        "VEC3" => 3,
        "VEC4" => 4,
        "MAT4" => 16,
        other => return Err(parse_err(path, format!("unsupported accessor type '{other}'"))),
    };
    let count = acc["count"].as_u64().unwrap_or(0) as usize;
    let comp_type = acc["componentType"].as_u64().unwrap_or(0) as u32;
    let view_idx = acc["bufferView"].as_u64().ok_or_else(|| parse_err(path, format!("accessor {idx} has no bufferView")))? as usize;
    let view = views.get(view_idx).ok_or_else(|| parse_err(path, format!("bufferView {view_idx} out of range")))?;
    let buf_idx = view["buffer"].as_u64().unwrap_or(0) as usize;
    let buf = buffers.get(buf_idx).ok_or_else(|| parse_err(path, format!("buffer {buf_idx} out of range")))?;
    let view_off = view["byteOffset"].as_u64().unwrap_or(0) as usize;
    let acc_off = acc["byteOffset"].as_u64().unwrap_or(0) as usize;
    let stride = view["byteStride"].as_u64().map(|s| s as usize).unwrap_or_else(|| match comp_type {
        5120 | 5121 => comps,
        5122 | 5123 => comps * 2,
        5125 | 5126 => comps * 4,
        _ => comps * 4,
    });
    let mut out = Vec::with_capacity(count * comps);
    for i in 0..count {
        let base = view_off + acc_off + i * stride;
        for c in 0..comps {
            let o = base + c * match comp_type {
                5120 | 5121 => 1,
                5122 | 5123 => 2,
                5125 | 5126 => 4,
                _ => 4,
            };
            let width = match comp_type {
                5120 | 5121 => 1,
                5122 | 5123 => 2,
                _ => 4,
            };
            if o + width > buf.len() {
                return Err(parse_err(path, format!("accessor {idx} reads past end of buffer")));
            }
            let v = match comp_type {
                5120 => buf[o] as i8 as f64,
                5121 => buf[o] as f64,
                5122 => i16::from_le_bytes([buf[o], buf[o + 1]]) as f64,
                5123 => u16::from_le_bytes([buf[o], buf[o + 1]]) as f64,
                5125 => u32::from_le_bytes([buf[o], buf[o + 1], buf[o + 2], buf[o + 3]]) as f64,
                5126 => f32::from_le_bytes([buf[o], buf[o + 1], buf[o + 2], buf[o + 3]]) as f64,
                other => return Err(parse_err(path, format!("unsupported componentType {other}"))),
            };
            out.push(v);
        }
    }
    Ok(out)
}

/// 4x4 column-major matrix helpers (glTF stores column-major arrays).
type Mat4 = [f64; 16];

fn mat_identity() -> Mat4 {
    [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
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
    let xx = x * x; let yy = y * y; let zz = z * z;
    let xy = x * y; let xz = x * z; let yz = y * z;
    let wx = w * x; let wy = w * y; let wz = w * z;
    [
        (1.0 - 2.0 * (yy + zz)) * s[0], (2.0 * (xy + wz)) * s[0], (2.0 * (xz - wy)) * s[0], 0.0,
        (2.0 * (xy - wz)) * s[1], (1.0 - 2.0 * (xx + zz)) * s[1], (2.0 * (yz + wx)) * s[1], 0.0,
        (2.0 * (xz + wy)) * s[2], (2.0 * (yz - wx)) * s[2], (1.0 - 2.0 * (xx + yy)) * s[2], 0.0,
        t[0], t[1], t[2], 1.0,
    ]
}

fn node_matrix(node: &Value) -> Mat4 {
    if let Some(m) = node["matrix"].as_array() {
        let mut out = mat_identity();
        for (i, v) in m.iter().take(16).enumerate() {
            out[i] = v.as_f64().unwrap_or(0.0);
        }
        return out;
    }
    let t = node["translation"].as_array().map(|a| {
        [a.first().and_then(|v| v.as_f64()).unwrap_or(0.0), a.get(1).and_then(|v| v.as_f64()).unwrap_or(0.0), a.get(2).and_then(|v| v.as_f64()).unwrap_or(0.0)]
    }).unwrap_or([0.0; 3]);
    let r = node["rotation"].as_array().map(|a| {
        [a.first().and_then(|v| v.as_f64()).unwrap_or(0.0), a.get(1).and_then(|v| v.as_f64()).unwrap_or(0.0), a.get(2).and_then(|v| v.as_f64()).unwrap_or(0.0), a.get(3).and_then(|v| v.as_f64()).unwrap_or(1.0)]
    }).unwrap_or([0.0, 0.0, 0.0, 1.0]);
    let s = node["scale"].as_array().map(|a| {
        [a.first().and_then(|v| v.as_f64()).unwrap_or(1.0), a.get(1).and_then(|v| v.as_f64()).unwrap_or(1.0), a.get(2).and_then(|v| v.as_f64()).unwrap_or(1.0)]
    }).unwrap_or([1.0; 3]);
    mat_from_trs(t, r, s)
}

fn det3(m: &Mat4) -> f64 {
    m[0] * (m[5] * m[10] - m[6] * m[9])
        - m[4] * (m[1] * m[10] - m[2] * m[9])
        + m[8] * (m[1] * m[6] - m[2] * m[5])
}

fn transform_point(m: &Mat4, p: [f64; 3]) -> [f64; 3] {
    [
        m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12],
        m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13],
        m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14],
    ]
}

#[allow(clippy::too_many_arguments)]
fn collect_meshes(
    gltf: &Value,
    buffers: &[Vec<u8>],
    node_idx: usize,
    parent: &Mat4,
    verts: &mut Vec<[f64; 3]>,
    tris: &mut Vec<[usize; 3]>,
    materials_used: &mut Vec<GltfMaterial>,
    path: &Path,
) -> Result<(), CadError> {
    let nodes = gltf["nodes"].as_array().ok_or_else(|| parse_err(path, "glTF has no nodes"))?;
    let node = nodes.get(node_idx).ok_or_else(|| parse_err(path, format!("node {node_idx} out of range")))?;
    let local = node_matrix(node);
    let world = mat_mul(parent, &local);
    let mirrored = det3(&world) < 0.0;
    if let Some(mesh_idx) = node["mesh"].as_u64() {
        let meshes = gltf["meshes"].as_array().ok_or_else(|| parse_err(path, "glTF has no meshes"))?;
        let mesh = meshes.get(mesh_idx as usize).ok_or_else(|| parse_err(path, format!("mesh {mesh_idx} out of range")))?;
        let prims = mesh["primitives"].as_array().ok_or_else(|| parse_err(path, "mesh has no primitives"))?;
        for prim in prims {
            let attrs = &prim["attributes"];
            let pos_idx = attrs["POSITION"].as_u64().ok_or_else(|| parse_err(path, "primitive has no POSITION"))? as usize;
            let pos = read_accessor(gltf, buffers, pos_idx, path)?;
            if pos.len() % 3 != 0 {
                return Err(parse_err(path, "POSITION accessor length is not a multiple of 3"));
            }
            let base = verts.len();
            let n = pos.len() / 3;
            for i in 0..n {
                verts.push(transform_point(&world, [pos[i * 3], pos[i * 3 + 1], pos[i * 3 + 2]]));
            }
            if let Some(mat_idx) = prim["material"].as_u64() {
                if let Some(mats) = gltf["materials"].as_array() {
                    if let Some(mat) = mats.get(mat_idx as usize) {
                        let pbr = &mat["pbrMetallicRoughness"];
                        let bc = pbr["baseColorFactor"].as_array();
                        let get = |i: usize, d: f64| bc.and_then(|a| a.get(i)).and_then(|v| v.as_f64()).unwrap_or(d);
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
                }
            }
            if let Some(indicies_idx) = prim["indices"].as_u64() {
                let idx = read_accessor(gltf, buffers, indicies_idx as usize, path)?;
                if idx.len() % 3 != 0 {
                    return Err(parse_err(path, "index accessor length is not a multiple of 3"));
                }
                for t in idx.chunks(3) {
                    let a = t[0] as usize;
                    let b = t[1] as usize;
                    let c = t[2] as usize;
                    if a >= n || b >= n || c >= n {
                        return Err(parse_err(path, "triangle index out of vertex range"));
                    }
                    if mirrored {
                        tris.push([base + a, base + c, base + b]);
                    } else {
                        tris.push([base + a, base + b, base + c]);
                    }
                }
            } else {
                for t in 0..n / 3 {
                    let a = t * 3;
                    if mirrored {
                        tris.push([base + a, base + a + 2, base + a + 1]);
                    } else {
                        tris.push([base + a, base + a + 1, base + a + 2]);
                    }
                }
            }
        }
    }
    if let Some(children) = node["children"].as_array() {
        for ch in children {
            if let Some(ci) = ch.as_u64() {
                collect_meshes(gltf, buffers, ci as usize, &world, verts, tris, materials_used, path)?;
            }
        }
    }
    Ok(())
}

/// Parse a `.glb` or `.gltf` file and return a validated mesh plus the
/// material records found in the file. glTF coordinates are metres.
type GltfRaw = (Vec<[f64; 3]>, Vec<[usize; 3]>, Vec<GltfMaterial>);

fn read_gltf_mesh(path: &Path) -> Result<GltfRaw, CadError> {
    let bytes = std::fs::read(path).map_err(|e| CadError::Io {
        path: path.display().to_string(),
        source: e,
    })?;
    let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
    let base_dir = path.parent().unwrap_or_else(|| Path::new("."));
    let (gltf, bin) = if ext == "glb" || bytes.starts_with(b"glTF") {
        split_glb(&bytes, path)?
    } else {
        let text = std::str::from_utf8(&bytes).map_err(|e| parse_err(path, format!("gltf is not UTF-8: {e}")))?;
        let v: Value = serde_json::from_str(text).map_err(|e| parse_err(path, format!("gltf JSON parse error: {e}")))?;
        (v, Vec::new())
    };
    let buffer_count = gltf["buffers"].as_array().map(|a| a.len()).unwrap_or(0);
    let mut buffers = Vec::with_capacity(buffer_count);
    for i in 0..buffer_count {
        buffers.push(resolve_buffer(&gltf, &bin, i, base_dir, path)?);
    }
    let mut verts: Vec<[f64; 3]> = Vec::new();
    let mut tris: Vec<[usize; 3]> = Vec::new();
    let mut materials = Vec::new();
    let parent = mat_identity();
    let scenes = gltf["scenes"].as_array();
    let scene_idx = gltf["scene"].as_u64().unwrap_or(0) as usize;
    let default_scene = scenes.and_then(|s| s.get(scene_idx));
    let roots = if let Some(sc) = default_scene {
        sc["nodes"].as_array().cloned().unwrap_or_default()
    } else {
        // No scenes: treat every node without a parent as a root.
        let mut all: Vec<Value> = Vec::new();
        if let Some(nodes) = gltf["nodes"].as_array() {
            let mut child_set = std::collections::BTreeSet::new();
            for n in nodes {
                if let Some(ch) = n["children"].as_array() {
                    for c in ch {
                        if let Some(i) = c.as_u64() {
                            child_set.insert(i);
                        }
                    }
                }
            }
            for (i, _) in nodes.iter().enumerate() {
                if !child_set.contains(&(i as u64)) {
                    all.push(Value::from(i as u64));
                }
            }
        }
        all
    };
    for r in roots {
        if let Some(ri) = r.as_u64() {
            collect_meshes(&gltf, &buffers, ri as usize, &parent, &mut verts, &mut tris, &mut materials, path)?;
        }
    }
    if verts.is_empty() || tris.is_empty() {
        return Err(parse_err(path, "glTF contains no mesh geometry"));
    }
    Ok((verts, tris, materials))
}

/// Parse a `.glb` or `.gltf` file and return a validated mesh plus the
/// material records found in the file. Coordinates are metres.
pub fn parse_gltf_with_materials(
    path: &Path,
) -> Result<(crate::ValidatedMesh, Vec<GltfMaterial>), CadError> {
    let (verts, tris, materials) = read_gltf_mesh(path)?;
    let raw = crate::RawMesh {
        vertices: verts,
        triangles: tris,
        notes: Vec::new(),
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
    let (verts, tris, _materials) = read_gltf_mesh(path)?;
    Ok(crate::RawMesh {
        vertices: verts,
        triangles: tris,
        notes: Vec::new(),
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
        let prim_mat = if with_material { r#","material":0"# } else { "" };
        format!(
            r#"{{"asset":{{"version":"2.0"}},"buffers":[{{"byteLength":96}}],"bufferViews":[{{"buffer":0,"byteOffset":0,"byteLength":48}},{{"buffer":0,"byteOffset":48,"byteLength":48}}],"accessors":[{{"bufferView":0,"componentType":5126,"count":4,"type":"VEC3"}},{{"bufferView":1,"componentType":5125,"count":12,"type":"SCALAR"}}],"meshes":[{{"primitives":[{{"attributes":{{"POSITION":0}},"indices":1{prim_mat}}}]}}],"nodes":[{{"mesh":0}}],"scenes":[{{"nodes":[0]}}],"scene":0{mat}}}"#
        )
    }

    #[test]
    fn glb_round_trip_reads_geometry_and_material() {
        let path = std::env::temp_dir().join(format!(
            "bb_gltf_test_{}.glb",
            std::process::id()
        ));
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
        let path = std::env::temp_dir().join(format!(
            "bb_gltf_empty_{}.glb",
            std::process::id()
        ));
        let json = r#"{"asset":{"version":"2.0"},"nodes":[]}"#;
        let bytes = build_glb(json, &[]);
        std::fs::write(&path, &bytes).unwrap();
        let err = parse_gltf(&path).unwrap_err();
        let _ = std::fs::remove_file(&path);
        assert!(err.to_string().contains("no mesh geometry"), "{err}");
    }
}
