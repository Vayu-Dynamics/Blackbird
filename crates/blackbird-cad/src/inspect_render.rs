// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Agent ART surface: `cad inspect` JSON + headless render oracle.
//!
//! An AI agent building models end-to-end needs two things a human gets
//! from the viewport: (1) a compact machine-readable description of what
//! it built ([`inspect_mesh`]: bbox, volume, area, centroid, watertight,
//! counts, hash), and (2) a picture it can look at without a GPU or a
//! window ([`render_mesh_png`]: deterministic software rasterizer,
//! z-buffer, flat Lambert shading, minimal PNG encoder — no new deps).
//! Same mesh + same options = byte-identical PNG, so renders diff cleanly
//! in review.

use serde::Serialize;

use crate::{CadError, ValidatedMesh};

/// Compact agent-facing description of a validated mesh.
#[derive(Debug, Clone, Serialize)]
pub struct MeshInspection {
    pub file_path: String,
    pub sha256: String,
    pub triangle_count: usize,
    pub vertex_count: usize,
    pub watertight: bool,
    pub valid_for_solver: bool,
    pub bbox_min_m: [f64; 3],
    pub bbox_max_m: [f64; 3],
    /// Bbox extents (max - min) per axis, metres.
    pub dimensions_m: [f64; 3],
    pub volume_m3: f64,
    pub surface_area_m2: f64,
    pub center_of_mass_m: [f64; 3],
    pub degenerate_triangles: usize,
    pub boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub normals_auto_flipped: bool,
    pub warnings: Vec<String>,
    pub errors: Vec<String>,
}

/// Inspect a validated mesh: everything an agent needs to verify a build
/// without opening the GUI.
pub fn inspect_mesh(mesh: &ValidatedMesh) -> MeshInspection {
    let r = &mesh.report;
    let mut area = 0.0;
    for tri in &mesh.triangles {
        let (a, b, c) = (
            mesh.vertices_m[tri[0]],
            mesh.vertices_m[tri[1]],
            mesh.vertices_m[tri[2]],
        );
        let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let cross = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        area += 0.5 * (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
    }
    MeshInspection {
        file_path: r.file_path.clone(),
        sha256: r.sha256.clone(),
        triangle_count: r.triangle_count,
        vertex_count: r.vertex_count,
        watertight: r.watertight,
        valid_for_solver: r.valid_for_solver,
        bbox_min_m: r.bbox_min_m,
        bbox_max_m: r.bbox_max_m,
        dimensions_m: [
            r.bbox_max_m[0] - r.bbox_min_m[0],
            r.bbox_max_m[1] - r.bbox_min_m[1],
            r.bbox_max_m[2] - r.bbox_min_m[2],
        ],
        volume_m3: r.volume_m3,
        surface_area_m2: area,
        center_of_mass_m: r.center_of_mass_m,
        degenerate_triangles: r.degenerate_triangles,
        boundary_edges: r.boundary_edges,
        non_manifold_edges: r.non_manifold_edges,
        normals_auto_flipped: r.normals_auto_flipped,
        warnings: r.warnings.clone(),
        errors: r.errors.clone(),
    }
}

/// Headless render options. Angles in degrees, orbit convention matching
/// the GUI camera loosely (azimuth around +Y/up, elevation above horizon).
#[derive(Debug, Clone, Copy)]
pub struct RenderOptions {
    pub width: u32,
    pub height: u32,
    pub azimuth_deg: f64,
    pub elevation_deg: f64,
    /// Base material colour, linear-ish 0..=255 per channel.
    pub base_rgb: [u8; 3],
    /// World up axis (wing bodies span Y with thickness Z, so up = +Z;
    /// vehicles/rockets use +Y). Named, never guessed.
    pub up_axis: [f64; 3],
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            width: 960,
            height: 640,
            azimuth_deg: -35.0,
            elevation_deg: 22.0,
            base_rgb: [176, 188, 204],
            up_axis: [0.0, 1.0, 0.0],
        }
    }
}

/// Render a mesh to PNG bytes with a deterministic software rasterizer.
/// Refuses empty meshes and absurd sizes by name instead of guessing.
pub fn render_mesh_png(mesh: &ValidatedMesh, opts: &RenderOptions) -> Result<Vec<u8>, CadError> {
    if mesh.triangles.is_empty() || mesh.vertices_m.is_empty() {
        return Err(CadError::InvalidBody(
            "render: mesh has no triangles to render".into(),
        ));
    }
    if opts.width == 0 || opts.height == 0 || opts.width > 4096 || opts.height > 4096 {
        return Err(CadError::InvalidBody(format!(
            "render: size {}x{} out of range (1..=4096 per axis)",
            opts.width, opts.height
        )));
    }
    if !opts.azimuth_deg.is_finite() || !opts.elevation_deg.is_finite() {
        return Err(CadError::InvalidBody(
            "render: azimuth/elevation must be finite degrees".into(),
        ));
    }
    let (w, h) = (opts.width as usize, opts.height as usize);
    // Sky gradient background.
    let mut pixels = vec![0u8; w * h * 3];
    for y in 0..h {
        let t = y as f64 / h.max(1) as f64;
        let (r, g, b) = (
            (28.0 + 40.0 * t) as u8,
            (36.0 + 48.0 * t) as u8,
            (52.0 + 60.0 * t) as u8,
        );
        for x in 0..w {
            let i = (y * w + x) * 3;
            pixels[i] = r;
            pixels[i + 1] = g;
            pixels[i + 2] = b;
        }
    }
    let mut zbuf = vec![f64::NEG_INFINITY; w * h];

    // Camera basis: eye direction from azimuth/elevation, up = +Y.
    let (az, el) = (
        opts.azimuth_deg.to_radians(),
        opts.elevation_deg.to_radians(),
    );
    let eye = [az.cos() * el.cos(), el.sin(), az.sin() * el.cos()];
    let fwd = [-eye[0], -eye[1], -eye[2]];
    let right_raw = cross(fwd, normalize(opts.up_axis));
    let right = if norm(right_raw) < 1e-9 {
        [1.0, 0.0, 0.0]
    } else {
        scale(right_raw, 1.0 / norm(right_raw))
    };
    let up = cross(right, fwd);
    let light = normalize([0.45, 0.8, 0.35]);

    // Project all vertices, fit to frame with margin.
    let centre = mesh.report.center_of_mass_m;
    let projected: Vec<[f64; 3]> = mesh
        .vertices_m
        .iter()
        .map(|v| {
            let d = [v[0] - centre[0], v[1] - centre[1], v[2] - centre[2]];
            [dot(d, right), dot(d, up), dot(d, eye)]
        })
        .collect();
    let (mut min_x, mut max_x, mut min_y, mut max_y) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for p in &projected {
        min_x = min_x.min(p[0]);
        max_x = max_x.max(p[0]);
        min_y = min_y.min(p[1]);
        max_y = max_y.max(p[1]);
    }
    let span_x = (max_x - min_x).max(1e-12);
    let span_y = (max_y - min_y).max(1e-12);
    let scale_px = ((w as f64 * 0.86) / span_x).min((h as f64 * 0.86) / span_y);
    let to_px = |p: [f64; 3]| -> [f64; 3] {
        [
            w as f64 / 2.0 + (p[0] - (min_x + max_x) / 2.0) * scale_px,
            h as f64 / 2.0 - (p[1] - (min_y + max_y) / 2.0) * scale_px,
            p[2],
        ]
    };

    for tri in &mesh.triangles {
        let (a3, b3, c3) = (
            mesh.vertices_m[tri[0]],
            mesh.vertices_m[tri[1]],
            mesh.vertices_m[tri[2]],
        );
        let n = normalize(cross(sub(b3, a3), sub(c3, a3)));
        if norm(n) == 0.0 {
            continue; // degenerate face: nothing to shade
        }
        // Two-sided Lambert: agents build thin shells; never render a
        // back face black just because winding faces away.
        let diffuse = dot(n, light).abs();
        let shade = 0.28 + 0.72 * diffuse;
        let rgb = [
            (opts.base_rgb[0] as f64 * shade).min(255.0) as u8,
            (opts.base_rgb[1] as f64 * shade).min(255.0) as u8,
            (opts.base_rgb[2] as f64 * shade).min(255.0) as u8,
        ];
        let (a, b, c) = (
            to_px(projected[tri[0]]),
            to_px(projected[tri[1]]),
            to_px(projected[tri[2]]),
        );
        rasterize(&mut pixels, &mut zbuf, w, h, a, b, c, rgb);
    }
    Ok(encode_png(&pixels, opts.width, opts.height))
}

#[allow(clippy::too_many_arguments)]
fn rasterize(
    pixels: &mut [u8],
    zbuf: &mut [f64],
    w: usize,
    h: usize,
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
    rgb: [u8; 3],
) {
    let min_x = a[0].min(b[0]).min(c[0]).floor().max(0.0) as usize;
    let max_x = a[0].max(b[0]).max(c[0]).ceil().min(w as f64 - 1.0) as usize;
    let min_y = a[1].min(b[1]).min(c[1]).floor().max(0.0) as usize;
    let max_y = a[1].max(b[1]).max(c[1]).ceil().min(h as f64 - 1.0) as usize;
    let denom = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1]);
    if denom.abs() < 1e-12 {
        return;
    }
    for y in min_y..=max_y {
        for x in min_x..=max_x {
            let (px, py) = (x as f64 + 0.5, y as f64 + 0.5);
            let w0 = ((b[1] - c[1]) * (px - c[0]) + (c[0] - b[0]) * (py - c[1])) / denom;
            let w1 = ((c[1] - a[1]) * (px - c[0]) + (a[0] - c[0]) * (py - c[1])) / denom;
            let w2 = 1.0 - w0 - w1;
            if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                continue;
            }
            let z = w0 * a[2] + w1 * b[2] + w2 * c[2];
            let idx = y * w + x;
            if z > zbuf[idx] {
                zbuf[idx] = z;
                pixels[idx * 3] = rgb[0];
                pixels[idx * 3 + 1] = rgb[1];
                pixels[idx * 3 + 2] = rgb[2];
            }
        }
    }
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}
fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn normalize(a: [f64; 3]) -> [f64; 3] {
    let n = norm(a);
    if n == 0.0 {
        [0.0, 0.0, 0.0]
    } else {
        scale(a, 1.0 / n)
    }
}

/// Minimal deterministic PNG encoder: 8-bit RGB, zlib stored blocks.
/// No compression ratio to speak of, but zero dependencies and
/// byte-identical output for identical pixels.
fn encode_png(pixels: &[u8], width: u32, height: u32) -> Vec<u8> {
    let mut raw = Vec::with_capacity((width as usize * 3 + 1) * height as usize);
    for y in 0..height as usize {
        raw.push(0); // filter: none
        raw.extend_from_slice(&pixels[y * width as usize * 3..(y + 1) * width as usize * 3]);
    }
    let mut idat = vec![0x78, 0x01]; // zlib header, stored blocks
    let mut chunks = raw.chunks(65535).peekable();
    while let Some(chunk) = chunks.next() {
        idat.push(if chunks.peek().is_none() { 1 } else { 0 });
        let len = chunk.len() as u16;
        idat.extend_from_slice(&len.to_le_bytes());
        idat.extend_from_slice(&(!len).to_le_bytes());
        idat.extend_from_slice(chunk);
    }
    idat.extend_from_slice(&adler32(&raw).to_be_bytes());

    let mut png = vec![137, 80, 78, 71, 13, 10, 26, 10];
    let mut ihdr = Vec::new();
    ihdr.extend_from_slice(&width.to_be_bytes());
    ihdr.extend_from_slice(&height.to_be_bytes());
    ihdr.extend_from_slice(&[8, 2, 0, 0, 0]); // 8-bit RGB
    write_chunk(&mut png, b"IHDR", &ihdr);
    write_chunk(&mut png, b"IDAT", &idat);
    write_chunk(&mut png, b"IEND", &[]);
    png
}

fn write_chunk(png: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
    png.extend_from_slice(&(data.len() as u32).to_be_bytes());
    png.extend_from_slice(kind);
    png.extend_from_slice(data);
    let mut crc_data = Vec::with_capacity(4 + data.len());
    crc_data.extend_from_slice(kind);
    crc_data.extend_from_slice(data);
    png.extend_from_slice(&crc32(&crc_data).to_be_bytes());
}

fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in data {
        crc ^= byte as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for &byte in data {
        a = (a + byte as u32) % 65521;
        b = (b + a) % 65521;
    }
    (b << 16) | a
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{build_rocket, build_wing, RocketParams, WingParams};

    #[test]
    fn inspect_reports_dimensions_area_and_watertight() {
        let mesh = build_wing(&WingParams::default()).expect("default wing builds");
        let insp = inspect_mesh(&mesh);
        assert!(insp.watertight);
        assert!(insp.triangle_count > 0);
        assert!(insp.surface_area_m2 > 0.0);
        for axis in 0..3 {
            assert!(
                (insp.dimensions_m[axis] - (insp.bbox_max_m[axis] - insp.bbox_min_m[axis])).abs()
                    < 1e-12
            );
        }
        // Span is the wing's largest dimension.
        assert!(
            insp.dimensions_m[1] > insp.dimensions_m[0],
            "span along Y is largest"
        );
    }

    #[test]
    fn render_is_deterministic_png_with_model_pixels() {
        let mesh = build_rocket(&RocketParams::default()).expect("default rocket builds");
        let opts = RenderOptions {
            width: 320,
            height: 240,
            ..Default::default()
        };
        let png1 = render_mesh_png(&mesh, &opts).unwrap();
        let png2 = render_mesh_png(&mesh, &opts).unwrap();
        assert_eq!(png1, png2, "same mesh + options = identical PNG");
        assert_eq!(&png1[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        // IHDR width/height round-trip.
        assert_eq!(u32::from_be_bytes(png1[16..20].try_into().unwrap()), 320);
        assert_eq!(u32::from_be_bytes(png1[20..24].try_into().unwrap()), 240);
        // Not just sky: many distinct byte values from shading.
        let distinct: std::collections::HashSet<u8> = png1.iter().copied().collect();
        assert!(
            distinct.len() > 40,
            "render looks blank: {} values",
            distinct.len()
        );
    }

    #[test]
    fn render_refuses_bad_size_and_empty_mesh_by_name() {
        let mesh = build_wing(&WingParams::default()).unwrap();
        let bad = RenderOptions {
            width: 0,
            ..Default::default()
        };
        assert!(render_mesh_png(&mesh, &bad)
            .unwrap_err()
            .to_string()
            .contains("render:"));
        let empty = ValidatedMesh {
            vertices_m: Vec::new(),
            triangles: Vec::new(),
            report: mesh.report.clone(),
        };
        assert!(render_mesh_png(&empty, &RenderOptions::default()).is_err());
    }
}
