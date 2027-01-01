// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Pure UI helpers shared by the `blackbird-ui` binary (Phase 2 extraction).
//!
//! These functions hold no egui state and no solver logic; moving them into
//! the library makes them reachable by headless unit tests and keeps the
//! binary focused on the frame loop. Behaviour is unchanged from the
//! binary's previous inline copies.

use blackbird_core::{selection_target_problem, CaseScene, SelectionTarget};
use std::path::Path;

use crate::mesh_field::{ColorMap, PickHit, PickQuantity};

/// One row of the Named Selections panel (F12): the display fields
/// for a scene's named selection. Pure data, no egui: the panel
/// renders these rows, and the unit test asserts on them.
#[derive(Debug, Clone, PartialEq)]
pub struct NamedSelectionRow {
    /// Selection name.
    pub name: String,
    /// Target kind label: `"physical_group"` or `"aircraft_component"`.
    pub target_kind: &'static str,
    /// Target name (group name or component name).
    pub target_name: String,
    /// True when the target resolves against the scene.
    pub resolved: bool,
    /// Preflight message when unresolved, else `None`.
    pub reason: Option<String>,
    /// Assigned material name, if any.
    pub material: Option<String>,
}

/// Builds the Named Selections panel rows for a scene, in scene
/// order. The panel (and its test) read through this function so the
/// displayed names, targets, and resolved flags are exactly the
/// scene's data plus the shared preflight wording.
pub fn named_selection_rows(scene: &CaseScene) -> Vec<NamedSelectionRow> {
    scene
        .named_selections
        .iter()
        .map(|sel| {
            let problem = selection_target_problem(scene, sel);
            let (target_kind, target_name) = match &sel.target {
                SelectionTarget::PhysicalGroup { group } => ("physical_group", group.clone()),
                SelectionTarget::AircraftComponent { component } => {
                    ("aircraft_component", component.clone())
                }
            };
            NamedSelectionRow {
                name: sel.name.clone(),
                target_kind,
                target_name,
                resolved: problem.is_none(),
                reason: problem.map(|(_, message)| message),
                material: scene
                    .material_assignments
                    .iter()
                    .find(|assignment| assignment.selection == sel.name)
                    .map(|assignment| assignment.material.clone()),
            }
        })
        .collect()
}

/// Text the Named Selections panel shows when the loaded scene has
/// no selections (no empty table, no fake rows).
pub const SELECTIONS_EMPTY_TEXT: &str = "No named selections in this scene.";

/// Readout text for a picked point. A pressure coefficient also reports the
/// local speed ratio through Bernoulli; a generic scalar reports only itself.
pub fn pick_readout(hit: &PickHit) -> String {
    // A non-wing assembly body has no Cp: name the component and the
    // point instead of printing a pressure coefficient it lacks.
    if let (Some(component), PickQuantity::Scalar) = (&hit.component, hit.quantity) {
        return format!(
            "Pick {component} at ({:.2}, {:.2}, {:.2}) m (no Cp on this body)",
            hit.point.x, hit.point.y, hit.point.z
        );
    }
    match (hit.quantity, hit.speed_ratio) {
        (PickQuantity::PressureCoefficient, Some(ratio)) => match &hit.component {
            Some(component) => format!(
                "Pick {component} Cp = {:.3} | |V|/Vinf = {:.3}",
                hit.value, ratio
            ),
            None => format!("Pick Cp = {:.3} | |V|/Vinf = {:.3}", hit.value, ratio),
        },
        _ => format!("Pick = {:.4}", hit.value),
    }
}

/// Label for the live-mode real-time ratio. A zero or negative wall time
/// means the frame timer never measured a step; say "unmeasured" instead of
/// flooring the divisor (the old `max(1e-4)` printed a fake ratio for an
/// unmeasured frame).
pub fn live_frame_rate_label(dt_ms: f64, wall_time_ms: f64) -> String {
    if wall_time_ms > 0.0 {
        let rt_ratio = dt_ms / wall_time_ms;
        let rt_tag = if rt_ratio >= 1.0 {
            "real-time"
        } else {
            "slow-mo"
        };
        format!("{rt_ratio:.2}x {rt_tag}")
    } else {
        "unmeasured".to_string()
    }
}

/// Project colormap string for a UI `ColorMap`; `None` for a mod LUT, because
/// a project file names only the three built-in ramps.
pub fn colormap_to_project_str(colormap: &ColorMap) -> Option<&'static str> {
    colormap.builtin_project_str()
}

/// UI `ColorMap` for a project colormap string; `None` keeps the current one.
pub fn colormap_from_project_str(name: &str) -> Option<ColorMap> {
    match name {
        "viridis" => Some(ColorMap::Viridis),
        "turbo" => Some(ColorMap::Turbo),
        "blue_white_red" => Some(ColorMap::BlueWhiteRed),
        _ => None,
    }
}

/// Writes an uncompressed 8-bit RGBA PNG (zero external image-crate dependency).
pub fn write_rgba_png(
    path: &Path,
    width: usize,
    height: usize,
    rgba: &[u8],
) -> std::io::Result<()> {
    let mut out = Vec::with_capacity(rgba.len() + 256);
    out.extend_from_slice(&[0x89, b'P', b'N', b'G', 0x0d, 0x0a, 0x1a, 0x0a]);

    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&(width as u32).to_be_bytes());
    ihdr.extend_from_slice(&(height as u32).to_be_bytes());
    ihdr.extend_from_slice(&[8, 6, 0, 0, 0]);
    push_png_chunk(&mut out, b"IHDR", &ihdr);

    let row_bytes = width * 4 + 1;
    let mut raw = Vec::with_capacity(row_bytes * height);
    for y in 0..height {
        raw.push(0); // filter type 0
        raw.extend_from_slice(&rgba[y * width * 4..(y + 1) * width * 4]);
    }
    let zlib = zlib_stored(&raw);
    push_png_chunk(&mut out, b"IDAT", &zlib);
    push_png_chunk(&mut out, b"IEND", &[]);
    std::fs::write(path, out)
}

/// Writes a screenshot PNG and proves the evidence is real: the frame is
/// non-blank, the file exists afterwards, and its size is plausible for
/// the stated dimensions. Returns the written byte count.
///
/// A stale file at `path` is removed first, so a failed capture can
/// never pass an existence check with yesterday's picture. Blank means
/// (near-)uniform: fewer distinct colours than a real UI frame has, or
/// no luminance range. Errors are named `screenshot_*` so a harness can
/// tell a blank frame from a write failure; callers must fail loudly
/// (non-zero exit), never swallow this like the old `let _ =` write.
pub fn write_verified_screenshot_png(
    path: &Path,
    width: usize,
    height: usize,
    rgba: &[u8],
) -> std::io::Result<u64> {
    let invalid = |msg: String| std::io::Error::new(std::io::ErrorKind::InvalidData, msg);
    if width == 0 || height == 0 {
        return Err(invalid(format!(
            "screenshot_blank: capture size {width}x{height} has no pixels"
        )));
    }
    let expected = width
        .checked_mul(height)
        .and_then(|n| n.checked_mul(4))
        .ok_or_else(|| invalid(format!("screenshot_blank: size {width}x{height} overflows")))?;
    if rgba.len() != expected {
        return Err(invalid(format!(
            "screenshot_blank: {width}x{height} needs {expected} RGBA bytes, got {}",
            rgba.len()
        )));
    }
    // Remove any stale picture before judging this frame, whatever the
    // verdict: after a failure the path must not exist as false evidence.
    match std::fs::remove_file(path) {
        Ok(()) => {}
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => {
            return Err(std::io::Error::new(
                e.kind(),
                format!("screenshot_write_failed: cannot clear {}: {e}", path.display()),
            ));
        }
    }
    // Non-blank: sample up to ~65k pixels for distinct colours and the
    // luminance range. A real UI frame (panels, text, viewport) has
    // many colours and a wide range; a cleared/failed frame is uniform.
    let pixels = width * height;
    let stride = (pixels / 65_536).max(1);
    let mut colours = std::collections::HashSet::new();
    let (mut lo, mut hi) = (u16::MAX, 0u16);
    let mut opaque = 0usize;
    let mut sampled = 0usize;
    for px in rgba.as_chunks::<4>().0.iter().step_by(stride) {
        colours.insert([px[0], px[1], px[2], px[3]]);
        let lum = (px[0] as u16 * 3 + px[1] as u16 * 6 + px[2] as u16) / 10;
        lo = lo.min(lum);
        hi = hi.max(lum);
        if px[3] > 0 {
            opaque += 1;
        }
        sampled += 1;
    }
    let min_colours = if pixels >= 64 { 8 } else { 2 };
    if colours.len() < min_colours || hi.saturating_sub(lo) < 16 || opaque * 2 < sampled {
        return Err(invalid(format!(
            "screenshot_blank: {width}x{height} frame is blank or uniform \
             ({} distinct colours in {sampled} sampled pixels, luminance \
             range {}..{hi}, {opaque} opaque); refusing to write {}",
            colours.len(),
            if lo == u16::MAX { 0 } else { lo },
            path.display()
        )));
    }
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|e| {
                std::io::Error::new(
                    e.kind(),
                    format!(
                        "screenshot_write_failed: cannot create {}: {e}",
                        parent.display()
                    ),
                )
            })?;
        }
    }
    write_rgba_png(path, width, height, rgba).map_err(|e| {
        std::io::Error::new(
            e.kind(),
            format!("screenshot_write_failed: cannot write {}: {e}", path.display()),
        )
    })?;
    let size = std::fs::metadata(path)
        .map_err(|e| {
            std::io::Error::new(
                e.kind(),
                format!(
                    "screenshot_missing: {} not readable after write: {e}",
                    path.display()
                ),
            )
        })?
        .len();
    // The stored (uncompressed) writer emits ~4 bytes/pixel plus chunk
    // overhead; anything under 64 + 1 byte/pixel is truncated evidence.
    let min_size = 64 + pixels as u64;
    if size < min_size {
        return Err(invalid(format!(
            "screenshot_too_small: {} is {size} bytes for a {width}x{height} \
             frame (expected at least {min_size})",
            path.display()
        )));
    }
    Ok(size)
}

fn zlib_stored(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len() + 64);
    out.extend_from_slice(&[0x78, 0x01]); // zlib header
    let chunks: Vec<&[u8]> = data.chunks(65535).collect();
    for (idx, chunk) in chunks.iter().enumerate() {
        let is_last = if idx + 1 == chunks.len() { 1u8 } else { 0u8 };
        out.push(is_last);
        let len = chunk.len() as u16;
        out.extend_from_slice(&len.to_le_bytes());
        out.extend_from_slice(&(!len).to_le_bytes());
        out.extend_from_slice(chunk);
    }
    if data.is_empty() {
        out.push(1);
        out.extend_from_slice(&[0, 0, 0xff, 0xff]);
    }
    let adler = adler32(data);
    out.extend_from_slice(&adler.to_be_bytes());
    out
}

fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for &byte in data {
        a = (a + byte as u32) % 65521;
        b = (b + a) % 65521;
    }
    (b << 16) | a
}

fn push_png_chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(kind);
    out.extend_from_slice(data);
    let mut crc_in = Vec::with_capacity(4 + data.len());
    crc_in.extend_from_slice(kind);
    crc_in.extend_from_slice(data);
    out.extend_from_slice(&crc32(&crc_in).to_be_bytes());
}

fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xffff_ffffu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xedb8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn frame_rate_label_marks_unmeasured_and_measured_frames() {
        assert_eq!(live_frame_rate_label(10.0, 0.0), "unmeasured");
        assert_eq!(live_frame_rate_label(10.0, 5.0), "2.00x real-time");
        assert_eq!(live_frame_rate_label(10.0, 20.0), "0.50x slow-mo");
    }

    #[test]
    fn png_writer_emits_real_png_signature() {
        let dir = std::env::temp_dir().join(format!("bb_png_test_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path: PathBuf = dir.join("one.png");
        write_rgba_png(&path, 1, 1, &[255, 0, 0, 255]).unwrap();
        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(&bytes[..8], &[0x89, b'P', b'N', b'G', 0x0d, 0x0a, 0x1a, 0x0a]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    fn screenshot_dir(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("bb_shot_{name}_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn verified_screenshot_writes_nonblank_png_and_reports_size() {
        let dir = screenshot_dir("ok");
        let path = dir.join("nested/frame.png");
        // 64x64 gradient: many colours, wide luminance range, opaque.
        let mut rgba = Vec::new();
        for y in 0..64u8 {
            for x in 0..64u8 {
                rgba.extend_from_slice(&[x * 4, y * 4, (x + y) * 2, 255]);
            }
        }
        let size = write_verified_screenshot_png(&path, 64, 64, &rgba).unwrap();
        assert!(path.exists());
        assert_eq!(size, std::fs::metadata(&path).unwrap().len());
        assert!(size >= 64 + 64 * 64, "{size}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn verified_screenshot_refuses_blank_and_removes_stale_file() {
        let dir = screenshot_dir("blank");
        let path = dir.join("frame.png");
        std::fs::write(&path, b"stale evidence").unwrap();
        let rgba = [24u8, 24, 24, 255].repeat(64 * 64);
        let err = write_verified_screenshot_png(&path, 64, 64, &rgba).unwrap_err();
        assert!(err.to_string().contains("screenshot_blank"), "{err}");
        assert!(!path.exists(), "stale PNG must not survive a blank frame");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn verified_screenshot_write_failure_is_named() {
        let dir = screenshot_dir("fail");
        // A directory where the PNG should go: clearing/writing must fail
        // by name, never silently succeed.
        let path = dir.join("frame.png");
        std::fs::create_dir_all(&path).unwrap();
        let mut rgba = Vec::new();
        for i in 0..64 * 64u32 {
            rgba.extend_from_slice(&[(i % 251) as u8, (i % 241) as u8, 128, 255]);
        }
        let err = write_verified_screenshot_png(&path, 64, 64, &rgba).unwrap_err();
        assert!(err.to_string().contains("screenshot_write_failed"), "{err}");
        // Wrong byte count is refused before any file appears.
        let path2 = dir.join("short.png");
        let err = write_verified_screenshot_png(&path2, 64, 64, &[0; 8]).unwrap_err();
        assert!(err.to_string().contains("screenshot_blank"), "{err}");
        assert!(!path2.exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn colormap_strings_round_trip_and_refuse_unknown_names() {
        assert_eq!(colormap_from_project_str("viridis"), Some(ColorMap::Viridis));
        assert_eq!(colormap_from_project_str("turbo"), Some(ColorMap::Turbo));
        assert_eq!(colormap_from_project_str("blue_white_red"), Some(ColorMap::BlueWhiteRed));
        assert_eq!(colormap_from_project_str("nope"), None);
        assert_eq!(colormap_to_project_str(&ColorMap::Viridis), Some("viridis"));
    }
}
