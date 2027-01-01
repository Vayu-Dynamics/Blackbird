// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! CAD & mesh intake with mandatory validation checks.
//! Never guesses units; every validated file produces a structured JSON report.
//!
//! Supported formats: STL, PLY, OBJ, 3MF, and STEP (AP214 solid
//! BREP, read and written natively by the `step` module). All go
//! through the same checks: finite coordinates, degenerate
//! triangles, watertight / manifold edges, positive signed volume
//! (inward normals are flipped with a warning, never silently),
//! and a centre of mass. The units flag is required for every
//! format; it is never guessed from the file — except STEP, whose
//! files declare their own `LENGTH_UNIT`, which the reader applies
//! to convert coordinates to metres (callers pass
//! `CadUnits::Meters` for STEP; see `load_and_repair_mesh`).
//!
//! The default load only validates. Callers who ask for repair get
//! small fixes (duplicate points, degenerate faces, flipped faces,
//! small holes) applied in memory, each with a line in
//! `report.repairs`. No fix is ever silent, and validation always
//! runs last on the final mesh.
//!
//! The crate also builds simple closed bodies from numbers
//! (C4): a wing, a fuselage tube, a nacelle, and a rocket body with
//! Barrowman CP/static-margin helpers. Each builder
//! returns a mesh in metres and runs the same validation as a
//! loaded file, so a generated body is never trusted unchecked.

use std::collections::HashMap;
use std::path::Path;

use blackbird_core::airfoil::{Airfoil, CstAirfoil};

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use thiserror::Error;
use tracing::info;

pub mod assembly;
pub mod assembly_document;
pub mod document;
pub mod document_kernel;
pub mod document_preflight;
pub mod exact_job;
pub mod exchange;
pub mod feature_tree;
pub mod gltf;
pub mod inspect_render;
pub mod kernel;
pub mod mates;
pub mod mesh_pipeline;
pub mod picking;
pub mod plane_frame;
pub mod selection;
pub mod sketch;
pub mod sketch_advanced;
pub mod sketch_editor;
pub mod sketch_feature;
pub mod step;
pub mod step_brep;
pub mod topological_rebind;
pub mod vehicles;
pub use assembly::{build_aircraft, AircraftBuildReport, AircraftComponentReport};
pub use inspect_render::{inspect_mesh, render_mesh_png, MeshInspection, RenderOptions};
pub use kernel::{
    discover_external_kernel, BooleanOp, ExternalDriver, ExternalKernel, ExternalKernelConfig,
    GeometryKernel, GeometryOperation, GeometryRequest, GeometryResponse, KernelCapabilities,
    KernelEdge, KernelError, KernelFace, KernelHealth, KernelInfo, KernelProbe, KernelTopology,
    MeasuredProperties, MockKernel, OutputSpec, RequestLimits, TessellationProvenance,
    PROTOCOL_ID,
};
pub use plane_frame::PlaneFrame;
pub use step::{write_step_ap214, write_step_ap214_parts};
pub use step_brep::{
    build_brep_edit_script, build_step_export_script, edit_brep_external, export_step_external,
    import_step_external, validate_step_header, BrepEditOp, StepConverter,
};
pub use vehicles::{
    bbox_gate, blueprint_expected_bbox, build_airplane, build_blueprint_airplane, build_drone,
    build_drone_mesh, build_rotor_blades, drone_mass_estimate, mass_by_material,
    station_table_wing_area, vehicle_report, vehicle_report_with_kind, write_parts_stl_and_reload,
    write_vehicle_glb, write_vehicle_output, AirplaneParams, BboxGate, BboxRow, BlueprintCanopy,
    BlueprintParams, ControlRange, DroneMassComponent, DroneMassEstimate, DroneParams,
    EngineParams, FuselageStation, PartMassRow, RotorParams, SurfaceStation, VehiclePart,
    VehicleReport, DRONE_DEFAULT_BATTERY_MASS_KG, DRONE_DEFAULT_ESC_MASS_KG,
    DRONE_DEFAULT_FLIGHT_CONTROLLER_MASS_KG, DRONE_DEFAULT_MOTOR_MASS_KG,
    DRONE_DEFAULT_SHELL_THICKNESS_M, VEHICLE_BBOX_TOLERANCE_M,
};

#[derive(Debug, Error)]
pub enum CadError {
    #[error("I/O error reading '{path}': {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("units must be explicitly specified (m, mm, or in); never guessed")]
    MissingUnits,
    #[error("unknown mesh units '{0}'; use m, mm, cm, in, or ft (units are never guessed)")]
    UnknownUnits(String),
    #[error("unsupported mesh format '{0}'; supported extensions: stl, ply, obj, 3mf, glb, gltf, step, stp")]
    UnsupportedFormat(String),
    #[error("could not parse mesh file '{path}': {message}")]
    Parse { path: String, message: String },
    #[error("invalid parametric body: {0}")]
    InvalidBody(String),
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum CadUnits {
    Meters,
    Millimeters,
    Centimeters,
    Inches,
    Feet,
}

impl CadUnits {
    pub fn from_flag(s: &str) -> Result<Self, CadError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "m" | "meter" | "meters" => Ok(Self::Meters),
            "mm" | "millimeter" | "millimeters" => Ok(Self::Millimeters),
            "cm" | "centimeter" | "centimeters" => Ok(Self::Centimeters),
            "in" | "inch" | "inches" => Ok(Self::Inches),
            "ft" | "foot" | "feet" => Ok(Self::Feet),
            other => Err(CadError::UnknownUnits(other.to_string())),
        }
    }

    pub fn scale_to_meters(self) -> f64 {
        match self {
            Self::Meters => 1.0,
            Self::Millimeters => 0.001,
            Self::Centimeters => 0.01,
            Self::Inches => 0.0254,
            Self::Feet => 0.3048,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CadValidationReport {
    pub file_path: String,
    pub sha256: String,
    pub units: CadUnits,
    pub triangle_count: usize,
    pub vertex_count: usize,
    pub degenerate_triangles: usize,
    pub boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub watertight: bool,
    pub normals_auto_flipped: bool,
    pub volume_m3: f64,
    pub center_of_mass_m: [f64; 3],
    pub bbox_min_m: [f64; 3],
    pub bbox_max_m: [f64; 3],
    pub warnings: Vec<String>,
    /// One line per repair that was applied. Empty when repair is off
    /// or when nothing needed fixing. The inward-normal flip is
    /// reported here as well as in `normals_auto_flipped`.
    #[serde(default)]
    pub repairs: Vec<String>,
    pub errors: Vec<String>,
    pub valid_for_solver: bool,
}

/// Small, opt-in mesh fixes. All off by default; validation alone
/// never changes the mesh apart from the long-standing inward-normal
/// flip, which is also reported in `repairs`.
#[derive(Debug, Clone, Copy, Default)]
pub struct RepairOptions {
    /// Merge points that are exactly equal, and rebuild the vertex list.
    pub merge_duplicate_vertices: bool,
    /// Drop triangles with a repeated point or zero area.
    pub drop_degenerate_triangles: bool,
    /// Flip a face whose winding disagrees with its neighbours.
    pub fix_orientation: bool,
    /// Fan-fill boundary loops of at most this many edges. 0 disables.
    pub max_hole_edges: usize,
}

impl RepairOptions {
    /// All small fixes on, holes up to 8 edges.
    pub fn small_fixes() -> Self {
        Self {
            merge_duplicate_vertices: true,
            drop_degenerate_triangles: true,
            fix_orientation: true,
            max_hole_edges: 8,
        }
    }
}

#[derive(Debug, Clone)]
pub struct ValidatedMesh {
    pub vertices_m: Vec<[f64; 3]>,
    pub triangles: Vec<[usize; 3]>,
    pub report: CadValidationReport,
}

/// One parsed mesh, before units are applied. Coordinates are in the
/// file's own units.
#[derive(Debug, Default)]
struct RawMesh {
    vertices: Vec<[f64; 3]>,
    triangles: Vec<[usize; 3]>,
    /// Non-fatal notes from the reader (kept in the report warnings).
    notes: Vec<String>,
}

fn parse_err(path: &Path, message: impl Into<String>) -> CadError {
    CadError::Parse {
        path: path.display().to_string(),
        message: message.into(),
    }
}

fn file_sha256_hex(raw_bytes: &[u8]) -> String {
    let mut hasher = Sha256::new();
    hasher.update(raw_bytes);
    let digest = hasher.finalize();
    let mut sha256 = String::with_capacity(digest.len() * 2);
    for b in digest.as_slice() {
        use std::fmt::Write;
        let _ = write!(sha256, "{b:02x}");
    }
    sha256
}

fn read_file(path: &Path) -> Result<Vec<u8>, CadError> {
    std::fs::read(path).map_err(|source| CadError::Io {
        path: path.display().to_string(),
        source,
    })
}

/// Loads a mesh file (STL, PLY, OBJ, 3MF, or STEP, chosen by
/// extension), enforces explicit units, runs all mandatory
/// geometry checks, and returns a `ValidatedMesh`. No repair is
/// applied.
///
/// STEP exception: STEP files declare their own length unit, and
/// the native STEP reader converts coordinates to metres itself.
/// For `.step` / `.stp` files the declared file units are
/// authoritative, so callers must pass `CadUnits::Meters`;
/// validation never re-applies the caller's units to STEP
/// coordinates (no double-scaling).
pub fn load_and_validate_mesh(path: &Path, units: CadUnits) -> Result<ValidatedMesh, CadError> {
    load_and_repair_mesh(path, units, RepairOptions::default())
}

/// Loads a mesh file, applies the requested small repairs (each one
/// recorded in `report.repairs`), then runs the same checks as a
/// plain load. A repair that cannot make the mesh valid leaves the
/// validation errors in the report; nothing is hidden.
///
/// For STEP files the declared `LENGTH_UNIT` is authoritative and
/// coordinates arrive already in metres, so `units` must be
/// `CadUnits::Meters` and is not re-applied (see
/// `load_and_validate_mesh`).
pub fn load_and_repair_mesh(
    path: &Path,
    units: CadUnits,
    repair: RepairOptions,
) -> Result<ValidatedMesh, CadError> {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or_default()
        .to_ascii_lowercase();
    let parse: fn(&Path, &[u8]) -> Result<RawMesh, CadError> = match ext.as_str() {
        "stl" => parse_stl,
        "ply" => parse_ply,
        "obj" => parse_obj,
        "3mf" => parse_3mf,
        "glb" | "gltf" => gltf::parse_gltf_raw,
        "step" | "stp" => step::parse_step,
        other => return Err(CadError::UnsupportedFormat(other.to_string())),
    };
    let raw_bytes = read_file(path)?;
    let sha256 = file_sha256_hex(&raw_bytes);
    // The STEP reader converts the file's declared LENGTH_UNIT to
    // metres itself (see `step::parse_step`). Validating those
    // coordinates with the caller's units would scale them twice,
    // so STEP files are always validated as metres; the caller's
    // `units` argument is not re-applied to them. Callers should
    // pass `CadUnits::Meters` for STEP files.
    let effective_units = if matches!(ext.as_str(), "step" | "stp" | "glb" | "gltf") {
        CadUnits::Meters
    } else {
        units
    };
    Ok(validate_mesh(
        path,
        sha256,
        effective_units,
        parse(path, &raw_bytes)?,
        repair,
    ))
}

/// Loads an STL file with the same checks. The extension dispatch in
/// `load_and_validate_mesh` is the preferred entry point.
pub fn load_and_validate_stl(path: &Path, units: CadUnits) -> Result<ValidatedMesh, CadError> {
    let raw_bytes = read_file(path)?;
    let sha256 = file_sha256_hex(&raw_bytes);
    Ok(validate_mesh(
        path,
        sha256,
        units,
        parse_stl(path, &raw_bytes)?,
        RepairOptions::default(),
    ))
}

fn parse_stl(path: &Path, raw_bytes: &[u8]) -> Result<RawMesh, CadError> {
    let mut reader = std::io::Cursor::new(raw_bytes);
    let stl = stl_io::read_stl(&mut reader)
        .map_err(|_| parse_err(path, "not a readable STL file (binary or ASCII)"))?;
    Ok(RawMesh {
        vertices: stl
            .vertices
            .iter()
            .map(|v| [v[0] as f64, v[1] as f64, v[2] as f64])
            .collect(),
        triangles: stl.faces.iter().map(|f| f.vertices).collect(),
        notes: Vec::new(),
    })
}

// PLY scalars we know how to read. Both endiannesses are supported for
// the binary forms; ASCII is parsed as text.
#[derive(Debug, Clone, Copy)]
enum PlyType {
    Int8,
    Uint8,
    Int16,
    Uint16,
    Int32,
    Uint32,
    Float32,
    Float64,
}

impl PlyType {
    fn from_name(name: &str) -> Option<Self> {
        Some(match name {
            "char" | "int8" => Self::Int8,
            "uchar" | "uint8" => Self::Uint8,
            "short" | "int16" => Self::Int16,
            "ushort" | "uint16" => Self::Uint16,
            "int" | "int32" => Self::Int32,
            "uint" | "uint32" => Self::Uint32,
            "float" | "float32" => Self::Float32,
            "double" | "float64" => Self::Float64,
            _ => return None,
        })
    }
    fn byte_len(self) -> usize {
        match self {
            Self::Int8 | Self::Uint8 => 1,
            Self::Int16 | Self::Uint16 => 2,
            Self::Int32 | Self::Uint32 | Self::Float32 => 4,
            Self::Float64 => 8,
        }
    }
}

enum PlyProperty {
    Scalar { name: String, ty: PlyType },
    List { count_ty: PlyType, item_ty: PlyType },
}

struct PlyElement {
    name: String,
    count: usize,
    properties: Vec<PlyProperty>,
}

fn parse_ply(path: &Path, raw: &[u8]) -> Result<RawMesh, CadError> {
    // The header is ASCII text ending at an "end_header" line.
    let text_head_len = raw
        .windows(b"end_header".len())
        .position(|w| w == b"end_header")
        .ok_or_else(|| parse_err(path, "PLY header has no end_header line"))?;
    let header_end = text_head_len + b"end_header".len();
    // Header lines end with \n (allow \r\n).
    let header_text = String::from_utf8_lossy(&raw[..header_end]).into_owned();
    let mut format: Option<&str> = None;
    let mut elements: Vec<PlyElement> = Vec::new();
    for line in header_text.lines() {
        let parts: Vec<&str> = line.split_whitespace().collect();
        match parts.first().copied() {
            Some("format") if parts.len() >= 2 => format = Some(parts[1]),
            Some("element") if parts.len() >= 3 => {
                let count: usize = parts[2]
                    .parse()
                    .map_err(|_| parse_err(path, format!("bad PLY element count in '{line}'")))?;
                elements.push(PlyElement {
                    name: parts[1].to_string(),
                    count,
                    properties: Vec::new(),
                });
            }
            Some("property") if parts.len() >= 3 => {
                let el = elements
                    .last_mut()
                    .ok_or_else(|| parse_err(path, "PLY property before any element"))?;
                if parts[1] == "list" {
                    if parts.len() < 5 {
                        return Err(parse_err(path, format!("bad PLY list property '{line}'")));
                    }
                    let count_ty = PlyType::from_name(parts[2]).ok_or_else(|| {
                        parse_err(path, format!("unknown PLY type '{}'", parts[2]))
                    })?;
                    let item_ty = PlyType::from_name(parts[3]).ok_or_else(|| {
                        parse_err(path, format!("unknown PLY type '{}'", parts[3]))
                    })?;
                    el.properties.push(PlyProperty::List { count_ty, item_ty });
                } else {
                    let ty = PlyType::from_name(parts[1]).ok_or_else(|| {
                        parse_err(path, format!("unknown PLY type '{}'", parts[1]))
                    })?;
                    el.properties.push(PlyProperty::Scalar {
                        name: parts[2].to_string(),
                        ty,
                    });
                }
            }
            _ => {}
        }
    }
    let format = format.ok_or_else(|| parse_err(path, "PLY header has no format line"))?;
    // Body starts after the end_header line's newline.
    let mut body_start = header_end;
    if raw.get(body_start) == Some(&b'\r') {
        body_start += 1;
    }
    if raw.get(body_start) == Some(&b'\n') {
        body_start += 1;
    }
    let body = &raw[body_start..];

    let mut mesh = RawMesh::default();
    match format {
        "ascii" => {
            let body_text = String::from_utf8_lossy(body);
            let mut lines = body_text.lines();
            ply_rows(path, &elements, &mut mesh, |el| {
                let line = lines
                    .next()
                    .ok_or_else(|| parse_err(path, "PLY ascii body ended early"))?;
                let tokens: Vec<&str> = line.split_whitespace().collect();
                let mut pos = 0usize;
                let mut scalars = Vec::new();
                let mut lists = Vec::new();
                for prop in &el.properties {
                    match prop {
                        PlyProperty::Scalar { .. } => {
                            let tok = tokens.get(pos).ok_or_else(|| {
                                parse_err(path, "PLY ascii row has too few values")
                            })?;
                            scalars.push(
                                tok.parse::<f64>().map_err(|_| {
                                    parse_err(path, format!("bad PLY number '{tok}'"))
                                })?,
                            );
                            pos += 1;
                        }
                        PlyProperty::List { .. } => {
                            let tok = tokens.get(pos).ok_or_else(|| {
                                parse_err(path, "PLY ascii row has too few values")
                            })?;
                            let n: usize = tok.parse().map_err(|_| {
                                parse_err(path, format!("bad PLY list count '{tok}'"))
                            })?;
                            let mut items = Vec::with_capacity(n);
                            for _ in 0..n {
                                pos += 1;
                                let tok = tokens.get(pos).ok_or_else(|| {
                                    parse_err(path, "PLY ascii list is truncated")
                                })?;
                                items.push(tok.parse::<i64>().map_err(|_| {
                                    parse_err(path, format!("bad PLY number '{tok}'"))
                                })?);
                            }
                            pos += 1;
                            lists.push(items);
                        }
                    }
                }
                Ok((scalars, lists))
            })?;
        }
        "binary_little_endian" | "binary_big_endian" => {
            let little = format == "binary_little_endian";
            let mut pos = 0usize;
            ply_rows(path, &elements, &mut mesh, |el| {
                let mut scalars = Vec::new();
                let mut lists = Vec::new();
                for prop in &el.properties {
                    match prop {
                        PlyProperty::Scalar { ty, .. } => scalars.push(
                            read_binary_scalar(body, &mut pos, *ty, little)
                                .ok_or_else(|| parse_err(path, "PLY binary body ended early"))?,
                        ),
                        PlyProperty::List { count_ty, item_ty } => {
                            let n = read_binary_scalar(body, &mut pos, *count_ty, little)
                                .ok_or_else(|| parse_err(path, "PLY binary body ended early"))?;
                            if n < 0.0 || n > 1_000_000.0 {
                                return Err(parse_err(path, "PLY list count out of range"));
                            }
                            let mut items = Vec::with_capacity(n as usize);
                            for _ in 0..n as usize {
                                let v = read_binary_scalar(body, &mut pos, *item_ty, little)
                                    .ok_or_else(|| {
                                        parse_err(path, "PLY binary body ended early")
                                    })?;
                                items.push(v as i64);
                            }
                            lists.push(items);
                        }
                    }
                }
                Ok((scalars, lists))
            })?;
        }
        other => {
            return Err(parse_err(path, format!("unsupported PLY format '{other}'")));
        }
    }
    Ok(mesh)
}

/// Calls `read_row` for every element row and converts vertex/face rows.
fn ply_rows(
    path: &Path,
    elements: &[PlyElement],
    mesh: &mut RawMesh,
    mut read_row: impl FnMut(&PlyElement) -> Result<(Vec<f64>, Vec<Vec<i64>>), CadError>,
) -> Result<(), CadError> {
    for el in elements {
        for _ in 0..el.count {
            let (scalars, lists) = read_row(el)?;
            ply_row_to_mesh(path, el, &scalars, &lists, mesh)?;
        }
    }
    Ok(())
}

fn read_binary_scalar(body: &[u8], pos: &mut usize, ty: PlyType, little: bool) -> Option<f64> {
    let len = ty.byte_len();
    let bytes = body.get(*pos..*pos + len)?;
    *pos += len;
    // Rebuild the integer bit pattern, then reinterpret it per type.
    let mut bits: u64 = 0;
    for (i, &b) in bytes.iter().enumerate() {
        let shift = if little { i * 8 } else { (len - 1 - i) * 8 };
        bits |= u64::from(b) << shift;
    }
    Some(match ty {
        PlyType::Int8 => bits as u8 as i8 as f64,
        PlyType::Uint8 => bits as u8 as f64,
        PlyType::Int16 => bits as u16 as i16 as f64,
        PlyType::Uint16 => bits as u16 as f64,
        PlyType::Int32 => bits as u32 as i32 as f64,
        PlyType::Uint32 => bits as u32 as f64,
        PlyType::Float32 => f32::from_bits(bits as u32) as f64,
        PlyType::Float64 => f64::from_bits(bits),
    })
}

/// Turns one decoded PLY row into mesh data. Only the `vertex` element
/// (x/y/z scalars) and the `face` element (vertex index list) are
/// kept; other elements are read and dropped.
fn ply_row_to_mesh(
    path: &Path,
    el: &PlyElement,
    scalars: &[f64],
    lists: &[Vec<i64>],
    mesh: &mut RawMesh,
) -> Result<(), CadError> {
    match el.name.as_str() {
        "vertex" => {
            let mut point = [0.0f64; 3];
            let mut found = [false; 3];
            let names = el.properties.iter().filter_map(|p| match p {
                PlyProperty::Scalar { name, .. } => Some(name.as_str()),
                PlyProperty::List { .. } => None,
            });
            for (name, value) in names.zip(scalars.iter()) {
                let slot = match name {
                    "x" => 0,
                    "y" => 1,
                    "z" => 2,
                    _ => continue,
                };
                point[slot] = *value;
                found[slot] = true;
            }
            if !found.iter().all(|&f| f) {
                return Err(parse_err(
                    path,
                    "PLY vertex element needs x, y and z properties",
                ));
            }
            mesh.vertices.push(point);
        }
        "face" => {
            let indices = lists
                .first()
                .ok_or_else(|| parse_err(path, "PLY face element has no vertex index list"))?;
            if indices.len() < 3 {
                return Err(parse_err(path, "PLY face has fewer than 3 vertex indices"));
            }
            // A PLY index is unsigned; a negative value means the file is
            // corrupt. It used to be mapped to `usize::MAX`, so validation
            // reported an out-of-range index of 18446744073709551615 instead of
            // the file's actual `-3`. Refuse it here with the real number.
            let mut idx: Vec<usize> = Vec::with_capacity(indices.len());
            for &i in indices.iter() {
                match usize::try_from(i) {
                    Ok(v) => idx.push(v),
                    Err(_) => return Err(parse_err(
                        path,
                        format!(
                            "PLY face has a negative vertex index ({i}); PLY indices are unsigned"
                        ),
                    )),
                }
            }
            for w in 1..idx.len() - 1 {
                mesh.triangles.push([idx[0], idx[w], idx[w + 1]]);
            }
        }
        _ => {}
    }
    Ok(())
}

fn parse_obj(path: &Path, raw: &[u8]) -> Result<RawMesh, CadError> {
    let text = String::from_utf8_lossy(raw);
    let mut mesh = RawMesh::default();
    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let mut parts = line.splitn(2, char::is_whitespace);
        let keyword = parts.next().unwrap_or("");
        let rest = parts.next().unwrap_or("").trim();
        match keyword {
            "v" => {
                let mut coords = [0.0f64; 3];
                let mut n = 0usize;
                for tok in rest.split_whitespace().take(3) {
                    coords[n] = tok
                        .parse::<f64>()
                        .map_err(|_| parse_err(path, format!("bad OBJ vertex number '{tok}'")))?;
                    n += 1;
                }
                if n < 3 {
                    return Err(parse_err(path, "OBJ vertex line has fewer than 3 numbers"));
                }
                mesh.vertices.push(coords);
            }
            "f" => {
                // Face tokens are v, v/vt, v//vn, or v/vt/vn. Indices
                // are 1-based; negative indices count from the end.
                let mut idx: Vec<usize> = Vec::new();
                for tok in rest.split_whitespace() {
                    let head = tok.split('/').next().unwrap_or("");
                    if head.is_empty() {
                        return Err(parse_err(path, format!("bad OBJ face index '{tok}'")));
                    }
                    let raw_idx: i64 = head
                        .parse()
                        .map_err(|_| parse_err(path, format!("bad OBJ face index '{tok}'")))?;
                    let resolved = if raw_idx > 0 {
                        (raw_idx - 1) as usize
                    } else if raw_idx < 0 {
                        match mesh
                            .vertices
                            .len()
                            .checked_sub(raw_idx.unsigned_abs() as usize)
                        {
                            Some(v) => v,
                            None => {
                                return Err(parse_err(
                                    path,
                                    format!("OBJ face index {raw_idx} is out of range"),
                                ))
                            }
                        }
                    } else {
                        return Err(parse_err(path, "OBJ face index 0 is invalid"));
                    };
                    idx.push(resolved);
                }
                if idx.len() < 3 {
                    return Err(parse_err(path, "OBJ face has fewer than 3 vertices"));
                }
                for w in 1..idx.len() - 1 {
                    mesh.triangles.push([idx[0], idx[w], idx[w + 1]]);
                }
            }
            _ => {}
        }
    }
    Ok(mesh)
}

/// A 3MF file is a ZIP package (Open Packaging Conventions). We read
/// the central directory, take the model part (`*.model`, usually
/// `3D/3dmodel.model`), and inflate it if needed. Entry sizes are
/// capped so a crafted package cannot expand without bound. CRCs are
/// not checked; the mesh checks below are the safety net.
const MAX_3MF_ENTRY_BYTES: usize = 64 * 1024 * 1024;

fn parse_3mf(path: &Path, raw: &[u8]) -> Result<RawMesh, CadError> {
    let (_name, data) = zip_model_entry(path, raw)?;
    let xml = String::from_utf8_lossy(&data).into_owned();
    parse_3mf_model_xml(path, &xml)
}

fn u16le(b: &[u8], at: usize) -> Option<u16> {
    b.get(at..at + 2).map(|s| u16::from_le_bytes([s[0], s[1]]))
}
fn u32le(b: &[u8], at: usize) -> Option<u32> {
    b.get(at..at + 4)
        .map(|s| u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

/// Finds the model part (`*.model`) in a ZIP package and returns its bytes.
fn zip_model_entry(path: &Path, raw: &[u8]) -> Result<(String, Vec<u8>), CadError> {
    fn need<T>(value: Option<T>, path: &Path) -> Result<T, CadError> {
        value.ok_or_else(|| parse_err(path, "truncated 3MF file"))
    }
    // End of central directory record: signature PK\x05\x06. Search the last 64 KiB.
    let search_from = raw.len().saturating_sub(65_557);
    let eocd = raw[search_from..]
        .windows(4)
        .rposition(|w| w == b"PK\x05\x06")
        .map(|p| search_from + p)
        .ok_or_else(|| parse_err(path, "not a 3MF file (no ZIP end-of-directory record)"))?;
    let cd_size = need(u32le(raw, eocd + 12), path)? as usize;
    let cd_offset = need(u32le(raw, eocd + 16), path)? as usize;
    let cd_end = cd_offset
        .checked_add(cd_size)
        .ok_or_else(|| parse_err(path, "3MF central directory offset overflow"))?;
    if cd_end > raw.len() {
        return Err(parse_err(
            path,
            "3MF central directory runs past end of file",
        ));
    }

    // Walk the central directory; the first name ending in ".model" wins.
    let mut p = cd_offset;
    let entry = loop {
        if p + 46 > cd_end || &raw[p..p + 4] != b"PK\x01\x02" {
            break None;
        }
        let method = need(u16le(raw, p + 10), path)?;
        let expected_crc = need(u32le(raw, p + 16), path)?;
        let comp_size = need(u32le(raw, p + 20), path)? as usize;
        let name_len = need(u16le(raw, p + 28), path)? as usize;
        let extra_len = need(u16le(raw, p + 30), path)? as usize;
        let comment_len = need(u16le(raw, p + 32), path)? as usize;
        let local_offset = need(u32le(raw, p + 42), path)? as usize;
        let name_bytes = need(raw.get(p + 46..p + 46 + name_len), path)?;
        let name = String::from_utf8_lossy(name_bytes).into_owned();
        p += 46 + name_len + extra_len + comment_len;
        if name.to_ascii_lowercase().ends_with(".model") {
            break Some((name, method, expected_crc, comp_size, local_offset));
        }
    };
    let (name, method, expected_crc, comp_size, local_offset) =
        entry.ok_or_else(|| parse_err(path, "3MF package has no model part"))?;

    // Local header: PK\x03\x04, name len at +26, extra len at +28.
    if raw.get(local_offset..local_offset + 4) != Some(b"PK\x03\x04") {
        return Err(parse_err(path, "3MF local file header is missing"));
    }
    let data_start = local_offset
        + 30
        + need(u16le(raw, local_offset + 26), path)? as usize
        + need(u16le(raw, local_offset + 28), path)? as usize;
    let comp = need(raw.get(data_start..data_start + comp_size), path)?;
    let data = match method {
        0 => comp.to_vec(),
        8 => miniz_oxide::inflate::decompress_to_vec_with_limit(comp, MAX_3MF_ENTRY_BYTES)
            .map_err(|e| parse_err(path, format!("3MF entry '{name}' does not inflate: {e}")))?,
        other => {
            return Err(parse_err(
                path,
                format!("3MF entry '{name}' uses unsupported compression method {other}"),
            ))
        }
    };
    let actual_crc = crc32_ieee(&data);
    if actual_crc != expected_crc {
        return Err(parse_err(
            path,
            format!(
                "3MF entry '{name}' CRC-32 mismatch (expected {expected_crc:#010x}, got {actual_crc:#010x})"
            ),
        ));
    }
    Ok((name, data))
}

/// Standard IEEE-802.3 CRC-32 used by ZIP / 3MF OPC containers.
fn crc32_ieee(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFF_u32;
    for &b in bytes {
        crc ^= u32::from(b);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// Reads a 3MF core model document in build coordinates.
///
/// Objects hold either a mesh or components referencing other objects;
/// `<build><item>` elements place objects, and both items and
/// components may carry a `transform` (12 numbers, row-vector matrix:
/// `x' = m00*x + m10*y + m20*z + m30`, and so on). Transforms are
/// applied, each placed instance gets its own vertex offset (triangle
/// indices in a 3MF mesh are local to that mesh, so merging without
/// offsets silently welds later objects onto the first one's
/// vertices), and a mirrored instance (negative determinant) has its
/// winding flipped back so the volume stays positive. An item or
/// component naming an unknown object, a malformed transform, and a
/// component cycle are refused by name. Objects the build never
/// references are not merged; the report notes how many were left
/// out. A document with no `<build>` items falls back to merging
/// every object as stored, with a note saying so.
fn parse_3mf_model_xml(path: &Path, xml: &str) -> Result<RawMesh, CadError> {
    fn attr<'a>(tag: &'a str, key: &str) -> Option<&'a str> {
        // key="value" / key='value'; the value may contain spaces
        // (a transform is 12 numbers), so scan for the quoted span
        // instead of splitting the tag on whitespace. The key must
        // start at a word boundary so `id` does not match `objectid`.
        let pat = format!("{key}=");
        let mut from = 0;
        while let Some(at) = tag[from..].find(&pat).map(|i| from + i) {
            let boundary = at == 0
                || !tag.as_bytes()[at - 1].is_ascii_alphanumeric()
                    && tag.as_bytes()[at - 1] != b'_';
            let rest = &tag[at + pat.len()..];
            if boundary {
                if let Some(quoted) = rest.strip_prefix('"').or_else(|| rest.strip_prefix('\'')) {
                    let quote = rest.as_bytes()[0] as char;
                    if let Some(end) = quoted.find(quote) {
                        return Some(&quoted[..end]);
                    }
                }
                return None;
            }
            from = at + pat.len();
        }
        None
    }
    fn attr_f64(path: &Path, tag: &str, key: &str) -> Result<f64, CadError> {
        attr(tag, key)
            .ok_or_else(|| parse_err(path, format!("3MF element is missing '{key}' attribute")))?
            .parse::<f64>()
            .map_err(|_| parse_err(path, format!("bad 3MF number for '{key}'")))
    }
    fn attr_usize(path: &Path, tag: &str, key: &str) -> Result<usize, CadError> {
        attr(tag, key)
            .ok_or_else(|| parse_err(path, format!("3MF element is missing '{key}' attribute")))?
            .parse::<usize>()
            .map_err(|_| parse_err(path, format!("bad 3MF integer for '{key}'")))
    }

    /// Row-vector affine transform, 3MF order m00..m32.
    type Mat = [f64; 12];
    const IDENTITY: Mat = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0];
    fn parse_transform(path: &Path, tag: &str, owner: &str) -> Result<Option<Mat>, CadError> {
        let Some(raw) = attr(tag, "transform") else {
            return Ok(None);
        };
        let parts: Vec<&str> = raw.split_whitespace().collect();
        if parts.len() != 12 {
            return Err(parse_err(
                path,
                format!(
                    "3MF {owner} transform has {} number(s), expected 12: '{raw}'",
                    parts.len()
                ),
            ));
        }
        let mut m = [0.0; 12];
        for (slot, part) in m.iter_mut().zip(&parts) {
            *slot = part.parse::<f64>().map_err(|_| {
                parse_err(
                    path,
                    format!("3MF {owner} transform is not a number: '{part}'"),
                )
            })?;
            if !slot.is_finite() {
                return Err(parse_err(
                    path,
                    format!("3MF {owner} transform is not finite: '{part}'"),
                ));
            }
        }
        Ok(Some(m))
    }
    fn apply(m: &Mat, v: [f64; 3]) -> [f64; 3] {
        [
            m[0] * v[0] + m[3] * v[1] + m[6] * v[2] + m[9],
            m[1] * v[0] + m[4] * v[1] + m[7] * v[2] + m[10],
            m[2] * v[0] + m[5] * v[1] + m[8] * v[2] + m[11],
        ]
    }
    /// `outer` after `inner`: a point is placed by the component
    /// transform first, then by the build item's.
    fn compose(outer: &Mat, inner: &Mat) -> Mat {
        let mut m = [0.0; 12];
        for col in 0..3 {
            for row in 0..3 {
                m[row * 3 + col] = (0..3)
                    .map(|k| inner[row * 3 + k] * outer[k * 3 + col])
                    .sum();
            }
            m[9 + col] = (0..3)
                .map(|k| inner[9 + k] * outer[k * 3 + col])
                .sum::<f64>()
                + outer[9 + col];
        }
        m
    }
    fn determinant(m: &Mat) -> f64 {
        m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6])
            + m[2] * (m[3] * m[7] - m[4] * m[6])
    }

    #[derive(Default)]
    struct Object3mf {
        vertices: Vec<[f64; 3]>,
        triangles: Vec<[usize; 3]>,
        components: Vec<(String, Option<Mat>)>,
    }

    let mut objects: Vec<(String, Object3mf)> = Vec::new();
    let mut items: Vec<(String, Option<Mat>)> = Vec::new();
    let mut current: Option<usize> = None;
    let mut in_build = false;
    let mut pos = 0usize;
    while let Some(start) = xml[pos..].find('<').map(|i| pos + i) {
        let end = match xml[start..].find('>') {
            Some(e) => start + e,
            None => break,
        };
        let tag = &xml[start..=end];
        let body = tag.trim_start_matches('<').trim();
        let closing = body.starts_with('/');
        let name = body
            .trim_start_matches('/')
            .split_whitespace()
            .next()
            .unwrap_or("")
            .trim_end_matches(['/', '>']);
        match (name, closing) {
            ("object", false) => {
                let id = attr(tag, "id")
                    .ok_or_else(|| parse_err(path, "3MF <object> is missing 'id' attribute"))?
                    .to_string();
                if objects.iter().any(|(existing, _)| *existing == id) {
                    return Err(parse_err(
                        path,
                        format!("3MF object id '{id}' is defined twice"),
                    ));
                }
                objects.push((id, Object3mf::default()));
                current = Some(objects.len() - 1);
            }
            ("object", true) => current = None,
            ("build", false) => in_build = true,
            ("build", true) => in_build = false,
            ("vertex", false) => {
                let Some(at) = current else {
                    return Err(parse_err(path, "3MF <vertex> outside any <object>"));
                };
                let v = [
                    attr_f64(path, tag, "x")?,
                    attr_f64(path, tag, "y")?,
                    attr_f64(path, tag, "z")?,
                ];
                objects[at].1.vertices.push(v);
            }
            ("triangle", false) => {
                let Some(at) = current else {
                    return Err(parse_err(path, "3MF <triangle> outside any <object>"));
                };
                let t = [
                    attr_usize(path, tag, "v1")?,
                    attr_usize(path, tag, "v2")?,
                    attr_usize(path, tag, "v3")?,
                ];
                objects[at].1.triangles.push(t);
            }
            ("component", false) => {
                let Some(at) = current else {
                    return Err(parse_err(path, "3MF <component> outside any <object>"));
                };
                let objectid = attr(tag, "objectid")
                    .ok_or_else(|| {
                        parse_err(path, "3MF <component> is missing 'objectid' attribute")
                    })?
                    .to_string();
                let owner = format!("component of object '{}'", objects[at].0);
                let transform = parse_transform(path, tag, &owner)?;
                objects[at].1.components.push((objectid, transform));
            }
            ("item", false) if in_build => {
                let objectid = attr(tag, "objectid")
                    .ok_or_else(|| parse_err(path, "3MF <item> is missing 'objectid' attribute"))?
                    .to_string();
                let owner = format!("build item for object '{objectid}'");
                let transform = parse_transform(path, tag, &owner)?;
                items.push((objectid, transform));
            }
            _ => {}
        }
        pos = end + 1;
    }

    if objects.is_empty() {
        return Err(parse_err(path, "3MF model has no <object> elements"));
    }

    let mut mesh = RawMesh::default();
    let mut transforms_applied = 0usize;
    // Recursive placement; a component cycle would otherwise recurse
    // until the stack gives out instead of naming the loop.
    fn place(
        path: &Path,
        objects: &[(String, Object3mf)],
        id: &str,
        transform: &Mat,
        stack: &mut Vec<String>,
        mesh: &mut RawMesh,
    ) -> Result<(), CadError> {
        if stack.iter().any(|seen| seen == id) {
            return Err(parse_err(
                path,
                format!("3MF component cycle: {} -> {id}", stack.join(" -> ")),
            ));
        }
        let Some((_, object)) = objects.iter().find(|(existing, _)| existing == id) else {
            return Err(parse_err(
                path,
                format!("3MF references object id '{id}', which the model does not define"),
            ));
        };
        if !object.vertices.is_empty() || !object.triangles.is_empty() {
            let offset = mesh.vertices.len();
            for v in &object.vertices {
                mesh.vertices.push(apply(transform, *v));
            }
            let mirrored = determinant(transform) < 0.0;
            for t in &object.triangles {
                let placed = [t[0] + offset, t[1] + offset, t[2] + offset];
                mesh.triangles.push(if mirrored {
                    [placed[0], placed[2], placed[1]]
                } else {
                    placed
                });
            }
        }
        stack.push(id.to_string());
        for (child, child_transform) in &object.components {
            let combined = match child_transform {
                Some(inner) => compose(transform, inner),
                None => *transform,
            };
            place(path, objects, child, &combined, stack, mesh)?;
        }
        stack.pop();
        Ok(())
    }

    if items.is_empty() {
        mesh.notes
            .push("3MF model has no <build> items; every object was merged as stored".to_string());
        for (id, _) in &objects {
            place(path, &objects, id, &IDENTITY, &mut Vec::new(), &mut mesh)?;
        }
    } else {
        let mut referenced: Vec<&str> = Vec::new();
        for (id, transform) in &items {
            if transform.is_some_and(|m| m != IDENTITY) {
                transforms_applied += 1;
            }
            referenced.push(id.as_str());
            place(
                path,
                &objects,
                id,
                &transform.unwrap_or(IDENTITY),
                &mut Vec::new(),
                &mut mesh,
            )?;
        }
        // Component transforms count too; walk the definitions once.
        transforms_applied += objects
            .iter()
            .flat_map(|(_, o)| &o.components)
            .filter(|(_, t)| t.is_some_and(|m| m != IDENTITY))
            .count();
        let mut reachable: Vec<&str> = referenced.clone();
        let mut frontier: Vec<&str> = referenced;
        while let Some(id) = frontier.pop() {
            if let Some((_, object)) = objects.iter().find(|(existing, _)| existing == id) {
                for (child, _) in &object.components {
                    if !reachable.contains(&child.as_str()) {
                        reachable.push(child.as_str());
                        frontier.push(child.as_str());
                    }
                }
            }
        }
        let unreferenced = objects
            .iter()
            .filter(|(id, _)| !reachable.contains(&id.as_str()))
            .count();
        if unreferenced > 0 {
            mesh.notes.push(format!(
                "3MF build does not reference {unreferenced} object(s); \
                 only build items were merged"
            ));
        }
    }
    if transforms_applied > 0 {
        mesh.notes.push(format!(
            "3MF transform(s) applied: {transforms_applied} build item/component \
             transform(s); geometry is in build coordinates"
        ));
    }
    if mesh.vertices.is_empty() || mesh.triangles.is_empty() {
        return Err(parse_err(
            path,
            "3MF build places no mesh geometry (no vertices/triangles)",
        ));
    }
    Ok(mesh)
}

/// Applies the requested small repairs to a parsed mesh. Every change
/// adds one line to `repairs`. Order matters: merge points first (it
/// can create degenerate faces), then drop those faces, then fix
/// winding, then fill small holes. Bad indices are left for
/// validation to report; repair never guesses a point.
fn repair_mesh(
    vertices: &mut Vec<[f64; 3]>,
    triangles: &mut Vec<[usize; 3]>,
    options: RepairOptions,
    repairs: &mut Vec<String>,
) {
    if options.merge_duplicate_vertices {
        let mut seen: HashMap<[u64; 3], usize> = HashMap::new();
        let mut remap: Vec<usize> = Vec::with_capacity(vertices.len());
        let mut kept: Vec<[f64; 3]> = Vec::new();
        for v in vertices.iter() {
            // Exact bits: equal points merge, near points do not.
            let key = [v[0].to_bits(), v[1].to_bits(), v[2].to_bits()];
            match seen.get(&key) {
                Some(&first) => remap.push(first),
                None => {
                    let id = kept.len();
                    seen.insert(key, id);
                    kept.push(*v);
                    remap.push(id);
                }
            }
        }
        let merged = vertices.len() - kept.len();
        if merged > 0 {
            for tri in triangles.iter_mut() {
                for slot in tri.iter_mut() {
                    // Repair only touches in-range indices.
                    if let Some(&mapped) = remap.get(*slot) {
                        *slot = mapped;
                    }
                }
            }
            *vertices = kept;
            repairs.push(format!(
                "merged {merged} duplicate vertices ({} -> {} vertices)",
                remap.len(),
                vertices.len()
            ));
        }
    }

    if options.drop_degenerate_triangles {
        let mut kept: Vec<[usize; 3]> = Vec::with_capacity(triangles.len());
        let mut dropped = 0usize;
        for tri in triangles.iter() {
            let degenerate = tri[0] == tri[1] || tri[1] == tri[2] || tri[2] == tri[0];
            let zero_area = !degenerate
                && tri.iter().all(|&i| i < vertices.len())
                && triangle_area2(vertices, *tri) < 1e-12;
            if degenerate || zero_area {
                dropped += 1;
            } else {
                kept.push(*tri);
            }
        }
        if dropped > 0 {
            repairs.push(format!("dropped {dropped} degenerate triangles"));
            *triangles = kept;
        }
    }

    if options.fix_orientation {
        fix_orientation(triangles, repairs);
    }

    if options.max_hole_edges > 0 {
        fill_small_holes(triangles, options.max_hole_edges, repairs);
    }
}

/// Makes face winding agree across shared edges. The first face keeps
/// its winding; each neighbour that disagrees is flipped. Faces in a
/// separate island keep their own first-face winding. A fully inward
/// mesh stays inward here; validation flips it and reports that.
fn fix_orientation(triangles: &mut [[usize; 3]], repairs: &mut Vec<String>) {
    let mut visited = vec![false; triangles.len()];
    let mut flipped = 0usize;
    for start in 0..triangles.len() {
        if visited[start] {
            continue;
        }
        visited[start] = true;
        let mut stack = vec![start];
        while let Some(cur) = stack.pop() {
            // Neighbours by shared undirected edge.
            let mut neighbours: Vec<usize> = Vec::new();
            for (i, tri) in triangles.iter().enumerate() {
                if i == cur || visited[i] {
                    continue;
                }
                let shared = [0, 1, 2].iter().any(|&k| {
                    let (u, v) = (triangles[cur][k], triangles[cur][(k + 1) % 3]);
                    tri.contains(&u) && tri.contains(&v)
                });
                if shared {
                    neighbours.push(i);
                }
            }
            for next in neighbours {
                if visited[next] {
                    continue;
                }
                visited[next] = true;
                // Find the shared edge in both faces.
                for k in 0..3 {
                    let (u, v) = (triangles[cur][k], triangles[cur][(k + 1) % 3]);
                    let ntri = triangles[next];
                    let same_dir = (0..3).any(|m| ntri[m] == u && ntri[(m + 1) % 3] == v);
                    let opp_dir = (0..3).any(|m| ntri[m] == v && ntri[(m + 1) % 3] == u);
                    if same_dir && !opp_dir {
                        triangles[next].swap(1, 2);
                        flipped += 1;
                    }
                    if same_dir || opp_dir {
                        break;
                    }
                }
                stack.push(next);
            }
        }
    }
    if flipped > 0 {
        repairs.push(format!(
            "flipped {flipped} triangles to match neighbour winding"
        ));
    }
}

/// Fan-fills each boundary loop of at most `max_edges` edges from the
/// loop's first point. Larger loops are left open and reported by
/// validation.
fn fill_small_holes(triangles: &mut Vec<[usize; 3]>, max_edges: usize, repairs: &mut Vec<String>) {
    let counts = undirected_edge_counts(triangles);
    let mut next: HashMap<usize, Vec<usize>> = HashMap::new();
    for tri in triangles.iter() {
        for k in 0..3 {
            let (u, v) = (tri[k], tri[(k + 1) % 3]);
            if counts.get(&edge_key(u, v)) == Some(&1) {
                next.entry(u).or_default().push(v);
            }
        }
    }
    let mut used: std::collections::HashSet<usize> = std::collections::HashSet::new();
    for &start in next.keys() {
        if used.contains(&start) {
            continue;
        }
        // Walk the loop by following unique boundary edges.
        let mut loop_pts = vec![start];
        let mut cur = start;
        let mut ok = true;
        loop {
            // A boundary point may have no outgoing boundary edge
            // (branching boundary). That loop cannot be filled.
            let Some(outs) = next.get(&cur) else {
                ok = false;
                break;
            };
            if outs.len() != 1 {
                ok = false;
                break;
            }
            let nxt = outs[0];
            if nxt == start {
                break;
            }
            if loop_pts.contains(&nxt) || loop_pts.len() > max_edges {
                ok = false;
                break;
            }
            loop_pts.push(nxt);
            cur = nxt;
        }
        for &p in &loop_pts {
            used.insert(p);
        }
        if !ok || loop_pts.len() < 3 || loop_pts.len() > max_edges {
            continue;
        }
        // Fan from the first point of the loop. The boundary edges
        // point round the hole in the order walked; the fill faces
        // must traverse them in the opposite direction to agree with
        // the faces that own the boundary edges, so reverse the loop.
        let rev: Vec<usize> = loop_pts.iter().rev().copied().collect();
        let mut added = 0usize;
        for w in 1..rev.len() - 1 {
            triangles.push([rev[0], rev[w], rev[w + 1]]);
            added += 1;
        }
        if added > 0 {
            repairs.push(format!(
                "closed a hole of {} boundary edges with {added} triangles",
                loop_pts.len()
            ));
        }
    }
}

fn triangle_area2(vertices: &[[f64; 3]], tri: [usize; 3]) -> f64 {
    let a = vertices[tri[0]];
    let b = vertices[tri[1]];
    let c = vertices[tri[2]];
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let cross = [
        ab[1] * ac[2] - ab[2] * ac[1],
        ab[2] * ac[0] - ab[0] * ac[2],
        ab[0] * ac[1] - ab[1] * ac[0],
    ];
    (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt()
}

fn validate_mesh(
    path: &Path,
    sha256: String,
    units: CadUnits,
    raw: RawMesh,
    repair: RepairOptions,
) -> ValidatedMesh {
    let RawMesh {
        vertices,
        mut triangles,
        notes,
    } = raw;
    let scale = units.scale_to_meters();
    let mut vertices_m: Vec<[f64; 3]> = vertices
        .iter()
        .map(|v| [v[0] * scale, v[1] * scale, v[2] * scale])
        .collect();

    let mut repairs: Vec<String> = Vec::new();
    repair_mesh(&mut vertices_m, &mut triangles, repair, &mut repairs);

    let mut warnings = notes;
    let mut errors = Vec::new();

    if vertices_m.is_empty() || triangles.is_empty() {
        errors.push("mesh contains zero vertices or triangles".to_string());
    }

    // Out-of-range indices must fail loudly, never panic. Triangles
    // with a bad index are dropped from the geometry checks after
    // the error is recorded, so the report is still complete.
    let vertex_count = vertices_m.len();
    let bad_triangles = triangles
        .iter()
        .filter(|t| t.iter().any(|&i| i >= vertex_count))
        .count();
    if bad_triangles > 0 {
        errors.push(format!(
            "{bad_triangles} triangles reference a vertex index outside 0..{vertex_count}"
        ));
        triangles.retain(|t| t.iter().all(|&i| i < vertex_count));
    }

    let mut bbox_min = [f64::INFINITY; 3];
    let mut bbox_max = [f64::NEG_INFINITY; 3];
    let mut non_finite = false;
    for v in &vertices_m {
        for k in 0..3 {
            if !v[k].is_finite() {
                non_finite = true;
            }
            bbox_min[k] = bbox_min[k].min(v[k]);
            bbox_max[k] = bbox_max[k].max(v[k]);
        }
    }
    if non_finite {
        errors.push("mesh contains non-finite vertex coordinates".to_string());
    }
    if vertices_m.is_empty() {
        bbox_min = [0.0; 3];
        bbox_max = [0.0; 3];
    }

    // Bounding box sanity for airborne objects (0.01 m .. 100 m)
    if !vertices_m.is_empty() {
        let max_span = (0..3)
            .map(|k| bbox_max[k] - bbox_min[k])
            .fold(0.0_f64, f64::max);
        if max_span < 0.01 || max_span > 100.0 {
            warnings.push(format!(
                "bounding box max span {max_span:.4} m is outside expected 0.01..100.0 m aircraft range"
            ));
        }
    }

    // Degenerate triangles & edge manifoldness
    let degenerate_triangles = triangles
        .iter()
        .filter(|tri| triangle_area2(&vertices_m, **tri) < 1e-12)
        .count();
    let edge_counts = undirected_edge_counts(&triangles);

    if degenerate_triangles > 0 {
        errors.push(format!("found {degenerate_triangles} degenerate triangles"));
    }

    let boundary_edges = edge_counts.values().filter(|&&c| c == 1).count();
    let non_manifold_edges = edge_counts.values().filter(|&&c| c > 2).count();
    let watertight = boundary_edges == 0 && non_manifold_edges == 0 && !triangles.is_empty();
    if !watertight {
        errors.push(format!(
            "mesh is not watertight/manifold (boundary_edges={boundary_edges}, non_manifold_edges={non_manifold_edges})"
        ));
    }

    // Signed volume & center of mass
    let (mut signed_vol, mut com_accum) = compute_signed_volume_and_com(&vertices_m, &triangles);
    let mut normals_auto_flipped = false;
    if signed_vol < 0.0 {
        for tri in &mut triangles {
            tri.swap(1, 2);
        }
        let recomputed = compute_signed_volume_and_com(&vertices_m, &triangles);
        signed_vol = recomputed.0;
        com_accum = recomputed.1;
        normals_auto_flipped = true;
        info!(file = %path.display(), "auto-flipped inward mesh normals to positive volume");
        warnings.push("inward-facing normals detected and auto-flipped".to_string());
        repairs.push("flipped all triangles (inward normals) to positive volume".to_string());
    }

    if signed_vol <= 0.0 || !signed_vol.is_finite() {
        errors.push(format!(
            "mesh volume must be positive and finite (got {signed_vol})"
        ));
    }

    let center_of_mass_m = if signed_vol > 0.0 {
        [
            com_accum[0] / signed_vol,
            com_accum[1] / signed_vol,
            com_accum[2] / signed_vol,
        ]
    } else {
        [0.0, 0.0, 0.0]
    };

    if center_of_mass_m.iter().any(|x| !x.is_finite()) {
        errors.push("centre of mass is non-finite".to_string());
    }

    let triangle_count = triangles.len();
    let valid_for_solver = errors.is_empty();
    let report = CadValidationReport {
        file_path: path.display().to_string(),
        sha256,
        units,
        triangle_count,
        vertex_count: vertices_m.len(),
        degenerate_triangles,
        boundary_edges,
        non_manifold_edges,
        watertight,
        normals_auto_flipped,
        volume_m3: signed_vol,
        center_of_mass_m,
        bbox_min_m: bbox_min,
        bbox_max_m: bbox_max,
        warnings,
        repairs,
        errors,
        valid_for_solver,
    };

    ValidatedMesh {
        vertices_m,
        triangles,
        report,
    }
}

fn edge_key(u: usize, v: usize) -> (usize, usize) {
    if u < v {
        (u, v)
    } else {
        (v, u)
    }
}

/// Undirected edge use counts, for boundary and manifold checks.
fn undirected_edge_counts(triangles: &[[usize; 3]]) -> HashMap<(usize, usize), usize> {
    let mut map: HashMap<(usize, usize), usize> = HashMap::new();
    for tri in triangles {
        for k in 0..3 {
            *map.entry(edge_key(tri[k], tri[(k + 1) % 3])).or_insert(0) += 1;
        }
    }
    map
}

// ---------------------------------------------------------------------
// Parametric bodies (C4)
//
// Three closed bodies built from numbers. All dimensions are in
// metres. Each builder ends with the same `validate_mesh` checks as
// a loaded file, so a generated mesh must pass watertight, manifold,
// degenerate-triangle, volume, and centre-of-mass checks before it
// can be written or used. Builders fail with `CadError::InvalidBody`
// on impossible numbers; they never guess a missing value.

/// Airfoil section for a parametric wing. The coordinates and CST math come
/// from `blackbird_core::airfoil`, so the CAD loft and the 2D solver use one
/// section definition.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum WingAirfoilSpec {
    /// NACA 4-digit code (camber, camber position, thickness), e.g. "2412".
    Naca4 { code: String },
    /// UIUC `.dat` file (Selig or Lednicer), read through the core parser.
    UiucDat { path: String },
    /// Kulfan CST section sampled through the core sampler at `chord_points`.
    Cst {
        upper_weights: Vec<f64>,
        lower_weights: Vec<f64>,
        #[serde(default, skip_serializing_if = "is_zero_planform_angle")]
        dz_te: f64,
    },
}

/// Numbers for a wing: a tapered wing whose default section is symmetric
/// NACA 00XX (`thickness_ratio`), with an optional NACA 4-digit / UIUC `.dat`
/// / CST section and linear root-to-tip twist. Span runs along Y, chord along
/// X from the leading edge (x = 0) to the trailing edge (x = chord), and
/// thickness along Z.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WingParams {
    /// Total span along Y, in metres. Must be positive.
    pub span_m: f64,
    /// Chord at the centre, in metres. Must be positive.
    pub root_chord_m: f64,
    /// Chord at each tip, in metres. Must be positive and no more
    /// than the root chord.
    pub tip_chord_m: f64,
    /// Thickness ratio, for example 0.12 for NACA 0012. Must be
    /// between 0.02 and 0.40. Used by the default symmetric NACA 00XX
    /// section when `airfoil` is absent; an explicit `airfoil` section
    /// carries its own thickness.
    pub thickness_ratio: f64,
    /// Spanwise stations. Must be at least 2.
    pub span_stations: usize,
    /// Chordwise points in each surface half (upper and lower).
    /// Must be at least 4.
    pub chord_points: usize,
    /// Leading-edge sweep in degrees. Positive sweeps the tip aft (`+x`).
    ///
    /// The leading edge is placed at `x = |y| * tan(sweep)`, the **same**
    /// convention as `blackbird_solvers::vlm::stations_from_planform`, so the
    /// body the CAD builder lofts and the lattice the VLM solves describe one
    /// wing instead of two. A shear of the whole span (both tips go aft), not
    /// the signed `y * tan(sweep)` form that drew one tip forward.
    ///
    /// Not written when zero, so an unswept wing hashes and lofts exactly as
    /// it did before this field existed.
    #[serde(default, skip_serializing_if = "is_zero_planform_angle")]
    pub sweep_deg: f64,
    /// Dihedral in degrees. Positive raises each tip above the centreline.
    ///
    /// Placed at `z = |y| * tan(dihedral)`, matching the VLM station list. Not
    /// written when zero (see [`Self::sweep_deg`]).
    #[serde(default, skip_serializing_if = "is_zero_planform_angle")]
    pub dihedral_deg: f64,
    /// Section definition. Absent keeps the symmetric NACA 00XX section
    /// built from `thickness_ratio`, so old parameter JSON keeps its hash.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub airfoil: Option<WingAirfoilSpec>,
    /// Root incidence in degrees (positive raises the leading edge). Rotated
    /// about the local quarter-chord at `z_le`. Zero is not written.
    #[serde(default, skip_serializing_if = "is_zero_planform_angle")]
    pub root_incidence_deg: f64,
    /// Tip incidence in degrees. Incidence varies linearly from the root
    /// (at mid-span) to both tips; `tip < root` is washout. Rotated about
    /// the local quarter-chord at `z_le`. Zero is not written.
    #[serde(default, skip_serializing_if = "is_zero_planform_angle")]
    pub tip_incidence_deg: f64,
}

/// Serde skip for a planform angle that is exactly zero: an unswept, flat wing
/// must keep the hash it had before these fields existed.
fn is_zero_planform_angle(v: &f64) -> bool {
    *v == 0.0
}

/// The band over which `build_wing` will loft a swept or dihedral wing.
///
/// Past this, the planform is not the shear the VLM models: the solver has its
/// own, narrower band (`VLM_SWEEP_BAND_DEG` = (-45, 45), `VLM_DIHEDRAL_BAND_DEG`
/// = (-20, 20)) because lift past those is no longer the Kutta-Joukowski force
/// on the vortex line. `blackbird-cad` is standalone and does not link the
/// solver, so it refuses only a planform it cannot loft; preflight names the
/// solve band on top of that.
pub const WING_DIHEDRAL_LOFT_BAND_DEG: (f64, f64) = (-89.0, 89.0);
/// See [`WING_DIHEDRAL_LOFT_BAND_DEG`].
pub const WING_SWEEP_LOFT_BAND_DEG: (f64, f64) = (-89.0, 89.0);
/// Incidence band `build_wing` will loft a twisted section through: the same
/// tangent limit as sweep and dihedral (past it the section chord projection
/// degenerates).
pub const WING_INCIDENCE_LOFT_BAND_DEG: (f64, f64) = (-89.0, 89.0);

/// Numbers for a fuselage tube. Length runs along X from the nose
/// (x = 0) to the tail (x = length). Each ring is a circle in the
/// YZ plane.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FuselageParams {
    /// Total length along X, in metres. Must be positive.
    pub length_m: f64,
    /// Largest radius, in metres. Must be positive.
    pub max_radius_m: f64,
    /// Axial stations. Must be at least 4.
    pub axial_stations: usize,
    /// Points around each ring. Must be at least 6.
    pub radial_points: usize,
}

/// Numbers for a nacelle. Length runs along X. The body is a closed
/// revolved ring: an outer skin, a flat back face, an inner skin,
/// and a rounded lip at the front. It is a solid ring, not an open
/// duct, so the mesh stays watertight with no extra caps.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NacelleParams {
    /// Total length along X, in metres. Must be positive.
    pub length_m: f64,
    /// Outer radius, in metres. Must be positive.
    pub outer_radius_m: f64,
    /// Inner radius, in metres. Must be positive and smaller than
    /// the outer radius.
    pub inner_radius_m: f64,
    /// Axial stations per skin. Must be at least 2.
    pub axial_stations: usize,
    /// Points around each ring. Must be at least 6.
    pub radial_points: usize,
}

impl Default for WingParams {
    fn default() -> Self {
        Self {
            span_m: 10.0,
            root_chord_m: 1.5,
            tip_chord_m: 1.0,
            thickness_ratio: 0.12,
            span_stations: 9,
            chord_points: 24,
            sweep_deg: 0.0,
            dihedral_deg: 0.0,
            airfoil: None,
            root_incidence_deg: 0.0,
            tip_incidence_deg: 0.0,
        }
    }
}

impl Default for FuselageParams {
    fn default() -> Self {
        Self {
            length_m: 6.0,
            max_radius_m: 0.8,
            axial_stations: 13,
            radial_points: 24,
        }
    }
}

impl Default for NacelleParams {
    fn default() -> Self {
        Self {
            length_m: 2.0,
            outer_radius_m: 0.6,
            inner_radius_m: 0.45,
            axial_stations: 6,
            radial_points: 24,
        }
    }
}

/// Nose profile of a parametric rocket body.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum NoseShape {
    /// Straight cone: radius grows linearly from the tip to the body radius.
    #[default]
    Conical,
    /// Tangent ogive: circular arc tangent to the body tube at the base.
    /// Needs `nose_length_m >= body_radius_m` so the arc reaches the axis.
    Ogive,
}

fn default_rocket_length_m() -> f64 {
    1.0
}
fn default_rocket_body_diameter_m() -> f64 {
    0.1
}
fn default_rocket_nose_length_m() -> f64 {
    0.2
}
fn default_rocket_nose_stations() -> usize {
    10
}
fn default_rocket_body_axial_stations() -> usize {
    8
}
fn default_rocket_radial_points() -> usize {
    24
}
fn default_rocket_fin_count() -> usize {
    4
}
fn default_rocket_fin_root_chord_m() -> f64 {
    0.15
}
fn default_rocket_fin_tip_chord_m() -> f64 {
    0.075
}
fn default_rocket_fin_span_m() -> f64 {
    0.08
}
fn default_rocket_fin_thickness_m() -> f64 {
    0.004
}
fn default_rocket_motor_mount_length_m() -> f64 {
    0.25
}
fn default_rocket_motor_mount_outer_diameter_m() -> f64 {
    0.06
}
fn default_rocket_motor_mount_inner_diameter_m() -> f64 {
    0.05
}

/// Numbers for a parametric rocket body. Every field defaults to the
/// `Default` value below, so partial params JSON (an agent editing one
/// dimension) builds the stated rocket instead of refusing missing fields. The axis runs along X from the
/// nose tip at `x = 0` to the aft end at `x = length_m`. The body is one
/// closed outer skin (nose cone + body tube); each fin is a closed
/// trapezoidal plate with its trailing edge at `x = length_m`; the motor
/// mount is a closed annular tube inside the aft body tube with its aft
/// face at `x = length_m`. All shells wind outward at the source and
/// validate watertight.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RocketParams {
    /// Total length from nose tip to aft end, in metres. Must be positive.
    #[serde(default = "default_rocket_length_m")]
    pub length_m: f64,
    /// Outer body-tube diameter, in metres. Must be positive.
    #[serde(default = "default_rocket_body_diameter_m")]
    pub body_diameter_m: f64,
    /// Nose profile: `conical` or `ogive`.
    #[serde(default)]
    pub nose_shape: NoseShape,
    /// Nose length along X, in metres. Must be positive and smaller than
    /// `length_m`; an ogive also needs at least the body radius.
    #[serde(default = "default_rocket_nose_length_m")]
    pub nose_length_m: f64,
    /// Rings along the nose, excluding the tip apex. Must be at least 2.
    #[serde(default = "default_rocket_nose_stations")]
    pub nose_stations: usize,
    /// Rings along the body tube after the nose base, including the tail
    /// ring. Must be at least 1.
    #[serde(default = "default_rocket_body_axial_stations")]
    pub body_axial_stations: usize,
    /// Points around each ring. Must be at least 6.
    #[serde(default = "default_rocket_radial_points")]
    pub radial_points: usize,
    /// Number of fins. Must be 3 or 4.
    #[serde(default = "default_rocket_fin_count")]
    pub fin_count: usize,
    /// Fin root chord at the body, in metres. Must be positive and no
    /// longer than the body tube (the trailing edge sits at `length_m`).
    #[serde(default = "default_rocket_fin_root_chord_m")]
    pub fin_root_chord_m: f64,
    /// Fin tip chord, in metres. Must be positive and no more than the root
    /// chord. The trailing edge is straight across at `x = length_m`, so the
    /// leading edge sweeps aft by `root - tip`.
    #[serde(default = "default_rocket_fin_tip_chord_m")]
    pub fin_tip_chord_m: f64,
    /// Exposed fin span from the body surface to the tip, in metres.
    #[serde(default = "default_rocket_fin_span_m")]
    pub fin_span_m: f64,
    /// Fin plate thickness, in metres. Must be positive and smaller than
    /// the body radius (the root is embedded by one thickness so it meets
    /// the curved tube).
    #[serde(default = "default_rocket_fin_thickness_m")]
    pub fin_thickness_m: f64,
    /// Motor-mount tube length, in metres. Must be positive and no longer
    /// than the body tube.
    #[serde(default = "default_rocket_motor_mount_length_m")]
    pub motor_mount_length_m: f64,
    /// Motor-mount tube outer diameter, in metres. Must be positive and
    /// smaller than the body diameter so the tube fits inside the body.
    #[serde(default = "default_rocket_motor_mount_outer_diameter_m")]
    pub motor_mount_outer_diameter_m: f64,
    /// Motor-mount tube inner diameter, in metres. Must be positive and
    /// smaller than the outer diameter.
    #[serde(default = "default_rocket_motor_mount_inner_diameter_m")]
    pub motor_mount_inner_diameter_m: f64,
}

impl Default for RocketParams {
    fn default() -> Self {
        Self {
            length_m: 1.0,
            body_diameter_m: 0.1,
            nose_shape: NoseShape::Conical,
            nose_length_m: 0.2,
            nose_stations: 10,
            body_axial_stations: 8,
            radial_points: 24,
            fin_count: 4,
            fin_root_chord_m: 0.15,
            fin_tip_chord_m: 0.075,
            fin_span_m: 0.08,
            fin_thickness_m: 0.004,
            motor_mount_length_m: 0.25,
            motor_mount_outer_diameter_m: 0.06,
            motor_mount_inner_diameter_m: 0.05,
        }
    }
}

impl RocketParams {
    fn validate(&self) -> Result<(), CadError> {
        need_finite_positive("length_m", self.length_m)?;
        need_finite_positive("body_diameter_m", self.body_diameter_m)?;
        need_finite_positive("nose_length_m", self.nose_length_m)?;
        let body_radius = 0.5 * self.body_diameter_m;
        if self.nose_length_m >= self.length_m {
            return Err(CadError::InvalidBody(format!(
                "nose_length_m ({}) must be smaller than length_m ({}) so a body tube remains",
                self.nose_length_m, self.length_m
            )));
        }
        if self.nose_shape == NoseShape::Ogive && self.nose_length_m < body_radius {
            return Err(CadError::InvalidBody(format!(
                "nose_length_m ({}) must be at least the body radius ({}) for a tangent ogive",
                self.nose_length_m, body_radius
            )));
        }
        if self.nose_stations < 2 {
            return Err(CadError::InvalidBody(format!(
                "nose_stations must be at least 2 (got {})",
                self.nose_stations
            )));
        }
        if self.body_axial_stations < 1 {
            return Err(CadError::InvalidBody(format!(
                "body_axial_stations must be at least 1 (got {})",
                self.body_axial_stations
            )));
        }
        if self.radial_points < 6 {
            return Err(CadError::InvalidBody(format!(
                "radial_points must be at least 6 (got {})",
                self.radial_points
            )));
        }
        if self.fin_count != 3 && self.fin_count != 4 {
            return Err(CadError::InvalidBody(format!(
                "fin_count must be 3 or 4 (got {})",
                self.fin_count
            )));
        }
        need_finite_positive("fin_root_chord_m", self.fin_root_chord_m)?;
        need_finite_positive("fin_tip_chord_m", self.fin_tip_chord_m)?;
        need_finite_positive("fin_span_m", self.fin_span_m)?;
        need_finite_positive("fin_thickness_m", self.fin_thickness_m)?;
        if self.fin_tip_chord_m > self.fin_root_chord_m {
            return Err(CadError::InvalidBody(format!(
                "fin_tip_chord_m ({}) must not exceed fin_root_chord_m ({})",
                self.fin_tip_chord_m, self.fin_root_chord_m
            )));
        }
        let body_tube_length = self.length_m - self.nose_length_m;
        if self.fin_root_chord_m > body_tube_length {
            return Err(CadError::InvalidBody(format!(
                "fin_root_chord_m ({}) must not exceed the body tube length ({body_tube_length})",
                self.fin_root_chord_m
            )));
        }
        if self.fin_thickness_m >= body_radius {
            return Err(CadError::InvalidBody(format!(
                "fin_thickness_m ({}) must be smaller than the body radius ({body_radius})",
                self.fin_thickness_m
            )));
        }
        need_finite_positive("motor_mount_length_m", self.motor_mount_length_m)?;
        need_finite_positive(
            "motor_mount_outer_diameter_m",
            self.motor_mount_outer_diameter_m,
        )?;
        need_finite_positive(
            "motor_mount_inner_diameter_m",
            self.motor_mount_inner_diameter_m,
        )?;
        if self.motor_mount_length_m > body_tube_length {
            return Err(CadError::InvalidBody(format!(
                "motor_mount_length_m ({}) must not exceed the body tube length ({body_tube_length})",
                self.motor_mount_length_m
            )));
        }
        if self.motor_mount_outer_diameter_m >= self.body_diameter_m {
            return Err(CadError::InvalidBody(format!(
                "motor_mount_outer_diameter_m ({}) must be smaller than body_diameter_m ({})",
                self.motor_mount_outer_diameter_m, self.body_diameter_m
            )));
        }
        if self.motor_mount_inner_diameter_m >= self.motor_mount_outer_diameter_m {
            return Err(CadError::InvalidBody(format!(
                "motor_mount_inner_diameter_m ({}) must be smaller than motor_mount_outer_diameter_m ({})",
                self.motor_mount_inner_diameter_m, self.motor_mount_outer_diameter_m
            )));
        }
        Ok(())
    }
}

/// Barrowman nose normal-force slope per radian (classic Barrowman report:
/// 2.0 for conical and tangent-ogive noses with a sharp tip).
pub const BARROWMAN_NOSE_CN_ALPHA: f64 = 2.0;
/// Classic Barrowman nose CP fraction of nose length from the tip: conical
/// `2/3`, tangent ogive `0.466` (the standard approximation, stated as such).
pub const BARROWMAN_NOSE_CP_FRACTION_CONICAL: f64 = 2.0 / 3.0;
pub const BARROWMAN_NOSE_CP_FRACTION_OGIVE: f64 = 0.466;
/// Honest label carried by every Barrowman result: an engineering estimate,
/// not a validated aero result, and unrelated to the S2/S3/S4 gates.
pub const BARROWMAN_LABEL: &str = "Barrowman estimate (not validated aero; S2/S3/S4 unchanged)";

/// Barrowman centre of pressure for a rocket body (nose + fin set).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BarrowmanCp {
    pub nose_cn_alpha: f64,
    pub nose_cp_x_m: f64,
    pub fin_cn_alpha: f64,
    pub fin_cp_x_m: f64,
    pub total_cn_alpha: f64,
    /// Centre of pressure measured from the nose tip along +X, in metres.
    pub cp_x_m: f64,
    /// Stated assumptions for this estimate.
    pub assumptions: Vec<String>,
    pub label: String,
}

/// Barrowman static margin for a stated CG position and mass.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RocketStability {
    pub cp_x_m: f64,
    pub cg_x_m: f64,
    pub mass_kg: f64,
    pub body_diameter_m: f64,
    /// `cp_x_m - cg_x_m` in metres. Positive means CP is behind CG.
    pub static_margin_m: f64,
    /// `static_margin_m / body_diameter_m` in calibers.
    pub static_margin_calibers: f64,
    pub statically_stable: bool,
    pub barrowman: BarrowmanCp,
    pub label: String,
}

/// Computes the Barrowman centre of pressure for the rocket body.
///
/// This is the classic Barrowman estimate: nose `CN_alpha = 2` at
/// `2/3 L_nose` (conical) or `0.466 L_nose` (tangent ogive), plus the
/// fin-set normal-force slope and CP. The cylindrical body tube carries no
/// normal force and no boattail exists, so neither adds a term. The result
/// is an estimate, not validated aero; callers must show [`BARROWMAN_LABEL`].
pub fn barrowman_cp(params: &RocketParams) -> Result<BarrowmanCp, CadError> {
    params.validate()?;
    let body_radius = 0.5 * params.body_diameter_m;
    let nose_fraction = match params.nose_shape {
        NoseShape::Conical => BARROWMAN_NOSE_CP_FRACTION_CONICAL,
        NoseShape::Ogive => BARROWMAN_NOSE_CP_FRACTION_OGIVE,
    };
    let nose_cp_x_m = nose_fraction * params.nose_length_m;
    let nose_cn_alpha = BARROWMAN_NOSE_CN_ALPHA;

    let cr = params.fin_root_chord_m;
    let ct = params.fin_tip_chord_m;
    let s = params.fin_span_m;
    let d = params.body_diameter_m;
    let n = params.fin_count as f64;
    // Trailing edges are aligned at the tail, so the leading edge sweeps aft
    // by `cr - ct` from the root to the tip; the mid-chord line length is
    // `sqrt(s^2 + ((cr - ct) / 2)^2)`.
    let sweep_le = cr - ct;
    let mid_chord_axial = sweep_le + 0.5 * (ct - cr);
    let l_mid = (s * s + mid_chord_axial * mid_chord_axial).sqrt();
    let interference = 1.0 + body_radius / (body_radius + s);
    let fin_denom = 1.0 + (1.0 + (2.0 * l_mid / (cr + ct)).powi(2)).sqrt();
    let fin_cn_alpha = interference * 4.0 * n * (s / d).powi(2) / fin_denom;

    let root_le_x = params.length_m - cr;
    let fin_cp_x_m = root_le_x
        + sweep_le * (cr + 2.0 * ct) / (3.0 * (cr + ct))
        + (cr + ct - cr * ct / (cr + ct)) / 6.0;

    let total_cn_alpha = nose_cn_alpha + fin_cn_alpha;
    let cp_x_m = (nose_cn_alpha * nose_cp_x_m + fin_cn_alpha * fin_cp_x_m) / total_cn_alpha;

    Ok(BarrowmanCp {
        nose_cn_alpha,
        nose_cp_x_m,
        fin_cn_alpha,
        fin_cp_x_m,
        total_cn_alpha,
        cp_x_m,
        assumptions: vec![
            "subsonic, small alpha, attached flow, sharp-tip nose".to_string(),
            "body tube contributes no normal force; no boattail or shoulder transition".to_string(),
            "fin trailing edges aligned at the tail; 3 or 4 trapezoidal fins".to_string(),
            "conical nose CP = 2/3 L_nose; tangent ogive CP = 0.466 L_nose".to_string(),
        ],
        label: BARROWMAN_LABEL.to_string(),
    })
}

/// Computes the Barrowman CP and static margin for a stated CG position
/// (from the nose tip) and mass. Both inputs are required and validated;
/// a non-positive mass or a CG outside the body is refused by name.
///
/// The mass is recorded, not used by the Barrowman normal-force equations
/// (they give no mass-dependent CP). This is an estimate, not validated
/// aero; S2/S3/S4 are unchanged.
pub fn rocket_static_margin(
    params: &RocketParams,
    cg_x_m: f64,
    mass_kg: f64,
) -> Result<RocketStability, CadError> {
    let barrowman = barrowman_cp(params)?;
    if !cg_x_m.is_finite() || cg_x_m < 0.0 || cg_x_m > params.length_m {
        return Err(CadError::InvalidBody(format!(
            "cg_x_m must be finite and inside 0..=length_m ({}) (got {cg_x_m})",
            params.length_m
        )));
    }
    need_finite_positive("mass_kg", mass_kg)?;
    let static_margin_m = barrowman.cp_x_m - cg_x_m;
    let static_margin_calibers = static_margin_m / params.body_diameter_m;
    Ok(RocketStability {
        cp_x_m: barrowman.cp_x_m,
        cg_x_m,
        mass_kg,
        body_diameter_m: params.body_diameter_m,
        static_margin_m,
        static_margin_calibers,
        statically_stable: static_margin_m > 0.0,
        barrowman,
        label: BARROWMAN_LABEL.to_string(),
    })
}

fn need_finite_positive(name: &str, value: f64) -> Result<(), CadError> {
    if !value.is_finite() || value <= 0.0 {
        return Err(CadError::InvalidBody(format!(
            "{name} must be finite and positive (got {value})"
        )));
    }
    Ok(())
}

impl WingParams {
    /// Validate every wing loft input, naming the offending field.
    ///
    /// Public so a non-lofting consumer (the F9 `vlm --params` seam) refuses
    /// the same bad parameters the CAD builder refuses, instead of accepting
    /// geometry `build_wing` would reject.
    pub fn validate(&self) -> Result<(), CadError> {
        need_finite_positive("span_m", self.span_m)?;
        need_finite_positive("root_chord_m", self.root_chord_m)?;
        need_finite_positive("tip_chord_m", self.tip_chord_m)?;
        if self.tip_chord_m > self.root_chord_m {
            return Err(CadError::InvalidBody(format!(
                "tip_chord_m ({}) must not exceed root_chord_m ({})",
                self.tip_chord_m, self.root_chord_m
            )));
        }
        if !(0.02..=0.40).contains(&self.thickness_ratio) {
            return Err(CadError::InvalidBody(format!(
                "thickness_ratio must be between 0.02 and 0.40 (got {})",
                self.thickness_ratio
            )));
        }
        if self.span_stations < 2 {
            return Err(CadError::InvalidBody(format!(
                "span_stations must be at least 2 (got {})",
                self.span_stations
            )));
        }
        if self.chord_points < 4 {
            return Err(CadError::InvalidBody(format!(
                "chord_points must be at least 4 (got {})",
                self.chord_points
            )));
        }
        // A planform angle is a loft input: a non-finite one would shear every
        // station by NaN, and one at +-90 deg makes `tan` infinite so the tip
        // is at an unbounded `x`. Both are refused by name, never clamped.
        if !self.sweep_deg.is_finite() {
            return Err(CadError::InvalidBody(format!(
                "sweep_deg must be finite (got {})",
                self.sweep_deg
            )));
        }
        if !self.dihedral_deg.is_finite() {
            return Err(CadError::InvalidBody(format!(
                "dihedral_deg must be finite (got {})",
                self.dihedral_deg
            )));
        }
        let (s_lo, s_hi) = WING_SWEEP_LOFT_BAND_DEG;
        if !(s_lo..=s_hi).contains(&self.sweep_deg) {
            return Err(CadError::InvalidBody(format!(
                "sweep_deg {} is outside the loft band ({s_lo}, {s_hi}) deg; past it the                  leading edge is no longer a shear of the span",
                self.sweep_deg
            )));
        }
        let (d_lo, d_hi) = WING_DIHEDRAL_LOFT_BAND_DEG;
        if !(d_lo..=d_hi).contains(&self.dihedral_deg) {
            return Err(CadError::InvalidBody(format!(
                "dihedral_deg {} is outside the loft band ({d_lo}, {d_hi}) deg",
                self.dihedral_deg
            )));
        }
        for (field, angle) in [
            ("root_incidence_deg", self.root_incidence_deg),
            ("tip_incidence_deg", self.tip_incidence_deg),
        ] {
            if !angle.is_finite() {
                return Err(CadError::InvalidBody(format!(
                    "{field} must be finite (got {angle})"
                )));
            }
            let (lo, hi) = WING_INCIDENCE_LOFT_BAND_DEG;
            if !(lo..=hi).contains(&angle) {
                return Err(CadError::InvalidBody(format!(
                    "{field} {angle} is outside the loft band ({lo}, {hi}) deg"
                )));
            }
        }
        if let Some(spec) = &self.airfoil {
            match spec {
                WingAirfoilSpec::Naca4 { code } => {
                    Airfoil::naca4(code, self.chord_points.max(4))
                        .map_err(|e| CadError::InvalidBody(format!("airfoil: {e}")))?;
                }
                WingAirfoilSpec::UiucDat { path } => {
                    if path.trim().is_empty() {
                        return Err(CadError::InvalidBody(
                            "airfoil: uiuc_dat path must not be empty".to_string(),
                        ));
                    }
                }
                WingAirfoilSpec::Cst {
                    upper_weights,
                    lower_weights,
                    dz_te,
                } => {
                    if upper_weights.is_empty() || lower_weights.is_empty() {
                        return Err(CadError::InvalidBody(
                            "airfoil: cst upper_weights and lower_weights must not be empty"
                                .to_string(),
                        ));
                    }
                    if upper_weights.len() != lower_weights.len() {
                        return Err(CadError::InvalidBody(format!(
                            "airfoil: cst upper_weights has {} entries but lower_weights has {}",
                            upper_weights.len(),
                            lower_weights.len()
                        )));
                    }
                    if !dz_te.is_finite()
                        || upper_weights.iter().any(|w| !w.is_finite())
                        || lower_weights.iter().any(|w| !w.is_finite())
                    {
                        return Err(CadError::InvalidBody(
                            "airfoil: cst weights and dz_te must be finite".to_string(),
                        ));
                    }
                }
            }
        }
        Ok(())
    }
}

impl FuselageParams {
    fn validate(&self) -> Result<(), CadError> {
        need_finite_positive("length_m", self.length_m)?;
        need_finite_positive("max_radius_m", self.max_radius_m)?;
        if self.axial_stations < 4 {
            return Err(CadError::InvalidBody(format!(
                "axial_stations must be at least 4 (got {})",
                self.axial_stations
            )));
        }
        if self.radial_points < 6 {
            return Err(CadError::InvalidBody(format!(
                "radial_points must be at least 6 (got {})",
                self.radial_points
            )));
        }
        Ok(())
    }
}

impl NacelleParams {
    fn validate(&self) -> Result<(), CadError> {
        need_finite_positive("length_m", self.length_m)?;
        need_finite_positive("outer_radius_m", self.outer_radius_m)?;
        need_finite_positive("inner_radius_m", self.inner_radius_m)?;
        if self.inner_radius_m >= self.outer_radius_m {
            return Err(CadError::InvalidBody(format!(
                "inner_radius_m ({}) must be smaller than outer_radius_m ({})",
                self.inner_radius_m, self.outer_radius_m
            )));
        }
        if self.axial_stations < 2 {
            return Err(CadError::InvalidBody(format!(
                "axial_stations must be at least 2 (got {})",
                self.axial_stations
            )));
        }
        if self.radial_points < 6 {
            return Err(CadError::InvalidBody(format!(
                "radial_points must be at least 6 (got {})",
                self.radial_points
            )));
        }
        Ok(())
    }
}

/// End treatments for a lofted ring body.
#[derive(Clone, Copy)]
enum EndCap {
    /// Fan the end ring from its first point (used for wing tips).
    Fan,
    /// Cone the end ring to a centre point (used for fuselage ends).
    Apex([f64; 3]),
    /// Leave the end open. The caller closes the loop some other way
    /// (used for the nacelle profile, which wraps around).
    Open,
}

/// Builds vertices and triangles by lofting equal-size point rings.
/// Every ring must have the same point count. Side faces join ring
/// `i` to ring `i + 1`; the two end caps follow `start` and `end`.
fn loft(rings: &[Vec<[f64; 3]>], start: EndCap, end: EndCap) -> RawMesh {
    // The ring length comes from the first ring, and every ring is indexed by
    // that same count. A ring of a different length therefore read the next
    // ring's vertices instead of its own: the triangles stayed in range, so
    // the validation could not see it, and the body came out skewed. Ring
    // counts are constant within a builder, so a mismatch is a builder bug —
    // returned as an empty mesh with the reason in `notes`, which validation
    // reports as "zero vertices or triangles" plus that note.
    let n = rings.first().map(|r| r.len()).unwrap_or(0);
    for (i, ring) in rings.iter().enumerate() {
        if ring.len() != n {
            return RawMesh {
                vertices: Vec::new(),
                triangles: Vec::new(),
                notes: vec![format!(
   "loft refused: ring {i} has {} points but ring 0 has {n}; every ring of a loft must share one section count",
                    ring.len()
                )],
            };
        }
    }
    let mut vertices: Vec<[f64; 3]> = Vec::new();
    let mut ring_start: Vec<usize> = Vec::with_capacity(rings.len());
    for ring in rings {
        ring_start.push(vertices.len());
        vertices.extend_from_slice(ring);
    }
    let mut triangles: Vec<[usize; 3]> = Vec::new();
    for i in 0..rings.len().saturating_sub(1) {
        let (a0, b0) = (ring_start[i], ring_start[i + 1]);
        for j in 0..n {
            let j1 = (j + 1) % n;
            let (a, b, c, d) = (a0 + j, a0 + j1, b0 + j1, b0 + j);
            triangles.push([a, b, c]);
            triangles.push([a, c, d]);
        }
    }
    match start {
        EndCap::Fan => {
            let r0 = ring_start[0];
            for j in 1..n.saturating_sub(1) {
                triangles.push([r0, r0 + j + 1, r0 + j]);
            }
        }
        EndCap::Apex(centre) => {
            let ci = vertices.len();
            vertices.push(centre);
            let r0 = ring_start[0];
            for j in 0..n {
                triangles.push([ci, r0 + (j + 1) % n, r0 + j]);
            }
        }
        EndCap::Open => {}
    }
    match end {
        EndCap::Fan => {
            let r0 = *ring_start.last().unwrap_or(&0);
            for j in 1..n.saturating_sub(1) {
                triangles.push([r0, r0 + j, r0 + j + 1]);
            }
        }
        EndCap::Apex(centre) => {
            let ci = vertices.len();
            vertices.push(centre);
            let r0 = *ring_start.last().unwrap_or(&0);
            for j in 0..n {
                triangles.push([ci, r0 + j, r0 + (j + 1) % n]);
            }
        }
        EndCap::Open => {}
    }
    RawMesh {
        vertices,
        triangles,
        notes: Vec::new(),
    }
}

/// Builds a closed wing mesh and validates it with the same checks
/// as a loaded file. The report path is `parametric://wing` and the
/// hash covers the parameter values, so two runs with the same
/// numbers give the same report.
/// Resolves the wing section through the core airfoil code. `None` is the
/// backward-compatible symmetric NACA 00XX section from `thickness_ratio`.
fn wing_airfoil(params: &WingParams) -> Result<Airfoil, CadError> {
    let map_err =
        |e: blackbird_core::airfoil::AirfoilError| CadError::InvalidBody(format!("airfoil: {e}"));
    match &params.airfoil {
        None => Airfoil::naca4_params(0.0, 0.0, params.thickness_ratio, params.chord_points)
            .map_err(map_err),
        Some(WingAirfoilSpec::Naca4 { code }) => {
            Airfoil::naca4(code, params.chord_points).map_err(map_err)
        }
        Some(WingAirfoilSpec::UiucDat { path }) => {
            let content = std::fs::read_to_string(path).map_err(|e| {
                CadError::InvalidBody(format!(
                    "airfoil: could not read UIUC .dat file '{path}': {e}"
                ))
            })?;
            Airfoil::from_uiuc_dat(&content)
                .map_err(|e| CadError::InvalidBody(format!("airfoil: '{path}': {e}")))
        }
        Some(WingAirfoilSpec::Cst {
            upper_weights,
            lower_weights,
            dz_te,
        }) => {
            let cst = CstAirfoil {
                upper_weights: upper_weights.clone(),
                lower_weights: lower_weights.clone(),
                dz_te: *dz_te,
            };
            let points = cst.to_coordinates(params.chord_points).map_err(map_err)?;
            Ok(Airfoil {
                name: "CST".to_string(),
                points,
                cst: None,
            })
        }
    }
}

/// Ring coordinates in Selig order (upper TE -> LE -> lower TE), with a
/// closed trailing edge represented by one shared point so the loft emits no
/// degenerate edge between duplicate TE points. The core generators produce
/// this order; a UIUC file is expected to as well (Lednicer is converted by
/// the core parser).
fn airfoil_ring_points(foil: &Airfoil) -> Result<Vec<[f64; 2]>, CadError> {
    let pts = &foil.points;
    if pts.len() < 4 {
        return Err(CadError::InvalidBody(format!(
            "airfoil '{}' has {} points; a loft needs at least 4",
            foil.name,
            pts.len()
        )));
    }
    if pts.iter().any(|p| !p[0].is_finite() || !p[1].is_finite()) {
        return Err(CadError::InvalidBody(format!(
            "airfoil '{}' has non-finite coordinates",
            foil.name
        )));
    }
    let mut ring: Vec<[f64; 2]> = pts.clone();
    let first = ring[0];
    let last = *ring.last().unwrap_or(&first);
    let closed_te = (first[0] - last[0]).abs() <= 1e-9 && (first[1] - last[1]).abs() <= 1e-9;
    if closed_te {
        ring.pop();
    }
    if ring.len() < 4 {
        return Err(CadError::InvalidBody(format!(
            "airfoil '{}' has too few unique points ({}) for a loft",
            foil.name,
            ring.len()
        )));
    }
    Ok(ring)
}

pub fn build_wing(params: &WingParams) -> Result<ValidatedMesh, CadError> {
    params.validate()?;
    let foil = wing_airfoil(params)?;
    let section = airfoil_ring_points(&foil)?;
    let ring_len = section.len();
    let mut rings: Vec<Vec<[f64; 3]>> = Vec::with_capacity(params.span_stations);
    for i in 0..params.span_stations {
        let s = if params.span_stations == 1 {
            0.0
        } else {
            i as f64 / (params.span_stations - 1) as f64
        };
        let y = -0.5 * params.span_m + params.span_m * s;
        // Root chord at the centre, tip chord at both ends.
        let taper = (2.0 * s - 1.0).abs();
        let chord = params.root_chord_m + (params.tip_chord_m - params.root_chord_m) * taper;
        // The planform shear, the same `|y| * tan(angle)` the VLM station list
        // places its leading edges with. Zero angles give exactly 0.0, so an
        // unswept wing lofts to the same points it did before these fields
        // existed.
        let x_le = y.abs() * params.sweep_deg.to_radians().tan();
        let z_le = y.abs() * params.dihedral_deg.to_radians().tan();
        // Linear washout: root incidence at mid-span, tip incidence at both
        // tips. Positive incidence raises the leading edge (+z). The section
        // rotates about its local quarter-chord, which stays on z_le.
        let incidence_deg = params.root_incidence_deg
            + (params.tip_incidence_deg - params.root_incidence_deg) * taper;
        let theta = incidence_deg.to_radians();
        let (sin_t, cos_t) = (theta.sin(), theta.cos());
        let x_qc = x_le + 0.25 * chord;
        let mut ring: Vec<[f64; 3]> = Vec::with_capacity(ring_len);
        for &[x_frac, z_frac] in &section {
            let x = x_le + x_frac * chord;
            let z = z_le + z_frac * chord;
            if incidence_deg == 0.0 {
                ring.push([x, y, z]);
            } else {
                let dx = x - x_qc;
                let dz = z - z_le;
                ring.push([
                    x_qc + dx * cos_t + dz * sin_t,
                    y,
                    z_le - dx * sin_t + dz * cos_t,
                ]);
            }
        }
        rings.push(ring);
    }
    let mut raw = loft(&rings, EndCap::Fan, EndCap::Fan);
    // `loft` winds a fuselage/nacelle ring outward, but the wing's Selig ring
    // runs TE -> upper -> LE -> lower, the opposite direction in the chord
    // plane, so its side faces came out inward and `validate_mesh` flipped
    // them. Flip the winding here at the source: a built wing now has
    // positive signed volume with `normals_auto_flipped = false` and no
    // integrity repair line, so the validator is not masking a builder bug.
    for tri in &mut raw.triangles {
        tri.swap(1, 2);
    }
    validate_generated("wing", params, raw)
}

/// The nose ring of a parametric fuselage is drawn at this fraction of
/// `max_radius_m` rather than at the zero radius the profile has at the tip.
/// A ring of radius 0 is every point on the axis, so the loft would emit
/// degenerate faces; the apex point sits just ahead of the first ring and
/// closes the remaining nose. 2 % is a display choice, named here because it
/// changes the drawn shape (the same rule as the vehicle bodies).
const NOSE_RING_MIN_RADIUS_FRACTION: f64 = 0.02;

/// Builds a closed fuselage tube and validates it. The nose is a
/// rounded point, the middle is a cylinder, and the tail tapers to
/// 35% of the largest radius.
pub fn build_fuselage(params: &FuselageParams) -> Result<ValidatedMesh, CadError> {
    params.validate()?;
    let n = params.axial_stations;
    let nr = params.radial_points;
    let mut rings: Vec<Vec<[f64; 3]>> = Vec::with_capacity(n);
    let mut nose_x = 0.0_f64;
    let mut tail_x = params.length_m;
    for i in 0..n {
        let u = i as f64 / (n - 1) as f64;
        let x = u * params.length_m;
        let radius = if u < 0.2 {
            let v = (0.2 - u) / 0.2;
            // `v in [0, 1]` so `1 - v*v` is exactly non-negative: no clamp.
            params.max_radius_m * (1.0 - v * v).sqrt()
        } else if u > 0.75 {
            params.max_radius_m * (1.0 - 0.65 * (u - 0.75) / 0.25)
        } else {
            params.max_radius_m
        };
        // Keep the first ring off zero radius so no face degenerates;
        // the apex point sits just ahead of it.
        let radius = radius.max(NOSE_RING_MIN_RADIUS_FRACTION * params.max_radius_m);
        if i == 0 {
            nose_x = x;
        }
        if i == n - 1 {
            tail_x = x;
        }
        let mut ring: Vec<[f64; 3]> = Vec::with_capacity(nr);
        for j in 0..nr {
            let a = 2.0 * std::f64::consts::PI * j as f64 / nr as f64;
            ring.push([x, radius * a.cos(), radius * a.sin()]);
        }
        rings.push(ring);
    }
    let raw = loft(
        &rings,
        EndCap::Apex([nose_x - 0.3 * params.length_m / 6.0, 0.0, 0.0]),
        EndCap::Apex([tail_x + 0.2 * params.length_m / 6.0, 0.0, 0.0]),
    );
    validate_generated("fuselage", params, raw)
}

/// Builds a closed nacelle ring and validates it. The profile runs
/// along the outer skin, across the flat back, back along the inner
/// skin, and round a semicircular lip at the front.
/// Circle ring in the YZ plane at axial position `x`, counter-clockwise from
/// +Y toward +Z. Matches the ring order the `loft` helper winds outward.
fn circle_ring(x: f64, radius: f64, radial_points: usize) -> Vec<[f64; 3]> {
    (0..radial_points)
        .map(|j| {
            let a = 2.0 * std::f64::consts::PI * j as f64 / radial_points as f64;
            [x, radius * a.cos(), radius * a.sin()]
        })
        .collect()
}

/// Radius of a rocket nose at axial position `x` from the tip (0..=length).
fn rocket_nose_radius(shape: NoseShape, body_radius: f64, nose_length: f64, x: f64) -> f64 {
    match shape {
        NoseShape::Conical => body_radius * x / nose_length,
        NoseShape::Ogive => {
            let rho = (body_radius * body_radius + nose_length * nose_length) / (2.0 * body_radius);
            let dx = nose_length - x;
            // sqrt domain guard at the tip (x = nose_length would be a
            // caller error); the sampled stations are strictly inside.
            (rho * rho - dx * dx).max(0.0).sqrt() + body_radius - rho
        }
    }
}

fn append_raw_mesh(dst: &mut RawMesh, src: RawMesh) {
    let offset = dst.vertices.len();
    dst.vertices.extend(src.vertices);
    dst.triangles.extend(
        src.triangles
            .into_iter()
            .map(|t| [t[0] + offset, t[1] + offset, t[2] + offset]),
    );
    dst.notes.extend(src.notes);
}

/// Trapezoidal fins: each fin is a closed plate spanning radial stations
/// from `body_radius - thickness` (root embedded one thickness so the root
/// meets the curved tube) to `body_radius + fin_span_m` (tip). Both trailing
/// edges sit at `x = length_m`, so the nose-to-tail length is exact.
fn build_rocket_fins(params: &RocketParams, body_radius: f64) -> RawMesh {
    let n = params.fin_count;
    let t = params.fin_thickness_m;
    let r_root = body_radius - t;
    let r_tip = body_radius + params.fin_span_m;
    let x_te = params.length_m;
    let x_le_root = x_te - params.fin_root_chord_m;
    let x_le_tip = x_te - params.fin_tip_chord_m;
    let mut raw = RawMesh::default();
    for k in 0..n {
        let theta = 2.0 * std::f64::consts::PI * k as f64 / n as f64;
        let (sin_t, cos_t) = theta.sin_cos();
        let radial = [0.0, cos_t, sin_t];
        let tangential = [0.0, -sin_t, cos_t];
        let point = |r: f64, x: f64, q: f64| -> [f64; 3] {
            [
                x,
                r * radial[1] + q * tangential[1],
                r * radial[2] + q * tangential[2],
            ]
        };
        // Ring order gives outward winding with advance along +radial:
        // root LE(-q), root LE(+q), tip TE(+q), root TE(-q).
        let ring = |r: f64, x_le: f64| -> Vec<[f64; 3]> {
            vec![
                point(r, x_le, -0.5 * t),
                point(r, x_le, 0.5 * t),
                point(r, x_te, 0.5 * t),
                point(r, x_te, -0.5 * t),
            ]
        };
        let rings = vec![ring(r_root, x_le_root), ring(r_tip, x_le_tip)];
        append_raw_mesh(&mut raw, loft(&rings, EndCap::Fan, EndCap::Fan));
    }
    raw
}

/// Closed annular motor-mount tube inside the aft body tube: outer skin, end
/// annulus at the tail, inner skin back, and start annulus at the front.
fn build_rocket_motor_mount(params: &RocketParams) -> RawMesh {
    let nr = params.radial_points;
    let r_out = 0.5 * params.motor_mount_outer_diameter_m;
    let r_in = 0.5 * params.motor_mount_inner_diameter_m;
    let x_end = params.length_m;
    let x_start = x_end - params.motor_mount_length_m;
    let rings = vec![
        circle_ring(x_start, r_out, nr),
        circle_ring(x_end, r_out, nr),
        circle_ring(x_end, r_in, nr),
        circle_ring(x_start, r_in, nr),
    ];
    let mut raw = loft(&rings, EndCap::Open, EndCap::Open);
    // Close the annular cross-section: last ring (inner front) back to the
    // first ring (outer front), same winding as a loft segment.
    let last = (rings.len() - 1) * nr;
    for j in 0..nr {
        let j1 = (j + 1) % nr;
        let (a, b, c, d) = (last + j, last + j1, j1, j);
        raw.triangles.push([a, b, c]);
        raw.triangles.push([a, c, d]);
    }
    raw
}

/// Builds a closed parametric rocket body (nose cone, body tube, trapezoidal
/// fins, motor-mount tube) and validates it with the same checks as a loaded
/// file. The nose tip is at `x = 0` and the aft faces are at `x = length_m`,
/// so the mesh X extent equals `length_m`. All shells wind outward at the
/// source (`normals_auto_flipped = false`, positive signed volume).
///
/// The Barrowman CP and static margin are separate functions
/// ([`barrowman_cp`], [`rocket_static_margin`]) because they need a stated
/// CG; the mesh itself is geometry only.
pub fn build_rocket(params: &RocketParams) -> Result<ValidatedMesh, CadError> {
    params.validate()?;
    let nr = params.radial_points;
    let body_radius = 0.5 * params.body_diameter_m;
    let body_tube_length = params.length_m - params.nose_length_m;
    let mut rings: Vec<Vec<[f64; 3]>> = Vec::new();
    for i in 1..=params.nose_stations {
        let x = params.nose_length_m * i as f64 / params.nose_stations as f64;
        let radius = rocket_nose_radius(params.nose_shape, body_radius, params.nose_length_m, x);
        rings.push(circle_ring(x, radius, nr));
    }
    for i in 1..=params.body_axial_stations {
        let x =
            params.nose_length_m + body_tube_length * i as f64 / params.body_axial_stations as f64;
        rings.push(circle_ring(x, body_radius, nr));
    }
    let mut raw = loft(&rings, EndCap::Apex([0.0, 0.0, 0.0]), EndCap::Fan);
    append_raw_mesh(&mut raw, build_rocket_fins(params, body_radius));
    append_raw_mesh(&mut raw, build_rocket_motor_mount(params));
    validate_generated("rocket", params, raw)
}

pub fn build_nacelle(params: &NacelleParams) -> Result<ValidatedMesh, CadError> {
    params.validate()?;
    let na = params.axial_stations;
    let nr = params.radial_points;
    let mut profile: Vec<(f64, f64)> = Vec::new();
    for i in 0..na {
        profile.push((
            params.length_m * i as f64 / (na - 1) as f64,
            params.outer_radius_m,
        ));
    }
    for i in 0..na {
        profile.push((
            params.length_m * (1.0 - i as f64 / (na - 1) as f64),
            params.inner_radius_m,
        ));
    }
    let r_mid = 0.5 * (params.outer_radius_m + params.inner_radius_m);
    let half_gap = 0.5 * (params.outer_radius_m - params.inner_radius_m);
    for k in 1..4 {
        let phi = -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * k as f64 / 4.0;
        profile.push((-half_gap * phi.cos(), r_mid + half_gap * phi.sin()));
    }
    let mut rings: Vec<Vec<[f64; 3]>> = Vec::with_capacity(profile.len());
    for &(x, r) in &profile {
        let mut ring: Vec<[f64; 3]> = Vec::with_capacity(nr);
        for j in 0..nr {
            let a = 2.0 * std::f64::consts::PI * j as f64 / nr as f64;
            ring.push([x, r * a.cos(), r * a.sin()]);
        }
        rings.push(ring);
    }
    let mut raw = loft(&rings, EndCap::Open, EndCap::Open);
    // Close the profile loop: join the last ring (end of the lip)
    // back to the first ring (start of the outer skin).
    let last = (rings.len() - 1) * nr;
    for j in 0..nr {
        let j1 = (j + 1) % nr;
        let (a, b, c, d) = (j, j1, last + j1, last + j);
        raw.triangles.push([a, b, c]);
        raw.triangles.push([a, c, d]);
    }
    validate_generated("nacelle", params, raw)
}

/// Hashes the body kind plus the JSON form of its numbers. The same
/// numbers give the same hash. Different numbers give a different
/// hash (up to a SHA-256 collision).
fn generated_hash<P: Serialize>(kind: &str, params: &P) -> Result<String, CadError> {
    let params_json = serde_json::to_vec(params).map_err(|e| {
        CadError::InvalidBody(format!(
            "could not read {kind} parameters for the hash: {e}"
        ))
    })?;
    let mut hasher = Sha256::new();
    hasher.update(kind.as_bytes());
    hasher.update(b"\n");
    hasher.update(&params_json);
    let digest = hasher.finalize();
    let mut out = String::with_capacity(digest.len() * 2);
    for b in digest.as_slice() {
        use std::fmt::Write;
        let _ = write!(out, "{b:02x}");
    }
    Ok(out)
}

fn validate_generated<P: Serialize>(
    kind: &str,
    params: &P,
    raw: RawMesh,
) -> Result<ValidatedMesh, CadError> {
    let path_string = format!("parametric://{kind}");
    let path = Path::new(&path_string);
    let sha256 = generated_hash(kind, params)?;
    Ok(validate_mesh(
        path,
        sha256,
        CadUnits::Meters,
        raw,
        RepairOptions::default(),
    ))
}

/// Unit facet normal from a triangle's winding, for ASCII/binary STL export.
///
/// The normal is the unit cross product `(b-a) x (c-a)`. A degenerate
/// triangle (zero area) has no direction, so it gets `[0.0, 0.0, 0.0]`:
/// the STL convention for "compute the normal from the winding", the same
/// rule the CLI terrain writer uses. Never a floored length, which would
/// invent a direction the triangle does not have.
pub fn facet_normal(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> [f32; 3] {
    let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let n = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if len > 0.0 && len.is_finite() {
        [
            (n[0] / len) as f32,
            (n[1] / len) as f32,
            (n[2] / len) as f32,
        ]
    } else {
        [0.0, 0.0, 0.0]
    }
}

/// Writes a validated mesh as a binary STL file. The mesh must have
/// passed validation first; an invalid mesh is refused. Facet normals
/// are the real unit normals from the winding (see [`facet_normal`]),
/// so downstream tools that trust the normal field shade the part
/// correctly instead of receiving a zero placeholder.
pub fn write_stl(path: &Path, mesh: &ValidatedMesh) -> Result<(), CadError> {
    if !mesh.report.valid_for_solver {
        return Err(CadError::InvalidBody(format!(
            "refusing to write invalid mesh {}: {:?}",
            path.display(),
            mesh.report.errors
        )));
    }
    let triangles: Vec<stl_io::Triangle> = mesh
        .triangles
        .iter()
        .map(|t| {
            let p = |i: usize| {
                stl_io::Vertex::new([
                    mesh.vertices_m[i][0] as f32,
                    mesh.vertices_m[i][1] as f32,
                    mesh.vertices_m[i][2] as f32,
                ])
            };
            // Real normals from the winding, not a zero placeholder: a
            // downstream reader that trusts the normal field must see the
            // face's direction. (A validated mesh has no degenerate
            // triangles, so the fallback never fires here.)
            let n = facet_normal(
                mesh.vertices_m[t[0]],
                mesh.vertices_m[t[1]],
                mesh.vertices_m[t[2]],
            );
            stl_io::Triangle {
                normal: stl_io::Vertex::new(n),
                vertices: [p(t[0]), p(t[1]), p(t[2])],
            }
        })
        .collect();
    let mut file = std::fs::File::create(path).map_err(|source| CadError::Io {
        path: path.display().to_string(),
        source,
    })?;
    stl_io::write_stl(&mut file, triangles.iter()).map_err(|e| CadError::Io {
        path: path.display().to_string(),
        source: std::io::Error::other(e.to_string()),
    })
}

/// Builds a wing, fuselage, nacelle, rocket, or drone (merged parts) from
/// its numbers, validates
/// it, writes it as a binary STL file, and writes the validation
/// report next to it as `<name>.validation.json`. The report is
/// written through the same validation path as a loaded file, so
/// the exported file and its report always agree.
pub fn build_and_write_body(
    kind: &str,
    params: &serde_json::Value,
    out_path: &Path,
) -> Result<ValidatedMesh, CadError> {
    let bad = |what: &str, e: serde_json::Error| {
        CadError::InvalidBody(format!("bad {what} parameters: {e}"))
    };
    let built = match kind {
        "wing" => {
            let p: WingParams =
                serde_json::from_value(params.clone()).map_err(|e| bad("wing", e))?;
            build_wing(&p)?
        }
        "fuselage" => {
            let p: FuselageParams =
                serde_json::from_value(params.clone()).map_err(|e| bad("fuselage", e))?;
            build_fuselage(&p)?
        }
        "nacelle" => {
            let p: NacelleParams =
                serde_json::from_value(params.clone()).map_err(|e| bad("nacelle", e))?;
            build_nacelle(&p)?
        }
        "rocket" => {
            let p: RocketParams =
                serde_json::from_value(params.clone()).map_err(|e| bad("rocket", e))?;
            build_rocket(&p)?
        }
        "drone" => {
            let p: DroneParams =
                serde_json::from_value(params.clone()).map_err(|e| bad("drone", e))?;
            build_drone_mesh(&p)?
        }
        other => {
            return Err(CadError::InvalidBody(format!(
                "unknown body kind '{other}'; use wing, fuselage, nacelle, rocket, or drone"
            )))
        }
    };
    write_stl(out_path, &built)?;
    let report_path = out_path.with_extension("validation.json");
    let json = serde_json::to_string_pretty(&built.report)
        .map_err(|e| CadError::InvalidBody(format!("could not serialise report: {e}")))?;
    std::fs::write(&report_path, json).map_err(|source| CadError::Io {
        path: report_path.display().to_string(),
        source,
    })?;
    Ok(built)
}

/// Signed volume of a validated mesh (test helper for transform
/// checks). Positive means outward winding is preserved.
#[cfg(test)]
pub(crate) fn signed_volume_for_test(mesh: &ValidatedMesh) -> f64 {
    compute_signed_volume_and_com(&mesh.vertices_m, &mesh.triangles).0
}

fn compute_signed_volume_and_com(
    vertices: &[[f64; 3]],
    triangles: &[[usize; 3]],
) -> (f64, [f64; 3]) {
    let mut vol6 = 0.0_f64;
    let mut com_num = [0.0_f64; 3];
    for tri in triangles {
        let a = vertices[tri[0]];
        let b = vertices[tri[1]];
        let c = vertices[tri[2]];
        let cross = [
            b[1] * c[2] - b[2] * c[1],
            b[2] * c[0] - b[0] * c[2],
            b[0] * c[1] - b[1] * c[0],
        ];
        let v6 = a[0] * cross[0] + a[1] * cross[1] + a[2] * cross[2];
        vol6 += v6;
        for k in 0..3 {
            com_num[k] += v6 * 0.25 * (a[k] + b[k] + c[k]);
        }
    }
    (
        vol6 / 6.0,
        [com_num[0] / 6.0, com_num[1] / 6.0, com_num[2] / 6.0],
    )
}

#[cfg(test)]
mod tests {

    #[test]
    fn a_loft_of_mismatched_rings_is_refused_instead_of_welded() {
        // Two rings with different section counts cannot be lofted: the second
        // is indexed by the first ring's length, so its "missing" points were
        // read from the ring start that follows, and the resulting triangles
        // were in range but connected the wrong vertices. The loft now returns
        // an empty mesh with the reason, which validation refuses.
        let ring_a = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        let ring_b = vec![[0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0]];
        let raw = loft(&[ring_a.clone(), ring_b], EndCap::Fan, EndCap::Fan);
        assert!(
            raw.vertices.is_empty(),
            "a mismatched loft must build nothing"
        );
        assert!(raw.triangles.is_empty());
        assert_eq!(raw.notes.len(), 1, "{:?}", raw.notes);
        assert!(
            raw.notes[0].contains("ring 1 has 3 points"),
            "{}",
            raw.notes[0]
        );
        assert!(raw.notes[0].contains("ring 0 has 4"), "{}", raw.notes[0]);

        // Equal rings still loft, and give 4 quad strips per gap plus the caps.
        let raw = loft(&[ring_a.clone(), ring_a], EndCap::Fan, EndCap::Fan);
        assert_eq!(raw.vertices.len(), 8);
        assert_eq!(raw.triangles.len(), 4 * 2 + 2 + 2);
    }

    use super::*;
    use std::fs::File;
    use stl_io::{Triangle, Vertex};

    const CUBE_VERTICES: [[f64; 3]; 8] = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 1.0],
        [1.0, 1.0, 1.0],
        [0.0, 1.0, 1.0],
    ];
    // Outward-facing winding for a unit cube.
    const CUBE_TRIANGLES: [[usize; 3]; 12] = [
        [0, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [2, 3, 7],
        [2, 7, 6],
        [0, 4, 7],
        [0, 7, 3],
        [1, 2, 6],
        [1, 6, 5],
    ];

    fn assert_valid_cube(res: &ValidatedMesh) {
        assert!(
            res.report.valid_for_solver,
            "errors: {:?}",
            res.report.errors
        );
        assert!(res.report.watertight);
        assert_eq!(res.report.triangle_count, 12);
        assert_eq!(res.report.vertex_count, 8);
        assert!(
            (res.report.volume_m3 - 1.0).abs() < 1e-6,
            "volume {}",
            res.report.volume_m3
        );
        for k in 0..3 {
            assert!((res.report.center_of_mass_m[k] - 0.5).abs() < 1e-9);
        }
    }

    fn temp_path(name: &str) -> std::path::PathBuf {
        std::env::temp_dir().join(format!("blackbird_test_{name}"))
    }

    /// The CAD wing lofts the same planform the VLM solves.
    ///
    /// `build_wing` placed every station at `x = 0`, so a swept wing was built
    /// as an unswept slab and the body the assembly exported did not describe
    /// the lattice `stations_from_planform` solved. The shear is
    /// `x = |y| * tan(sweep)` with **both** tips aft; a single-tip assertion
    /// passes for a chevron, so this checks both ends and that they are level.
    #[test]
    fn a_swept_wing_lofts_both_tips_aft_and_a_dihedral_wing_raises_them() {
        let params = WingParams {
            sweep_deg: 30.0,
            ..WingParams::default()
        };

        // The leading-edge x of the ring at span station `y`: the ring's first
        // point is the shared leading-edge point of the section.
        let le_at = |mesh: &ValidatedMesh, y_target: f64| -> ([f64; 3], [f64; 3]) {
            let m = params.chord_points;
            let ring_len = 2 * m - 2;
            let mut best = ([f64::NAN; 3], [f64::NAN; 3]);
            let mut best_dy = f64::INFINITY;
            for ring in 0..params.span_stations {
                let p = mesh.vertices_m[ring * ring_len];
                let dy = (p[1] - y_target).abs();
                if dy < best_dy - 1e-9 {
                    best_dy = dy;
                    // The ring runs trailing edge first (the loop starts at
                    // x = chord) and ends at the shared leading-edge point, so
                    // index m - 1 is the LE and index 0 the TE of this
                    // station.
                    let q = mesh.vertices_m[ring * ring_len + m - 1];
                    best = (q, p);
                }
            }
            best
        };

        let half = params.span_m * 0.5;
        let swept = build_wing(&params).unwrap();
        assert!(
            swept.report.valid_for_solver,
            "errors: {:?}",
            swept.report.errors
        );
        let (root_le, root_te) = le_at(&swept, 0.0);
        let (left_le, left_te) = le_at(&swept, -half);
        let (right_le, right_te) = le_at(&swept, half);

        let expected = half * params.sweep_deg.to_radians().tan();
        assert!(root_le[0].abs() < 1e-9, "root LE x = {}", root_le[0]);
        assert!(
            (left_le[0] - expected).abs() < 1e-6,
            "left tip LE x = {}, expected {expected}",
            left_le[0]
        );
        assert!(
            (right_le[0] - expected).abs() < 1e-6,
            "right tip LE x = {}, expected {expected}",
            right_le[0]
        );
        // The chord is carried, not sheared apart: LE and TE move together.
        assert!((root_te[0] - params.root_chord_m).abs() < 1e-9);
        assert!(
            (left_te[0] - (expected + params.tip_chord_m)).abs() < 1e-6,
            "left TE x = {}",
            left_te[0]
        );
        assert!(
            (right_te[0] - (expected + params.tip_chord_m)).abs() < 1e-6,
            "right TE x = {}",
            right_te[0]
        );
        // Level: sweep does not raise a tip.
        assert!(left_le[2].abs() < 1e-12 && right_le[2].abs() < 1e-12);

        // Dihedral raises both tips by the same amount.
        let d = WingParams {
            dihedral_deg: 5.0,
            ..WingParams::default()
        };
        let raised = build_wing(&d).unwrap();
        assert!(
            raised.report.valid_for_solver,
            "errors: {:?}",
            raised.report.errors
        );
        let expected_z = half * d.dihedral_deg.to_radians().tan();
        let z_at = |mesh: &ValidatedMesh, y_target: f64| -> f64 {
            let ring_len = 2 * d.chord_points - 2;
            let mut best = f64::NAN;
            let mut best_dy = f64::INFINITY;
            for ring in 0..d.span_stations {
                // The LE point (index chord_points - 1) is the lowest index in
                // the ring that is on the chord line, so it carries the shear
                // without the airfoil thickness.
                let p = mesh.vertices_m[ring * ring_len + d.chord_points - 1];
                let dy = (p[1] - y_target).abs();
                if dy < best_dy - 1e-9 {
                    best_dy = dy;
                    best = p[2];
                }
            }
            best
        };
        assert!(
            z_at(&raised, 0.0).abs() < 1e-12,
            "root must stay on the datum"
        );
        assert!(
            (z_at(&raised, half) - expected_z).abs() < 1e-6,
            "right tip z = {}, expected {expected_z}",
            z_at(&raised, half)
        );
        assert!(
            (z_at(&raised, -half) - expected_z).abs() < 1e-6,
            "left tip z = {}, expected {expected_z}",
            z_at(&raised, -half)
        );

        // An unswept wing is bit-for-bit where it was: the new terms are
        // exactly 0.0, so nothing about the old geometry moved.
        let flat = build_wing(&WingParams::default()).unwrap();
        let ring_len = 2 * WingParams::default().chord_points - 2;
        for ring in 0..WingParams::default().span_stations {
            let p = flat.vertices_m[ring * ring_len + WingParams::default().chord_points - 1];
            assert!(p[0].abs() < 1e-12 && p[2].abs() < 1e-12);
        }

        // A planform that cannot be lofted is refused by name.
        let bad = WingParams {
            sweep_deg: f64::NAN,
            ..WingParams::default()
        };
        let err = build_wing(&bad).expect_err("a NaN sweep is not a wing");
        assert!(format!("{err}").contains("sweep_deg"), "{err}");
        let bad = WingParams {
            dihedral_deg: 95.0,
            ..WingParams::default()
        };
        let err = build_wing(&bad).expect_err("a 95 deg dihedral is not a loft");
        assert!(format!("{err}").contains("dihedral_deg"), "{err}");
    }

    #[test]
    fn generated_wing_validates_with_no_hand_editing() {
        let params = WingParams::default();
        let res = build_wing(&params).unwrap();
        assert!(
            res.report.valid_for_solver,
            "errors: {:?}",
            res.report.errors
        );
        assert!(res.report.watertight);
        assert_eq!(res.report.non_manifold_edges, 0);
        assert_eq!(res.report.boundary_edges, 0);
        assert_eq!(res.report.degenerate_triangles, 0);
        // Wing volume from the NACA thickness integral:
        // area fraction 0.685879 * thickness * chord^2 per station,
        // integrated over the taper.
        let area_fraction = 0.685879;
        let t = params.thickness_ratio;
        let cr = params.root_chord_m;
        let ct = params.tip_chord_m;
        let expected = area_fraction * t * params.span_m * (cr * cr + cr * ct + ct * ct) / 3.0;
        assert!(
            (res.report.volume_m3 - expected).abs() / expected < 0.03,
            "wing volume {} vs expected {}",
            res.report.volume_m3,
            expected
        );
        // Span along Y must match the parameter.
        assert!((res.report.bbox_max_m[1] - res.report.bbox_min_m[1] - params.span_m).abs() < 1e-9);
        // Centre of mass sits at mid-span, inside the chord.
        assert!(res.report.center_of_mass_m[1].abs() < 1e-9);
        assert!(res.report.center_of_mass_m[0] > 0.0 && res.report.center_of_mass_m[0] < cr);
    }

    /// F8 gate: a cambered NACA 4-digit wing is watertight with outward
    /// winding at the source. The builder used to emit inward faces and rely
    /// on `validate_mesh`'s auto-flip; this asserts the validator did not
    /// touch the mesh (`normals_auto_flipped = false`, no repair line) and the
    /// signed volume is positive.
    #[test]
    fn a_naca2412_wing_is_watertight_outward_and_has_sane_volume() {
        let params = WingParams {
            airfoil: Some(WingAirfoilSpec::Naca4 {
                code: "2412".to_string(),
            }),
            ..WingParams::default()
        };
        let res = build_wing(&params).unwrap();
        assert!(
            res.report.valid_for_solver,
            "errors: {:?}",
            res.report.errors
        );
        assert!(res.report.watertight);
        assert_eq!(res.report.boundary_edges, 0);
        assert_eq!(res.report.non_manifold_edges, 0);
        assert_eq!(res.report.degenerate_triangles, 0);
        assert!(
            !res.report.normals_auto_flipped,
            "builder must wind outward; validator auto-flipped the mesh"
        );
        assert!(
            res.report.repairs.is_empty(),
            "no repair line expected on a generated wing: {:?}",
            res.report.repairs
        );
        assert!(
            !res.report
                .warnings
                .iter()
                .any(|w| w.contains("inward-facing")),
            "unexpected inward-normal warning: {:?}",
            res.report.warnings
        );
        assert!(signed_volume_for_test(&res) > 0.0);
        assert!(res.report.volume_m3 > 0.0);

        // Volume from the NACA thickness integral (camber adds only a tiny
        // arc-length term for 2412), integrated over the linear taper.
        let t = 0.12;
        let cr = params.root_chord_m;
        let ct = params.tip_chord_m;
        let expected = 0.685879 * t * params.span_m * (cr * cr + cr * ct + ct * ct) / 3.0;
        assert!(
            (res.report.volume_m3 - expected).abs() / expected < 0.03,
            "2412 wing volume {} vs expected {expected}",
            res.report.volume_m3
        );
    }

    /// F8 gate: NACA 2412 camber is visible in the bounds and centre of mass
    /// against the symmetric NACA 0012 wing of the same thickness and planform.
    #[test]
    fn naca2412_camber_shows_in_bounds_and_centre_of_mass() {
        let wing = |code: &str| {
            build_wing(&WingParams {
                airfoil: Some(WingAirfoilSpec::Naca4 {
                    code: code.to_string(),
                }),
                ..WingParams::default()
            })
            .unwrap()
        };
        let symmetric = wing("0012");
        let cambered = wing("2412");
        assert!(
            cambered.report.valid_for_solver,
            "{:?}",
            cambered.report.errors
        );
        assert!(
            symmetric.report.valid_for_solver,
            "{:?}",
            symmetric.report.errors
        );

        // 2 % camber on a 1.5 m root chord lifts the section by ~0.03 m.
        let max_rise = cambered.report.bbox_max_m[2] - symmetric.report.bbox_max_m[2];
        let min_rise = cambered.report.bbox_min_m[2] - symmetric.report.bbox_min_m[2];
        assert!(
            max_rise > 0.015 && max_rise < 0.05,
            "cambered bbox_max z rose {max_rise} vs 0012"
        );
        assert!(
            min_rise > 0.015 && min_rise < 0.05,
            "cambered bbox_min z rose {min_rise} vs 0012"
        );
        // Symmetric section CG sits on the chord plane; cambered sits above.
        assert!(symmetric.report.center_of_mass_m[2].abs() < 1e-6);
        assert!(
            cambered.report.center_of_mass_m[2] > 0.004,
            "cambered CG z {} should sit above the chord plane",
            cambered.report.center_of_mass_m[2]
        );
        assert_ne!(cambered.report.sha256, symmetric.report.sha256);
    }

    /// F8 gate: linear twist rotates the section about its quarter-chord, so
    /// the tip leading edge rises for positive tip incidence and the wing
    /// stays a valid outward-wound body.
    #[test]
    fn twist_raises_the_tip_leading_edge() {
        let flat = build_wing(&WingParams::default()).unwrap();
        let twisted = build_wing(&WingParams {
            root_incidence_deg: 0.0,
            tip_incidence_deg: 5.0,
            ..WingParams::default()
        })
        .unwrap();
        assert!(
            twisted.report.valid_for_solver,
            "{:?}",
            twisted.report.errors
        );
        assert!(!twisted.report.normals_auto_flipped);
        assert!(signed_volume_for_test(&twisted) > 0.0);
        assert_ne!(flat.report.sha256, twisted.report.sha256);

        let half = WingParams::default().span_m * 0.5;
        let tip_le_z = |mesh: &ValidatedMesh| -> f64 {
            mesh.vertices_m
                .iter()
                .filter(|p| (p[1].abs() - half).abs() < 1e-9)
                .min_by(|a, b| a[0].partial_cmp(&b[0]).unwrap())
                .expect("tip vertices exist")[2]
        };
        let flat_z = tip_le_z(&flat);
        let twisted_z = tip_le_z(&twisted);
        // Quarter-chord rotation: LE is 0.25 * tip_chord ahead of the pivot.
        let expected = 0.25 * WingParams::default().tip_chord_m * 5.0_f64.to_radians().sin();
        assert!((flat_z - 0.0).abs() < 1e-9, "untwisted tip LE z {flat_z}");
        assert!(
            (twisted_z - expected).abs() < 1e-6,
            "twisted tip LE z {twisted_z} vs expected {expected}"
        );

        // Root incidence alone moves the root leading edge, not the tip.
        let root_twist = build_wing(&WingParams {
            root_incidence_deg: 4.0,
            tip_incidence_deg: 0.0,
            ..WingParams::default()
        })
        .unwrap();
        assert!(
            root_twist.report.valid_for_solver,
            "{:?}",
            root_twist.report.errors
        );
        let root_le_z = root_twist
            .vertices_m
            .iter()
            .filter(|p| p[1].abs() < 1e-9)
            .min_by(|a, b| a[0].partial_cmp(&b[0]).unwrap())
            .unwrap()[2];
        let expected_root = 0.25 * WingParams::default().root_chord_m * 4.0_f64.to_radians().sin();
        assert!(
            (root_le_z - expected_root).abs() < 1e-6,
            "root LE z {root_le_z} vs expected {expected_root}"
        );
        assert!((tip_le_z(&root_twist) - 0.0).abs() < 1e-9);
    }

    /// F8 gate: an invalid NACA code or out-of-range section is refused by
    /// name at validation, before any loft is attempted.
    #[test]
    fn bad_wing_airfoil_specs_are_refused_by_name() {
        for (spec, needle) in [
            (
                WingAirfoilSpec::Naca4 {
                    code: "ab12".to_string(),
                },
                "NACA 4-digit",
            ),
            (
                WingAirfoilSpec::Naca4 {
                    code: "241".to_string(),
                },
                "NACA 4-digit",
            ),
            (
                WingAirfoilSpec::Naca4 {
                    code: "0000".to_string(),
                },
                "thickness ratio",
            ),
            (
                WingAirfoilSpec::UiucDat {
                    path: String::new(),
                },
                "uiuc_dat path",
            ),
            (
                WingAirfoilSpec::Cst {
                    upper_weights: vec![],
                    lower_weights: vec![0.1],
                    dz_te: 0.0,
                },
                "upper_weights",
            ),
            (
                WingAirfoilSpec::Cst {
                    upper_weights: vec![0.1, 0.2],
                    lower_weights: vec![0.1],
                    dz_te: 0.0,
                },
                "lower_weights",
            ),
        ] {
            let err = build_wing(&WingParams {
                airfoil: Some(spec),
                ..WingParams::default()
            })
            .expect_err("bad airfoil spec must refuse");
            let msg = format!("{err}");
            assert!(
                msg.contains("airfoil") && msg.contains(needle),
                "error should name the airfoil field and '{needle}': {msg}"
            );
        }

        // A missing UIUC file and a malformed one refuse by path/content.
        let missing = temp_path("no_such_airfoil_xyz.dat");
        let _ = std::fs::remove_file(&missing);
        let err = build_wing(&WingParams {
            airfoil: Some(WingAirfoilSpec::UiucDat {
                path: missing.display().to_string(),
            }),
            ..WingParams::default()
        })
        .expect_err("a missing .dat file must refuse");
        assert!(
            format!("{err}").contains("could not read UIUC .dat"),
            "{err}"
        );

        let bad_dat = temp_path("bad_airfoil_xyz.dat");
        std::fs::write(&bad_dat, "only a name\n").unwrap();
        let err = build_wing(&WingParams {
            airfoil: Some(WingAirfoilSpec::UiucDat {
                path: bad_dat.display().to_string(),
            }),
            ..WingParams::default()
        })
        .expect_err("a malformed .dat file must refuse");
        assert!(format!("{err}").contains("UIUC .dat"), "{err}");
        let _ = std::fs::remove_file(&bad_dat);
    }

    /// F8 gate: the UIUC `.dat` and CST spec variants build the same valid
    /// outward-wound wing through the core airfoil code.
    #[test]
    fn uiuc_dat_and_cst_wing_sections_build_watertight_wings() {
        let foil = Airfoil::naca4("2412", 24).unwrap();
        let mut dat = String::from("NACA 2412 (test)\n");
        for p in &foil.points {
            dat.push_str(&format!("{:.10} {:.10}\n", p[0], p[1]));
        }
        let dat_path = temp_path("wing_f8_2412.dat");
        std::fs::write(&dat_path, &dat).unwrap();
        let from_dat = build_wing(&WingParams {
            airfoil: Some(WingAirfoilSpec::UiucDat {
                path: dat_path.display().to_string(),
            }),
            ..WingParams::default()
        })
        .unwrap();
        let _ = std::fs::remove_file(&dat_path);
        assert!(
            from_dat.report.valid_for_solver,
            "{:?}",
            from_dat.report.errors
        );
        assert!(from_dat.report.watertight);
        assert!(!from_dat.report.normals_auto_flipped);
        assert!(signed_volume_for_test(&from_dat) > 0.0);

        let cst = foil.cst.expect("NACA 2412 has a fitted CST section");
        let from_cst = build_wing(&WingParams {
            airfoil: Some(WingAirfoilSpec::Cst {
                upper_weights: cst.upper_weights,
                lower_weights: cst.lower_weights,
                dz_te: cst.dz_te,
            }),
            ..WingParams::default()
        })
        .unwrap();
        assert!(
            from_cst.report.valid_for_solver,
            "{:?}",
            from_cst.report.errors
        );
        assert!(from_cst.report.watertight);
        assert!(!from_cst.report.normals_auto_flipped);
        assert!(signed_volume_for_test(&from_cst) > 0.0);
        // Cambered section, so CG sits above the chord plane like 2412.
        assert!(from_cst.report.center_of_mass_m[2] > 0.0);
    }

    #[test]
    fn generated_fuselage_and_nacelle_validate() {
        let fuse = build_fuselage(&FuselageParams::default()).unwrap();
        assert!(
            fuse.report.valid_for_solver,
            "errors: {:?}",
            fuse.report.errors
        );
        assert!(fuse.report.watertight);
        assert_eq!(fuse.report.boundary_edges, 0);
        assert_eq!(fuse.report.non_manifold_edges, 0);
        assert_eq!(fuse.report.degenerate_triangles, 0);
        assert!(fuse.report.volume_m3 > 0.0 && fuse.report.volume_m3.is_finite());
        assert!((fuse.report.bbox_max_m[0] - fuse.report.bbox_min_m[0] - 6.0).abs() < 0.6);

        let nac = build_nacelle(&NacelleParams::default()).unwrap();
        assert!(
            nac.report.valid_for_solver,
            "errors: {:?}",
            nac.report.errors
        );
        assert!(nac.report.watertight);
        assert_eq!(nac.report.boundary_edges, 0);
        assert_eq!(nac.report.non_manifold_edges, 0);
        assert_eq!(nac.report.degenerate_triangles, 0);
        // Annulus volume pi*(Ro^2-Ri^2)*L, within 10% for the lip.
        let annulus = std::f64::consts::PI * (0.6f64 * 0.6 - 0.45f64 * 0.45) * 2.0;
        assert!(
            (nac.report.volume_m3 - annulus).abs() / annulus < 0.10,
            "nacelle volume {} vs annulus {}",
            nac.report.volume_m3,
            annulus
        );
    }

    #[test]
    fn generated_hash_covers_parameter_values() {
        let wing_a = build_wing(&WingParams::default()).unwrap();
        let wing_a2 = build_wing(&WingParams::default()).unwrap();
        let wing_params = WingParams {
            span_m: 12.0,
            ..Default::default()
        };
        let wing_b = build_wing(&wing_params).unwrap();
        assert_eq!(wing_a.report.sha256, wing_a2.report.sha256);
        assert_ne!(
            wing_a.report.sha256, wing_b.report.sha256,
            "wing hash ignores span"
        );

        let fuse_a = build_fuselage(&FuselageParams::default()).unwrap();
        let fuse_params = FuselageParams {
            max_radius_m: 1.0,
            ..Default::default()
        };
        let fuse_b = build_fuselage(&fuse_params).unwrap();
        assert_ne!(
            fuse_a.report.sha256, fuse_b.report.sha256,
            "fuselage hash ignores radius"
        );

        let nac_a = build_nacelle(&NacelleParams::default()).unwrap();
        let nac_params = NacelleParams {
            inner_radius_m: 0.3,
            ..Default::default()
        };
        let nac_b = build_nacelle(&nac_params).unwrap();
        assert_ne!(
            nac_a.report.sha256, nac_b.report.sha256,
            "nacelle hash ignores inner radius"
        );

        // Different kinds with default numbers also differ.
        assert_ne!(wing_a.report.sha256, fuse_a.report.sha256);
        assert_ne!(fuse_a.report.sha256, nac_a.report.sha256);
    }

    #[test]
    fn generated_body_exports_stl_that_revalidates() {
        let params = WingParams::default();
        let built = build_wing(&params).unwrap();
        let path = temp_path("wing_gen.stl");
        write_stl(&path, &built).unwrap();
        let reloaded = load_and_validate_mesh(&path, CadUnits::Meters).unwrap();
        assert!(
            reloaded.report.valid_for_solver,
            "errors: {:?}",
            reloaded.report.errors
        );
        assert!(reloaded.report.watertight);
        assert!(
            (reloaded.report.volume_m3 - built.report.volume_m3).abs() / built.report.volume_m3
                < 0.01,
            "revalidated volume {} vs built {}",
            reloaded.report.volume_m3,
            built.report.volume_m3
        );
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn stl_export_writes_unit_facet_normals_from_the_winding() {
        // `write_stl` used to emit `normal 0 0 0` on every facet: legal
        // STL (readers fall back to the winding) but wrong for any tool
        // that trusts the normal field. Every exported facet must now
        // carry the unit normal of its own winding.
        let built = build_wing(&WingParams::default()).unwrap();
        let path = temp_path("wing_normals.stl");
        write_stl(&path, &built).unwrap();
        let raw = std::fs::read(&path).unwrap();
        let mut cursor = std::io::Cursor::new(raw);
        let mesh = stl_io::read_stl(&mut cursor).unwrap();
        assert_eq!(mesh.faces.len(), built.triangles.len());
        for (face, tri) in mesh.faces.iter().zip(built.triangles.iter()) {
            let n = face.normal;
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            assert!(
                (len - 1.0).abs() < 1e-5,
                "facet normal must be unit length, got {n:?}"
            );
            // And it must agree with the winding, not just be unit: the
            // dot product with the cross product of the same triangle.
            let expected = facet_normal(
                built.vertices_m[tri[0]],
                built.vertices_m[tri[1]],
                built.vertices_m[tri[2]],
            );
            let dot = n[0] * expected[0] + n[1] * expected[1] + n[2] * expected[2];
            assert!(
                dot > 0.99,
                "facet normal {n:?} disagrees with winding {expected:?}"
            );
        }
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn facet_normal_is_unit_or_zero_for_a_degenerate_triangle() {
        let n = facet_normal([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        assert_eq!(n, [0.0, 0.0, 1.0]);
        // Reversed winding flips the normal; a collinear triangle has no
        // direction and keeps the STL zero convention instead of a
        // floored length pointing somewhere the triangle does not face.
        let flipped = facet_normal([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]);
        assert_eq!(flipped, [0.0, 0.0, -1.0]);
        assert_eq!(
            facet_normal([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]),
            [0.0, 0.0, 0.0]
        );
    }

    #[test]
    fn ascii_stl_parses_and_validates_like_the_binary_form() {
        // The binary STL path is covered by the cube test; the ASCII
        // branch of `parse_stl` had no test at all.
        let path = temp_path("cube_ascii.stl");
        let mut text = String::from("solid cube\n");
        for t in &CUBE_TRIANGLES {
            text.push_str("  facet normal 0 0 0\n    outer loop\n");
            for &i in t {
                let v = CUBE_VERTICES[i];
                text.push_str(&format!("      vertex {} {} {}\n", v[0], v[1], v[2]));
            }
            text.push_str("    endloop\n  endfacet\n");
        }
        text.push_str("endsolid cube\n");
        std::fs::write(&path, &text).unwrap();
        let res = load_and_validate_mesh(&path, CadUnits::Meters).unwrap();
        assert_valid_cube(&res);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn degenerate_triangles_are_refused_with_a_named_count() {
        // One cube face collapsed to a line (two vertices shared): the
        // mesh is still closed, so only the degenerate-triangle error
        // must fire, and it must name the count a user can act on.
        let path = temp_path("degenerate.obj");
        let mut text = String::new();
        for v in &CUBE_VERTICES {
            text.push_str(&format!("v {} {} {}\n", v[0], v[1], v[2]));
        }
        for t in &CUBE_TRIANGLES {
            text.push_str(&format!("f {} {} {}\n", t[0] + 1, t[1] + 1, t[2] + 1));
        }
        // Extra face on the bottom (z=0) plane with two identical
        // vertices: zero area, and it shares edges so the cube stays
        // watertight in the boundary sense (its edges become
        // non-manifold instead — assert the degenerate error, which is
        // the actionable one).
        text.push_str("f 1 1 2\n");
        std::fs::write(&path, &text).unwrap();
        let res = load_and_validate_mesh(&path, CadUnits::Meters).unwrap();
        assert!(!res.report.valid_for_solver);
        assert_eq!(
            res.report.degenerate_triangles, 1,
            "report: {:?}",
            res.report
        );
        assert!(
            res.report
                .errors
                .iter()
                .any(|e| e.contains("found 1 degenerate triangles")),
            "errors: {:?}",
            res.report.errors
        );
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn non_finite_coordinates_are_refused_by_name() {
        let path = temp_path("nan.obj");
        let mut text = String::new();
        for v in &CUBE_VERTICES {
            text.push_str(&format!("v {} {} {}\n", v[0], v[1], v[2]));
        }
        for t in &CUBE_TRIANGLES {
            text.push_str(&format!("f {} {} {}\n", t[0] + 1, t[1] + 1, t[2] + 1));
        }
        std::fs::write(&path, &text).unwrap();
        // NaN cannot be written as an OBJ number, so patch the file
        // text: vertex 1 becomes NaN.
        let text = text.replacen("v 0 0 0", "v NaN 0 0", 1);
        std::fs::write(&path, &text).unwrap();
        let res = load_and_validate_mesh(&path, CadUnits::Meters).unwrap();
        assert!(!res.report.valid_for_solver);
        assert!(
            res.report
                .errors
                .iter()
                .any(|e| e.contains("non-finite vertex coordinates")),
            "errors: {:?}",
            res.report.errors
        );
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn a_flat_mesh_is_refused_for_zero_volume_not_silently_kept() {
        // A cube flattened to z=0: closed in the edge sense, but with no
        // volume it is not a solid body. The volume error must fire by
        // name; a zero-volume "body" must never reach the solver.
        let path = temp_path("flat.obj");
        let mut text = String::new();
        for v in &CUBE_VERTICES {
            text.push_str(&format!("v {} {} 0\n", v[0], v[1]));
        }
        for t in &CUBE_TRIANGLES {
            text.push_str(&format!("f {} {} {}\n", t[0] + 1, t[1] + 1, t[2] + 1));
        }
        std::fs::write(&path, &text).unwrap();
        let res = load_and_validate_mesh(&path, CadUnits::Meters).unwrap();
        assert!(!res.report.valid_for_solver);
        assert!(
            res.report
                .errors
                .iter()
                .any(|e| e.contains("mesh volume must be positive and finite")),
            "errors: {:?}",
            res.report.errors
        );
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn a_duplicated_face_is_refused_as_non_manifold() {
        // One face written twice: its three edges are then shared by
        // three triangles each. The report must name the non-manifold
        // edges, not just say "not watertight".
        let path = temp_path("nonmanifold.obj");
        let mut text = String::new();
        for v in &CUBE_VERTICES {
            text.push_str(&format!("v {} {} {}\n", v[0], v[1], v[2]));
        }
        for t in &CUBE_TRIANGLES {
            text.push_str(&format!("f {} {} {}\n", t[0] + 1, t[1] + 1, t[2] + 1));
        }
        let t = CUBE_TRIANGLES[0];
        text.push_str(&format!("f {} {} {}\n", t[0] + 1, t[1] + 1, t[2] + 1));
        std::fs::write(&path, &text).unwrap();
        let res = load_and_validate_mesh(&path, CadUnits::Meters).unwrap();
        assert!(!res.report.valid_for_solver);
        assert_eq!(res.report.non_manifold_edges, 3, "report: {:?}", res.report);
        assert!(
            res.report
                .errors
                .iter()
                .any(|e| e.contains("non_manifold_edges=3")),
            "errors: {:?}",
            res.report.errors
        );
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn build_and_write_body_writes_report_next_to_stl() {
        let path = temp_path("nac_gen.stl");
        let res = build_and_write_body(
            "nacelle",
            &serde_json::to_value(NacelleParams::default()).unwrap(),
            &path,
        )
        .unwrap();
        assert!(res.report.valid_for_solver);
        let report_path = path.with_extension("validation.json");
        assert!(
            report_path.exists(),
            "report missing at {}",
            report_path.display()
        );
        let text = std::fs::read_to_string(&report_path).unwrap();
        let parsed: CadValidationReport = serde_json::from_str(&text).unwrap();
        assert!(parsed.valid_for_solver);
        assert_eq!(parsed.triangle_count, res.report.triangle_count);
        let _ = std::fs::remove_file(&path);
        let _ = std::fs::remove_file(&report_path);
    }

    #[test]
    fn invalid_body_numbers_are_rejected() {
        let mut bad = WingParams::default();
        bad.tip_chord_m = bad.root_chord_m * 2.0;
        assert!(matches!(build_wing(&bad), Err(CadError::InvalidBody(_))));

        let bad = FuselageParams {
            max_radius_m: -1.0,
            ..Default::default()
        };
        assert!(matches!(
            build_fuselage(&bad),
            Err(CadError::InvalidBody(_))
        ));

        let mut bad = NacelleParams::default();
        bad.inner_radius_m = bad.outer_radius_m;
        assert!(matches!(build_nacelle(&bad), Err(CadError::InvalidBody(_))));

        for kind in ["wing", "fuselage", "nacelle"] {
            let p = temp_path("should_not_exist.stl");
            let _ = std::fs::remove_file(&p);
            assert!(build_and_write_body(kind, &serde_json::json!({"span_m": -1.0}), &p).is_err());
            assert!(!p.exists());
        }
        assert!(build_and_write_body(
            "rocket",
            &serde_json::to_value(WingParams::default()).unwrap(),
            &temp_path("x.stl")
        )
        .is_err());
    }

    #[test]
    fn validates_closed_unit_cube_stl_and_flips_inverted_normals() {
        let path = temp_path("cube.stl");
        let v: Vec<Vertex> = CUBE_VERTICES
            .iter()
            .map(|c| Vertex::new([c[0] as f32, c[1] as f32, c[2] as f32]))
            .collect();
        // Intentionally inward-facing winding (reverse of CUBE_TRIANGLES).
        let tris: Vec<Triangle> = CUBE_TRIANGLES
            .iter()
            .map(|t| Triangle {
                normal: Vertex::new([0.0, 0.0, 0.0]),
                vertices: [v[t[0]], v[t[2]], v[t[1]]],
            })
            .collect();
        let mut f = File::create(&path).unwrap();
        stl_io::write_stl(&mut f, tris.iter()).unwrap();
        drop(f);

        let res = load_and_validate_stl(&path, CadUnits::Meters).unwrap();
        assert!(res.report.valid_for_solver);
        assert!(res.report.watertight);
        assert!(res.report.normals_auto_flipped);
        assert!((res.report.volume_m3 - 1.0).abs() < 1e-6);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn validates_closed_unit_cube_ply_ascii_and_binary() {
        // ASCII form.
        let path = temp_path("cube_ascii.ply");
        let mut text = String::from(
            "ply\nformat ascii 1.0\nelement vertex 8\n\
             property float x\nproperty float y\nproperty float z\n\
             element face 12\nproperty list uchar int vertex_indices\nend_header\n",
        );
        for v in &CUBE_VERTICES {
            text.push_str(&format!("{} {} {}\n", v[0], v[1], v[2]));
        }
        for t in &CUBE_TRIANGLES {
            text.push_str(&format!("3 {} {} {}\n", t[0], t[1], t[2]));
        }
        std::fs::write(&path, text).unwrap();
        let res = load_and_validate_mesh(&path, CadUnits::Meters).unwrap();
        assert_valid_cube(&res);
        let _ = std::fs::remove_file(&path);

        // Binary little-endian form.
        let path = temp_path("cube_bin.ply");
        let mut bytes: Vec<u8> = Vec::new();
        bytes.extend_from_slice(
            b"ply\nformat binary_little_endian 1.0\nelement vertex 8\n\
              property float x\nproperty float y\nproperty float z\n\
              element face 12\nproperty list uchar int vertex_indices\nend_header\n",
        );
        for v in &CUBE_VERTICES {
            for c in v {
                bytes.extend_from_slice(&(*c as f32).to_le_bytes());
            }
        }
        for t in &CUBE_TRIANGLES {
            bytes.push(3);
            for i in t {
                bytes.extend_from_slice(&(*i as i32).to_le_bytes());
            }
        }
        std::fs::write(&path, &bytes).unwrap();
        let res = load_and_validate_mesh(&path, CadUnits::Meters).unwrap();
        assert_valid_cube(&res);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn a_ply_negative_index_names_the_value_instead_of_mapping_it_to_usize_max() {
        // PLY indices are unsigned. A negative one used to become `usize::MAX`,
        // so the failure surfaced from validation as "index
        // 18446744073709551615 is out of range" and never mentioned the file's
        // actual `-3`.
        let path = temp_path("cube_neg.ply");
        let mut text = String::from(
            "ply\nformat ascii 1.0\nelement vertex 8\n\
             property float x\nproperty float y\nproperty float z\n\
  element face 1\nproperty list uchar int vertex_indices\nend_header\n",
        );
        for v in &CUBE_VERTICES {
            text.push_str(&format!("{} {} {}\n", v[0], v[1], v[2]));
        }
        text.push_str("3 -3 1 2\n");
        std::fs::write(&path, text).unwrap();
        let err = load_and_validate_mesh(&path, CadUnits::Meters)
            .expect_err("a negative PLY index must be refused");
        let msg = err.to_string();
        assert!(msg.contains("-3"), "message must name the value: {msg}");
        assert!(
            !msg.contains("18446744073709551615"),
            "message must not report the synthetic usize::MAX: {msg}"
        );
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn validates_closed_unit_cube_obj_with_quads_and_negative_indices() {
        let path = temp_path("cube.obj");
        let mut text = String::new();
        for v in &CUBE_VERTICES {
            text.push_str(&format!("v {} {} {}\n", v[0], v[1], v[2]));
        }
        // Bottom face as a quad (fan-triangulated by the reader); the
        // rest as outward triangles from CUBE_TRIANGLES, 1-based. The
        // last face uses negative indices with slashes: -7,-2,-3 is
        // vertices 2,7,6.
        text.push_str("f 1 4 3 2\n");
        for t in &CUBE_TRIANGLES[2..11] {
            text.push_str(&format!("f {} {} {}\n", t[0] + 1, t[1] + 1, t[2] + 1));
        }
        text.push_str("f -7//1 -2//1 -3//1\n");
        std::fs::write(&path, &text).unwrap();
        let res = load_and_validate_mesh(&path, CadUnits::Meters).unwrap();
        assert_valid_cube(&res);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn validates_closed_unit_cube_3mf_deflate_and_stored() {
        let mut vertices_xml = String::new();
        for v in &CUBE_VERTICES {
            vertices_xml.push_str(&format!(
                "<vertex x=\"{}\" y=\"{}\" z=\"{}\"/>\n",
                v[0], v[1], v[2]
            ));
        }
        let mut triangles_xml = String::new();
        for t in &CUBE_TRIANGLES {
            triangles_xml.push_str(&format!(
                "<triangle v1=\"{}\" v2=\"{}\" v3=\"{}\"/>\n",
                t[0], t[1], t[2]
            ));
        }
        let model = format!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
             <model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n\
             <resources><object id=\"1\" type=\"model\"><mesh><vertices>\n{vertices_xml}</vertices>\n<triangles>\n{triangles_xml}</triangles></mesh></object></resources>\n\
             <build><item objectid=\"1\"/></build></model>\n"
        );
        for (label, method) in [("deflate", 8u16), ("stored", 0u16)] {
            let path = temp_path(&format!("cube_{label}.3mf"));
            let zip_bytes = build_test_zip(&model, method);
            std::fs::write(&path, &zip_bytes).unwrap();
            let res = load_and_validate_mesh(&path, CadUnits::Meters).unwrap();
            assert_valid_cube(&res);
            assert!(
                !res.report.warnings.iter().any(|w| w.contains("transform")),
                "an untransformed item needs no transform note: {:?}",
                res.report.warnings
            );
            let _ = std::fs::remove_file(&path);
        }
    }

    fn cube_object_xml(id: u32) -> String {
        let mut vertices_xml = String::new();
        for v in &CUBE_VERTICES {
            vertices_xml.push_str(&format!(
                "<vertex x=\"{}\" y=\"{}\" z=\"{}\"/>\n",
                v[0], v[1], v[2]
            ));
        }
        let mut triangles_xml = String::new();
        for t in &CUBE_TRIANGLES {
            triangles_xml.push_str(&format!(
                "<triangle v1=\"{}\" v2=\"{}\" v3=\"{}\"/>\n",
                t[0], t[1], t[2]
            ));
        }
        format!(
            "<object id=\"{id}\" type=\"model\"><mesh><vertices>\n{vertices_xml}</vertices>\n\
             <triangles>\n{triangles_xml}</triangles></mesh></object>"
        )
    }

    fn load_3mf_model(tag: &str, model: &str) -> Result<ValidatedMesh, CadError> {
        let path = temp_path(&format!("{tag}.3mf"));
        std::fs::write(&path, build_test_zip(model, 0)).unwrap();
        let res = load_and_validate_mesh(&path, CadUnits::Meters);
        let _ = std::fs::remove_file(&path);
        res
    }

    #[test]
    fn a_3mf_build_transform_moves_the_geometry_and_says_so() {
        // Translate +10 in x and scale x2: the unit cube must land at
        // x in [10, 12] with volume 2, not at the origin with a
        // warning that the transform was dropped.
        let model = format!(
            "<model><resources>{}</resources>\
             <build><item objectid=\"1\" transform=\"2 0 0 0 1 0 0 0 1 10 0 0\"/></build></model>",
            cube_object_xml(1)
        );
        let res = load_3mf_model("cube_transformed", &model).unwrap();
        assert!(res.report.valid_for_solver, "{:?}", res.report.errors);
        assert!(
            (res.report.volume_m3 - 2.0).abs() < 1e-9,
            "{}",
            res.report.volume_m3
        );
        assert_eq!(res.report.bbox_min_m, [10.0, 0.0, 0.0]);
        assert_eq!(res.report.bbox_max_m, [12.0, 1.0, 1.0]);
        assert!(
            res.report
                .warnings
                .iter()
                .any(|w| w.contains("transform(s) applied")),
            "warnings: {:?}",
            res.report.warnings
        );
    }

    #[test]
    fn a_3mf_second_object_is_not_welded_onto_the_first() {
        // Triangle indices are local to each mesh. Merging without a
        // vertex offset used to draw object 2 with object 1's
        // vertices: one cube's worth of volume from two cubes.
        let model = format!(
            "<model><resources>{}{}</resources>\
             <build><item objectid=\"1\"/>\
             <item objectid=\"2\" transform=\"1 0 0 0 1 0 0 0 1 5 0 0\"/></build></model>",
            cube_object_xml(1),
            cube_object_xml(2)
        );
        let res = load_3mf_model("two_cubes", &model).unwrap();
        assert!(res.report.valid_for_solver, "{:?}", res.report.errors);
        assert_eq!(res.report.vertex_count, 16);
        assert!(
            (res.report.volume_m3 - 2.0).abs() < 1e-9,
            "{}",
            res.report.volume_m3
        );
        assert_eq!(res.report.bbox_max_m[0], 6.0);
    }

    #[test]
    fn a_3mf_component_transform_composes_with_the_item_transform() {
        // Component shifts +1 in y, item shifts +10 in x: the cube
        // lands at x in [10, 11], y in [1, 2].
        let model = format!(
            "<model><resources>{}\
             <object id=\"2\" type=\"model\"><components>\
             <component objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 1 0 1 0\"/>\
             </components></object></resources>\
             <build><item objectid=\"2\" transform=\"1 0 0 0 1 0 0 0 1 10 0 0\"/></build></model>",
            cube_object_xml(1)
        );
        let res = load_3mf_model("component_cube", &model).unwrap();
        assert!(res.report.valid_for_solver, "{:?}", res.report.errors);
        assert_eq!(res.report.bbox_min_m, [10.0, 1.0, 0.0]);
        assert_eq!(res.report.bbox_max_m, [11.0, 2.0, 1.0]);
    }

    #[test]
    fn a_3mf_mirrored_item_keeps_a_positive_volume() {
        // Mirror in x (determinant -1): winding flips back, volume
        // stays +1 instead of validating as inward normals.
        let model = format!(
            "<model><resources>{}</resources>\
             <build><item objectid=\"1\" transform=\"-1 0 0 0 1 0 0 0 1 0 0 0\"/></build></model>",
            cube_object_xml(1)
        );
        let res = load_3mf_model("mirrored_cube", &model).unwrap();
        assert!(res.report.valid_for_solver, "{:?}", res.report.errors);
        assert!(
            (res.report.volume_m3 - 1.0).abs() < 1e-9,
            "{}",
            res.report.volume_m3
        );
        assert_eq!(res.report.bbox_min_m[0], -1.0);
        assert!(!res.report.normals_auto_flipped);
    }

    #[test]
    fn a_3mf_bad_reference_or_transform_is_refused_by_name() {
        let unknown = format!(
            "<model><resources>{}</resources>\
             <build><item objectid=\"9\"/></build></model>",
            cube_object_xml(1)
        );
        let err = load_3mf_model("unknown_object", &unknown).unwrap_err();
        assert!(err.to_string().contains("object id '9'"), "{err}");

        let short = format!(
            "<model><resources>{}</resources>\
             <build><item objectid=\"1\" transform=\"1 0 0 0 1 0\"/></build></model>",
            cube_object_xml(1)
        );
        let err = load_3mf_model("short_transform", &short).unwrap_err();
        assert!(err.to_string().contains("expected 12"), "{err}");

        let cycle = "<model><resources>\
            <object id=\"1\"><components><component objectid=\"2\"/></components></object>\
            <object id=\"2\"><components><component objectid=\"1\"/></components></object>\
            </resources><build><item objectid=\"1\"/></build></model>";
        let err = load_3mf_model("component_cycle", cycle).unwrap_err();
        assert!(err.to_string().contains("component cycle"), "{err}");
    }

    #[test]
    fn a_3mf_with_corrupt_crc32_is_refused_loudly() {
        let model = "<model unit=\"meter\"><resources><object id=\"1\" type=\"model\"><mesh><vertices><vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"1\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/><vertex x=\"0\" y=\"0\" z=\"1\"/><vertex x=\"1\" y=\"0\" z=\"1\"/><vertex x=\"1\" y=\"1\" z=\"1\"/><vertex x=\"0\" y=\"1\" z=\"1\"/></vertices><triangles><triangle v1=\"0\" v2=\"2\" v3=\"1\"/><triangle v1=\"0\" v2=\"3\" v3=\"2\"/><triangle v1=\"4\" v2=\"5\" v3=\"6\"/><triangle v1=\"4\" v2=\"6\" v3=\"7\"/><triangle v1=\"0\" v2=\"1\" v3=\"5\"/><triangle v1=\"0\" v2=\"5\" v3=\"4\"/><triangle v1=\"2\" v2=\"3\" v3=\"7\"/><triangle v1=\"2\" v2=\"7\" v3=\"6\"/><triangle v1=\"0\" v2=\"4\" v3=\"7\"/><triangle v1=\"0\" v2=\"7\" v3=\"3\"/><triangle v1=\"1\" v2=\"2\" v3=\"6\"/><triangle v1=\"1\" v2=\"6\" v3=\"5\"/></triangles></mesh></object></resources><build><item objectid=\"1\"/></build></model>";
        let mut zip_bytes = build_test_zip(model, 0);
        // Flip one byte in the stored XML payload so CRC-32 mismatches.
        if let Some(pos) = zip_bytes.windows(5).position(|w| w == b"meter") {
            zip_bytes[pos] = b'M';
        }
        let path = temp_path("corrupt_crc.3mf");
        std::fs::write(&path, &zip_bytes).unwrap();
        let err = load_and_validate_mesh(&path, CadUnits::Meters).unwrap_err();
        assert!(err.to_string().contains("CRC-32 mismatch"), "{err}");
        let _ = std::fs::remove_file(&path);
    }
    fn write_cube_obj(name: &str, vertices: &[[f64; 3]], faces: &[String]) -> std::path::PathBuf {
        let path = temp_path(name);
        let mut text = String::new();
        for v in vertices {
            text.push_str(&format!("v {} {} {}\n", v[0], v[1], v[2]));
        }
        for f in faces {
            text.push_str(f);
            text.push('\n');
        }
        std::fs::write(&path, text).unwrap();
        path
    }

    #[test]
    fn repair_closes_small_hole_merges_duplicates_and_fixes_winding() {
        // Closed cube + duplicate point + top pair dropped (4-edge
        // hole) + one side face flipped. The last face uses the
        // duplicate point (9, 1-based).
        let mut vertices: Vec<[f64; 3]> = CUBE_VERTICES.to_vec();
        vertices.push(CUBE_VERTICES[6]);
        let mut faces: Vec<String> = CUBE_TRIANGLES
            .iter()
            .enumerate()
            .filter(|(i, _)| !matches!(*i, 2 | 3))
            .map(|(_, t)| format!("f {} {} {}", t[0] + 1, t[1] + 1, t[2] + 1))
            .collect();
        if let Some(f) = faces.iter_mut().find(|f| f.as_str() == "f 1 6 5") {
            *f = "f 1 5 6".to_string();
        }
        if let Some(f) = faces.iter_mut().rev().find(|f| f.as_str() == "f 2 6 5") {
            *f = "f 2 9 5".to_string();
        }
        let path = write_cube_obj("repair.obj", &vertices, &faces);

        // Without repair the mesh stays invalid (hole, flipped face).
        let plain = load_and_validate_mesh(&path, CadUnits::Meters).unwrap();
        assert!(!plain.report.valid_for_solver);
        assert!(plain.report.repairs.is_empty());

        let fixed =
            load_and_repair_mesh(&path, CadUnits::Meters, RepairOptions::small_fixes()).unwrap();
        assert_valid_cube(&fixed);
        assert!(
            fixed.report.repairs.iter().any(|r| r.contains("duplicate")),
            "repairs: {:?}",
            fixed.report.repairs
        );
        assert!(
            fixed.report.repairs.iter().any(|r| r.contains("hole")),
            "repairs: {:?}",
            fixed.report.repairs
        );
        assert!(
            fixed.report.repairs.iter().any(|r| r.contains("flipped")),
            "repairs: {:?}",
            fixed.report.repairs
        );
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn repair_leaves_large_hole_open_and_reports_it() {
        // Drop the top pair, both front faces, and both right faces.
        // The boundary loop has 6 edges; with a 4-edge repair limit
        // it stays open, so validation must still fail.
        let faces: Vec<String> = CUBE_TRIANGLES
            .iter()
            .enumerate()
            .filter(|(i, _)| !matches!(*i, 2 | 3 | 4 | 5 | 10 | 11))
            .map(|(_, t)| format!("f {} {} {}", t[0] + 1, t[1] + 1, t[2] + 1))
            .collect();
        let path = write_cube_obj("bighole.obj", &CUBE_VERTICES, &faces);
        let options = RepairOptions {
            max_hole_edges: 4,
            ..RepairOptions::small_fixes()
        };
        let res = load_and_repair_mesh(&path, CadUnits::Meters, options).unwrap();
        assert!(!res.report.valid_for_solver);
        assert!(res.report.boundary_edges > 4);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn holed_obj_fails_validation_without_panicking() {
        let path = temp_path("holed.obj");
        let mut text = String::new();
        for v in &CUBE_VERTICES {
            text.push_str(&format!("v {} {} {}\n", v[0], v[1], v[2]));
        }
        // One triangle missing -> open boundary -> not watertight.
        for t in &CUBE_TRIANGLES[..11] {
            text.push_str(&format!("f {} {} {}\n", t[0] + 1, t[1] + 1, t[2] + 1));
        }
        std::fs::write(&path, &text).unwrap();
        let res = load_and_validate_mesh(&path, CadUnits::Meters).unwrap();
        assert!(!res.report.valid_for_solver);
        assert!(!res.report.watertight);
        assert!(res.report.boundary_edges > 0);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn out_of_range_face_index_fails_validation_without_panicking() {
        let path = temp_path("badindex.obj");
        let mut text = String::new();
        for v in &CUBE_VERTICES {
            text.push_str(&format!("v {} {} {}\n", v[0], v[1], v[2]));
        }
        for t in &CUBE_TRIANGLES {
            text.push_str(&format!("f {} {} {}\n", t[0] + 1, t[1] + 1, t[2] + 1));
        }
        text.push_str("f 1 2 99\n");
        std::fs::write(&path, &text).unwrap();
        let res = load_and_validate_mesh(&path, CadUnits::Meters).unwrap();
        assert!(!res.report.valid_for_solver);
        assert!(
            res.report.errors.iter().any(|e| e.contains("outside 0..8")),
            "errors: {:?}",
            res.report.errors
        );
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn unknown_extension_is_rejected() {
        let path = temp_path("cube.xyz");
        std::fs::write(&path, b"hello").unwrap();
        let err = load_and_validate_mesh(&path, CadUnits::Meters).unwrap_err();
        assert!(matches!(err, CadError::UnsupportedFormat(_)), "got {err:?}");
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn units_scale_applies_to_all_formats() {
        // Same cube written in millimetres must report 1 m^3 in metres.
        let path = temp_path("cube_mm.obj");
        let mut text = String::new();
        for v in &CUBE_VERTICES {
            text.push_str(&format!(
                "v {} {} {}\n",
                v[0] * 1000.0,
                v[1] * 1000.0,
                v[2] * 1000.0
            ));
        }
        for t in &CUBE_TRIANGLES {
            text.push_str(&format!("f {} {} {}\n", t[0] + 1, t[1] + 1, t[2] + 1));
        }
        std::fs::write(&path, &text).unwrap();
        let res = load_and_validate_mesh(&path, CadUnits::Millimeters).unwrap();
        assert_valid_cube(&res);
        let _ = std::fs::remove_file(&path);
    }

    /// Builds a minimal one-entry ZIP package for tests. Method 8 uses
    /// raw deflate from miniz_oxide; method 0 stores the bytes.
    fn build_test_zip(model_xml: &str, method: u16) -> Vec<u8> {
        let name = b"3D/3dmodel.model";
        let raw = model_xml.as_bytes();
        let stored_data: Vec<u8> = if method == 8 {
            miniz_oxide::deflate::compress_to_vec(raw, 6)
        } else {
            raw.to_vec()
        };
        let crc: u32 = crc32_ieee(raw);
        let mut zip: Vec<u8> = Vec::new();
        // Local header.
        zip.extend_from_slice(b"PK\x03\x04");
        zip.extend_from_slice(&20u16.to_le_bytes()); // version needed
        zip.extend_from_slice(&0u16.to_le_bytes()); // flags
        zip.extend_from_slice(&method.to_le_bytes());
        zip.extend_from_slice(&0u16.to_le_bytes()); // time
        zip.extend_from_slice(&0u16.to_le_bytes()); // date
        zip.extend_from_slice(&crc.to_le_bytes());
        zip.extend_from_slice(&(stored_data.len() as u32).to_le_bytes());
        zip.extend_from_slice(&(raw.len() as u32).to_le_bytes());
        zip.extend_from_slice(&(name.len() as u16).to_le_bytes());
        zip.extend_from_slice(&0u16.to_le_bytes()); // extra len
        zip.extend_from_slice(name);
        zip.extend_from_slice(&stored_data);
        let cd_offset = zip.len() as u32;
        // Central directory.
        zip.extend_from_slice(b"PK\x01\x02");
        zip.extend_from_slice(&20u16.to_le_bytes()); // version made by
        zip.extend_from_slice(&20u16.to_le_bytes()); // version needed
        zip.extend_from_slice(&0u16.to_le_bytes()); // flags
        zip.extend_from_slice(&method.to_le_bytes());
        zip.extend_from_slice(&0u16.to_le_bytes()); // time
        zip.extend_from_slice(&0u16.to_le_bytes()); // date
        zip.extend_from_slice(&crc.to_le_bytes());
        zip.extend_from_slice(&(stored_data.len() as u32).to_le_bytes());
        zip.extend_from_slice(&(raw.len() as u32).to_le_bytes());
        zip.extend_from_slice(&(name.len() as u16).to_le_bytes());
        zip.extend_from_slice(&0u16.to_le_bytes()); // extra
        zip.extend_from_slice(&0u16.to_le_bytes()); // comment
        zip.extend_from_slice(&0u16.to_le_bytes()); // disk
        zip.extend_from_slice(&0u16.to_le_bytes()); // internal attrs
        zip.extend_from_slice(&0u32.to_le_bytes()); // external attrs
        zip.extend_from_slice(&0u32.to_le_bytes()); // local offset
        zip.extend_from_slice(name);
        let cd_size = (zip.len() as u32) - cd_offset;
        // End of central directory.
        zip.extend_from_slice(b"PK\x05\x06");
        zip.extend_from_slice(&0u16.to_le_bytes());
        zip.extend_from_slice(&0u16.to_le_bytes());
        zip.extend_from_slice(&1u16.to_le_bytes());
        zip.extend_from_slice(&1u16.to_le_bytes());
        zip.extend_from_slice(&cd_size.to_le_bytes());
        zip.extend_from_slice(&cd_offset.to_le_bytes());
        zip.extend_from_slice(&0u16.to_le_bytes()); // comment len
        zip
    }
    /// Cycle 7: parametric-body params refuse typo'd fields by name
    /// (they used to be dropped on the `cad build --params` re-parse),
    /// sweep/dihedral are applied to the loft instead of dropped, and an
    /// unknown units flag names the value it was given.
    #[test]
    fn body_params_refuse_typos_and_apply_sweep_dihedral() {
        for (kind, mut params, typo) in [
            (
                "wing",
                serde_json::to_value(WingParams::default()).unwrap(),
                "span_mm",
            ),
            (
                "fuselage",
                serde_json::to_value(FuselageParams::default()).unwrap(),
                "length_mm",
            ),
            (
                "nacelle",
                serde_json::to_value(NacelleParams::default()).unwrap(),
                "outer_radius_mm",
            ),
        ] {
            params[typo] = serde_json::json!(1.0);
            let err = build_and_write_body(kind, &params, &temp_path("typo_body.stl"))
                .expect_err("typo'd body params must refuse");
            assert!(err.to_string().contains(typo), "{kind}: {err}");
        }

        // Unswept default: leading edge at x = 0, tips at z = 0.
        let flat = build_wing(&WingParams::default()).unwrap();
        assert!(flat.report.bbox_min_m[0].abs() < 1e-9, "{:?}", flat.report);
        // 30 deg sweep on a 10 m span moves the tip leading edge aft by
        // 5 * tan(30) = 2.887 m, so bbox_max x grows by that much over
        // the tip chord; 10 deg dihedral raises tips by 5 * tan(10).
        let swept = build_wing(&WingParams {
            sweep_deg: 30.0,
            dihedral_deg: 10.0,
            ..Default::default()
        })
        .unwrap();
        assert!(swept.report.valid_for_solver, "{:?}", swept.report.errors);
        let expected_x_max = 5.0 * 30.0_f64.to_radians().tan() + 1.0;
        assert!(
            (swept.report.bbox_max_m[0] - expected_x_max).abs() < 0.05,
            "swept bbox_max x {} vs {expected_x_max}",
            swept.report.bbox_max_m[0]
        );
        let expected_z_max = 5.0 * 10.0_f64.to_radians().tan() + 0.09;
        assert!(
            (swept.report.bbox_max_m[2] - expected_z_max).abs() < 0.05,
            "dihedral bbox_max z {} vs {expected_z_max}",
            swept.report.bbox_max_m[2]
        );
        assert_ne!(flat.report.sha256, swept.report.sha256);
        // Zero sweep/dihedral serialise as absent, so old hashes hold.
        let json = serde_json::to_value(WingParams::default()).unwrap();
        assert!(json.get("sweep_deg").is_none(), "{json}");
        assert!(json.get("dihedral_deg").is_none(), "{json}");
        // Singular angles refuse by field name.
        let err = build_wing(&WingParams {
            sweep_deg: 90.0,
            ..Default::default()
        })
        .expect_err("90 deg sweep must refuse");
        assert!(err.to_string().contains("sweep_deg"), "{err}");

        let err = CadUnits::from_flag("furlongs").expect_err("unknown units must refuse");
        let msg = err.to_string();
        assert!(
            msg.contains("furlongs") && msg.contains("m, mm, cm, in, or ft"),
            "{msg}"
        );
    }

    /// Expected signed mesh-shell volume of the reference rocket: outer body
    /// (nose + cylinder), each fin prism, and the annular motor mount.
    fn expected_rocket_shell_volume(p: &RocketParams, nose_volume: f64) -> f64 {
        let body_r = 0.5 * p.body_diameter_m;
        let body_len = p.length_m - p.nose_length_m;
        let body = nose_volume + std::f64::consts::PI * body_r * body_r * body_len;
        let fin_t = p.fin_thickness_m;
        let fin_radial_height = p.fin_span_m + fin_t;
        let fin_vol = fin_t * 0.5 * (p.fin_root_chord_m + p.fin_tip_chord_m) * fin_radial_height;
        let r_out = 0.5 * p.motor_mount_outer_diameter_m;
        let r_in = 0.5 * p.motor_mount_inner_diameter_m;
        let motor = std::f64::consts::PI * (r_out * r_out - r_in * r_in) * p.motor_mount_length_m;
        body + p.fin_count as f64 * fin_vol + motor
    }

    fn cone_volume(p: &RocketParams) -> f64 {
        let r = 0.5 * p.body_diameter_m;
        std::f64::consts::PI * r * r * p.nose_length_m / 3.0
    }

    #[test]
    fn a_rocket_body_is_watertight_outward_and_matches_analytic_volume() {
        let p = RocketParams::default();
        let res = build_rocket(&p).unwrap();
        assert!(
            res.report.valid_for_solver,
            "errors: {:?}",
            res.report.errors
        );
        assert!(res.report.watertight);
        assert_eq!(res.report.boundary_edges, 0);
        assert_eq!(res.report.non_manifold_edges, 0);
        assert_eq!(res.report.degenerate_triangles, 0);
        assert!(
            !res.report.normals_auto_flipped,
            "rocket builder must wind outward; validator auto-flipped"
        );
        assert!(
            res.report.repairs.is_empty(),
            "no repair line expected on a generated rocket: {:?}",
            res.report.repairs
        );
        assert!(signed_volume_for_test(&res) > 0.0);
        let expected = expected_rocket_shell_volume(&p, cone_volume(&p));
        assert!(
            (res.report.volume_m3 - expected).abs() / expected < 0.02,
            "rocket shell volume {} vs analytic {expected}",
            res.report.volume_m3
        );

        // Exact length gate: nose tip at x = 0 and aft faces at x = length_m.
        let length = res.report.bbox_max_m[0] - res.report.bbox_min_m[0];
        assert!(
            res.report.bbox_min_m[0].abs() < 1e-9,
            "nose tip must sit at x = 0: {}",
            res.report.bbox_min_m[0]
        );
        assert!(
            (length - p.length_m).abs() < 1e-9,
            "bbox length {length} vs requested {}",
            p.length_m
        );
        // Four fins reach the exposed span around the body.
        let r_tip = 0.5 * p.body_diameter_m + p.fin_span_m;
        assert!((res.report.bbox_max_m[1] - r_tip).abs() < 1e-6);
        assert!((res.report.bbox_min_m[1] + r_tip).abs() < 1e-6);
        assert!((res.report.bbox_max_m[2] - r_tip).abs() < 1e-6);
        assert!((res.report.bbox_min_m[2] + r_tip).abs() < 1e-6);
    }

    #[test]
    fn a_rocket_ogive_nose_is_watertight_outward_and_full_between_cone_and_cylinder() {
        let base = RocketParams::default();
        let p = RocketParams {
            nose_shape: NoseShape::Ogive,
            ..base.clone()
        };
        let res = build_rocket(&p).unwrap();
        assert!(
            res.report.valid_for_solver,
            "errors: {:?}",
            res.report.errors
        );
        assert!(res.report.watertight);
        assert!(!res.report.normals_auto_flipped, "outward winding expected");
        assert!(res.report.repairs.is_empty(), "{:?}", res.report.repairs);

        // Numeric integral of pi * y(x)^2 for the tangent-ogive nose.
        let r = 0.5 * p.body_diameter_m;
        let l = p.nose_length_m;
        let steps = 10_000;
        let mut integral = 0.0;
        for i in 0..steps {
            let x = l * (i as f64 + 0.5) / steps as f64;
            let y = rocket_nose_radius(NoseShape::Ogive, r, l, x);
            integral += std::f64::consts::PI * y * y * (l / steps as f64);
        }
        let expected = expected_rocket_shell_volume(&p, integral);
        assert!(
            (res.report.volume_m3 - expected).abs() / expected < 0.02,
            "ogive shell volume {} vs numeric {expected}",
            res.report.volume_m3
        );
        let cylinder_nose = std::f64::consts::PI * r * r * l;
        let cone_nose = std::f64::consts::PI * r * r * l / 3.0;
        assert!(integral > cone_nose && integral < cylinder_nose);

        // Length is exact for the ogive too.
        let length = res.report.bbox_max_m[0] - res.report.bbox_min_m[0];
        assert!(
            (length - p.length_m).abs() < 1e-9,
            "{length} vs {}",
            p.length_m
        );
    }

    #[test]
    fn rocket_fin_count_variants_are_watertight_and_add_one_fin_volume() {
        let three = RocketParams {
            fin_count: 3,
            ..RocketParams::default()
        };
        let four = RocketParams::default();
        let m3 = build_rocket(&three).unwrap();
        let m4 = build_rocket(&four).unwrap();
        for (label, m) in [("3 fins", &m3), ("4 fins", &m4)] {
            assert!(m.report.valid_for_solver, "{label}: {:?}", m.report.errors);
            assert!(m.report.watertight, "{label}");
            assert_eq!(m.report.non_manifold_edges, 0, "{label}");
            assert!(!m.report.normals_auto_flipped, "{label}: outward winding");
            assert!(
                m.report.repairs.is_empty(),
                "{label}: {:?}",
                m.report.repairs
            );
            let length = m.report.bbox_max_m[0] - m.report.bbox_min_m[0];
            assert!(
                (length - four.length_m).abs() < 1e-9,
                "{label}: length {length}"
            );
        }
        let fin_t = four.fin_thickness_m;
        let fin_vol = fin_t
            * 0.5
            * (four.fin_root_chord_m + four.fin_tip_chord_m)
            * (four.fin_span_m + fin_t);
        let diff = m4.report.volume_m3 - m3.report.volume_m3;
        assert!(
            (diff - fin_vol).abs() / fin_vol < 0.02,
            "one more fin should add {fin_vol} m3, got {diff}"
        );
        assert_ne!(m3.report.sha256, m4.report.sha256);
    }

    #[test]
    fn rocket_barrowman_cp_is_behind_cg_with_static_margin_in_1_to_2_calibers() {
        let p = RocketParams::default();
        let cp = barrowman_cp(&p).unwrap();
        assert!(cp.label.contains("Barrowman") && cp.label.contains("not validated"));
        assert!(
            (cp.nose_cp_x_m - 2.0 / 3.0 * p.nose_length_m).abs() < 1e-12,
            "{} vs {}",
            cp.nose_cp_x_m,
            2.0 / 3.0 * p.nose_length_m
        );
        assert!(cp.cp_x_m > 0.0 && cp.cp_x_m < p.length_m);
        // Reference value computed from the standard Barrowman equations.
        assert!(
            (cp.cp_x_m - 0.72343).abs() < 5e-4,
            "reference rocket CP {} vs ~0.72343 m",
            cp.cp_x_m
        );

        // A sane CG (0.60 m from the nose) gives a stable rocket with a
        // 1-2 caliber margin.
        let stability = rocket_static_margin(&p, 0.60, 0.5).unwrap();
        assert!(stability.statically_stable);
        assert!(stability.static_margin_m > 0.0);
        assert!(
            (1.0..=2.0).contains(&stability.static_margin_calibers),
            "static margin {} cal not in 1..=2",
            stability.static_margin_calibers
        );
        assert!(stability.label.contains("Barrowman") && stability.label.contains("not validated"));
        assert!((stability.mass_kg - 0.5).abs() < 1e-12);

        // An ogive nose moves the nose CP (and total CP) forward of conical.
        let ogive = RocketParams {
            nose_shape: NoseShape::Ogive,
            ..p.clone()
        };
        let cp_ogive = barrowman_cp(&ogive).unwrap();
        assert!(
            cp_ogive.nose_cp_x_m < cp.nose_cp_x_m,
            "ogive nose CP {} should be ahead of conical {}",
            cp_ogive.nose_cp_x_m,
            cp.nose_cp_x_m
        );
        assert!(cp_ogive.cp_x_m < cp.cp_x_m);

        // A CG behind the CP is unstable, and reports a negative margin.
        let unstable = rocket_static_margin(&p, 0.9, 0.5).unwrap();
        assert!(!unstable.statically_stable);
        assert!(unstable.static_margin_calibers < 0.0);
    }

    #[test]
    fn rocket_invalid_parameters_are_refused_by_field_name() {
        let cases: Vec<(RocketParams, &str)> = vec![
            (
                RocketParams {
                    length_m: 0.0,
                    ..Default::default()
                },
                "length_m",
            ),
            (
                RocketParams {
                    nose_length_m: 1.2,
                    ..Default::default()
                },
                "nose_length_m",
            ),
            (
                RocketParams {
                    nose_shape: NoseShape::Ogive,
                    nose_length_m: 0.04,
                    ..Default::default()
                },
                "tangent ogive",
            ),
            (
                RocketParams {
                    fin_count: 5,
                    ..Default::default()
                },
                "fin_count",
            ),
            (
                RocketParams {
                    fin_count: 2,
                    ..Default::default()
                },
                "fin_count",
            ),
            (
                RocketParams {
                    fin_tip_chord_m: 0.2,
                    ..Default::default()
                },
                "fin_tip_chord_m",
            ),
            (
                RocketParams {
                    fin_span_m: -0.01,
                    ..Default::default()
                },
                "fin_span_m",
            ),
            (
                RocketParams {
                    fin_thickness_m: 0.06,
                    ..Default::default()
                },
                "fin_thickness_m",
            ),
            (
                RocketParams {
                    fin_root_chord_m: 0.95,
                    ..Default::default()
                },
                "fin_root_chord_m",
            ),
            (
                RocketParams {
                    motor_mount_outer_diameter_m: 0.1,
                    ..Default::default()
                },
                "motor_mount_outer_diameter_m",
            ),
            (
                RocketParams {
                    motor_mount_inner_diameter_m: 0.07,
                    ..Default::default()
                },
                "motor_mount_inner_diameter_m",
            ),
            (
                RocketParams {
                    motor_mount_length_m: 0.9,
                    ..Default::default()
                },
                "motor_mount_length_m",
            ),
            (
                RocketParams {
                    radial_points: 5,
                    ..Default::default()
                },
                "radial_points",
            ),
        ];
        for (params, needle) in cases {
            let err = build_rocket(&params).expect_err("invalid rocket must refuse");
            assert!(
                err.to_string().contains(needle),
                "expected '{needle}' in: {err}"
            );
        }
        // Bad CG and mass inputs for stability refuse by name.
        let p = RocketParams::default();
        let err = rocket_static_margin(&p, -0.1, 0.5).expect_err("negative CG");
        assert!(err.to_string().contains("cg_x_m"), "{err}");
        let err = rocket_static_margin(&p, 1.5, 0.5).expect_err("CG past tail");
        assert!(err.to_string().contains("cg_x_m"), "{err}");
        let err = rocket_static_margin(&p, 0.6, 0.0).expect_err("zero mass");
        assert!(err.to_string().contains("mass_kg"), "{err}");
    }
}
