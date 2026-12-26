// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! VTK XML (`.vtu`) field export and the reader that proves it.
//!
//! The panel used to write a report whose "field" was a synthetic `sin(x)` in an
//! ADF-shaped text sketch. A file that looks like a result and is not one is
//! worse than no file: it can be opened, coloured and mistaken for the solve.
//!
//! This module writes a real `.vtu` (VTK XML, UnstructuredGrid of hexahedron
//! cells) from the arrays a solve already holds — velocity, density, pressure —
//! with no HDF5 dependency, and reads it back so the round trip is measured
//! rather than assumed. Values are written as `{:?}` for `f64`, which is the
//! shortest representation that parses back to the identical bit pattern.
//!
//! Cells are `VTK_HEXAHEDRON` (12), not `VTK_VOXEL` (11): the connectivity
//! order written here is the hexahedron corner order, and external readers
//! that lack voxel support (meshio 5.3.5 drops type-11 cells with only a
//! warning) would silently lose every cell. The grid shape also travels as
//! `FieldData` (`blackbird_dims`) so the reader never has to guess which
//! factorisation of the cell count was meant. B5 verification: strict
//! spec-conformance gate tests below (independent XML parser) plus external
//! VTK 9.7.3 / meshio loads recorded in `docs/MODULE_MAP.md`.

use std::fmt::Write as _;

/// A solved (or synthetic, clearly labelled) field on a uniform grid.
#[derive(Debug, Clone, PartialEq)]
pub struct VtuField {
    pub title: String,
    pub dims: [usize; 3],
    pub origin: [f64; 3],
    pub spacing: [f64; 3],
    /// Velocity per cell, in the order `z * ny * nx + y * nx + x`.
    pub velocity: Vec<[f64; 3]>,
    pub density: Vec<f64>,
    pub pressure: Vec<f64>,
}

impl VtuField {
    fn cell_count(&self) -> Option<usize> {
        self.dims[0]
            .checked_mul(self.dims[1])
            .and_then(|n| n.checked_mul(self.dims[2]))
    }

    /// Check the arrays agree with the declared shape and hold real numbers.
    /// Every refusal names the field: a `.vtu` with a zero dimension, a
    /// non-finite origin, a zero/negative spacing, or a title that would
    /// break the XML comment is not written at all, rather than written as
    /// a file an external viewer rejects or misdraws.
    pub fn validate(&self) -> Result<(), String> {
        for (axis, &dim) in self.dims.iter().enumerate() {
            if dim == 0 {
                return Err(format!(
                    "dims[{axis}] is 0; a field needs at least one cell per axis"
                ));
            }
        }
        let n = self.cell_count().ok_or_else(|| {
            format!(
                "dims {:?} overflow the cell count; the grid is too large to export",
                self.dims
            )
        })?;
        // Connectivity and offsets are Int32 arrays in the file.
        let n_points = self.dims[0]
            .checked_add(1)
            .and_then(|px| {
                self.dims[1]
                    .checked_add(1)
                    .and_then(|py| px.checked_mul(py))
            })
            .and_then(|m| self.dims[2].checked_add(1).and_then(|pz| m.checked_mul(pz)))
            .ok_or_else(|| format!("dims {:?} overflow the point count", self.dims))?;
        if n_points > i32::MAX as usize || n > (i32::MAX as usize) / 8 {
            return Err(format!(
                "dims {:?} need {n_points} points and {} connectivity entries, \
                 beyond the Int32 arrays this writer emits",
                self.dims,
                n * 8
            ));
        }
        for (axis, &value) in self.origin.iter().enumerate() {
            if !value.is_finite() {
                return Err(format!("origin[{axis}] is not finite ({value})"));
            }
        }
        for (axis, &value) in self.spacing.iter().enumerate() {
            if !value.is_finite() || value <= 0.0 {
                return Err(format!(
                    "spacing[{axis}] must be finite and positive, got {value}"
                ));
            }
        }
        // The title rides in an XML comment after the root element. XML 1.0
        // forbids "--" inside a comment, a trailing "-", and most control
        // characters anywhere; refuse those titles by name instead of
        // emitting a file no XML parser will open.
        if self.title.contains("--") || self.title.ends_with('-') {
            return Err(format!(
                "title {:?} cannot ride in an XML comment ('--' is forbidden there); \
                 rename the field",
                self.title
            ));
        }
        if let Some(c) = self.title.chars().find(|&c| {
            !(c == '\t'
                || c == '\n'
                || c == '\r'
                || (c >= ' ' && c != '\u{fffe}' && c != '\u{ffff}'))
        }) {
            return Err(format!(
                "title carries character U+{:04X}, which XML 1.0 forbids",
                c as u32
            ));
        }
        for (name, len) in [
            ("velocity", self.velocity.len()),
            ("density", self.density.len()),
            ("pressure", self.pressure.len()),
        ] {
            if len != n {
                return Err(format!(
                    "{name} carries {len} values for a {}x{}x{} grid (needs {n})",
                    self.dims[0], self.dims[1], self.dims[2]
                ));
            }
        }
        if let Some((i, _)) = self
            .velocity
            .iter()
            .enumerate()
            .find(|(_, v)| v.iter().any(|c| !c.is_finite()))
        {
            return Err(format!("velocity at cell {i} is not finite"));
        }
        if let Some((i, _)) = self.density.iter().enumerate().find(|(_, v)| !v.is_finite()) {
            return Err(format!("density at cell {i} is not finite"));
        }
        if let Some((i, _)) = self.pressure.iter().enumerate().find(|(_, v)| !v.is_finite()) {
            return Err(format!("pressure at cell {i} is not finite"));
        }
        Ok(())
    }

    /// The `.vtu` text.
    pub fn to_vtu(&self) -> Result<String, String> {
        self.validate()?;
        let [nx, ny, nz] = self.dims;
        // Points: one per grid node, not per cell.
        let px = nx + 1;
        let py = ny + 1;
        let pz = nz + 1;
        let n_points = px * py * pz;
        let mut out = String::new();
        let _ = writeln!(out, "<?xml version=\"1.0\"?>");
        let _ = writeln!(
            out,
            "<VTKFile type=\"UnstructuredGrid\" version=\"0.1\" byte_order=\"LittleEndian\">"
        );
        let _ = writeln!(out, "  <UnstructuredGrid>");
        // The grid shape, so a reader recovers the exact dims instead of
        // guessing a factorisation of the cell count. FieldData is the
        // VTK XML home for dataset-level arrays like this (and TimeValue).
        let _ = writeln!(out, "    <FieldData>");
        let _ = writeln!(
            out,
            "      <DataArray type=\"Int32\" Name=\"blackbird_dims\" NumberOfTuples=\"1\" NumberOfComponents=\"3\" format=\"ascii\">"
        );
        let _ = writeln!(
            out,
            "        {} {} {}",
            self.dims[0], self.dims[1], self.dims[2]
        );
        let _ = writeln!(out, "      </DataArray>");
        let _ = writeln!(out, "    </FieldData>");
        let _ = writeln!(
            out,
            "    <Piece NumberOfPoints=\"{n_points}\" NumberOfCells=\"{}\">",
            nx * ny * nz
        );
        let _ = writeln!(
            out,
            "      <CellData Scalars=\"density\" Vectors=\"velocity\">"
        );
        // Velocity: one vector per cell, cell data.
        let _ = writeln!(
            out,
            "        <DataArray type=\"Float64\" Name=\"velocity\" NumberOfComponents=\"3\" format=\"ascii\">"
        );
        for v in &self.velocity {
            let _ = writeln!(out, "          {:?} {:?} {:?}", v[0], v[1], v[2]);
        }
        let _ = writeln!(out, "        </DataArray>");
        let _ = writeln!(
            out,
            "        <DataArray type=\"Float64\" Name=\"density\" NumberOfComponents=\"1\" format=\"ascii\">"
        );
        for v in &self.density {
            let _ = writeln!(out, "          {v:?}");
        }
        let _ = writeln!(out, "        </DataArray>");
        let _ = writeln!(
            out,
            "        <DataArray type=\"Float64\" Name=\"pressure\" NumberOfComponents=\"1\" format=\"ascii\">"
        );
        for v in &self.pressure {
            let _ = writeln!(out, "          {v:?}");
        }
        let _ = writeln!(out, "        </DataArray>");
        let _ = writeln!(out, "      </CellData>");
        // Points of the node lattice.
        let _ = writeln!(
            out,
            "      <Points>\n        <DataArray type=\"Float64\" NumberOfComponents=\"3\" format=\"ascii\">"
        );
        for k in 0..pz {
            for j in 0..py {
                for i in 0..px {
                    let x = self.origin[0] + self.spacing[0] * i as f64;
                    let y = self.origin[1] + self.spacing[1] * j as f64;
                    let z = self.origin[2] + self.spacing[2] * k as f64;
                    let _ = writeln!(out, "          {x:?} {y:?} {z:?}");
                }
            }
        }
        let _ = writeln!(out, "        </DataArray>\n      </Points>");
        // Hexahedron connectivity: eight corner node ids per cell, in the
        // VTK_HEXAHEDRON order (base quad counter-clockwise, then the top
        // quad in the same rotational order).
        let _ = writeln!(out, "      <Cells>");
        let _ = writeln!(
            out,
            "        <DataArray type=\"Int32\" Name=\"connectivity\" format=\"ascii\">"
        );
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    let base = i + px * (j + py * k);
                    let ids = [
                        base,
                        base + 1,
                        base + 1 + px,
                        base + px,
                        base + px * py,
                        base + 1 + px * py,
                        base + 1 + px + px * py,
                        base + px + px * py,
                    ];
                    let _ = writeln!(
                        out,
                        "          {} {} {} {} {} {} {} {}",
                        ids[0], ids[1], ids[2], ids[3], ids[4], ids[5], ids[6], ids[7]
                    );
                }
            }
        }
        let _ = writeln!(out, "        </DataArray>");
        let _ = writeln!(
            out,
            "        <DataArray type=\"Int32\" Name=\"offsets\" format=\"ascii\">"
        );
        for c in 1..=(nx * ny * nz) {
            let _ = writeln!(out, "          {}", c * 8);
        }
        let _ = writeln!(out, "        </DataArray>");
        let _ = writeln!(
            out,
            "        <DataArray type=\"UInt8\" Name=\"types\" format=\"ascii\">"
        );
        // VTK_HEXAHEDRON = 12. (VTK_VOXEL = 11 was written before B5 with
        // hexahedron corner order; meshio drops voxel cells entirely.)
        for _ in 0..(nx * ny * nz) {
            let _ = writeln!(out, "          12");
        }
        let _ = writeln!(out, "        </DataArray>");
        let _ = writeln!(out, "      </Cells>");
        let _ = writeln!(out, "    </Piece>");
        let _ = writeln!(out, "  </UnstructuredGrid>");
        let _ = writeln!(out, "</VTKFile>");
        let _ = writeln!(out, "<!-- {title} -->", title = self.title);
        Ok(out)
    }
}

/// Read back the arrays a [`VtuField`] wrote.
///
/// Deliberately only accepts what [`VtuField::to_vtu`] produces: this is a
/// round-trip check, not a general VTK reader. It refuses a file whose array
/// lengths do not match its cells, so a truncated write is an error, and it
/// recovers the real origin/spacing from the `Points` lattice (before B5 it
/// reported origin 0 / spacing 1 whatever the file said).
pub fn read_vtu(text: &str) -> Result<VtuField, String> {
    let cells: usize = {
        let start = text
            .find("NumberOfCells=\"")
            .ok_or("no NumberOfCells attribute")?
            + "NumberOfCells=\"".len();
        let end = text[start..]
            .find('"')
            .ok_or("unterminated NumberOfCells")?
            + start;
        text[start..end]
            .parse()
            .map_err(|e| format!("NumberOfCells: {e}"))?
    };
    let points: usize = {
        let start = text
            .find("NumberOfPoints=\"")
            .ok_or("no NumberOfPoints attribute")?
            + "NumberOfPoints=\"".len();
        let end = text[start..]
            .find('"')
            .ok_or("unterminated NumberOfPoints")?
            + start;
        text[start..end]
            .parse()
            .map_err(|e| format!("NumberOfPoints: {e}"))?
    };

    let array = |name: &str| -> Result<Vec<f64>, String> {
        let tag = format!("Name=\"{name}\"");
        let start = text.find(&tag).ok_or_else(|| format!("no array {name}"))?;
        // Ends at this DataArray's `</DataArray>`.
        let body_start = text[start..]
            .find('>')
            .ok_or_else(|| format!("array {name} has no closing '>'"))?
            + start
            + 1;
        let body_end = text[body_start..]
            .find("</DataArray>")
            .ok_or_else(|| format!("array {name} is unterminated"))?
            + body_start;
        text[body_start..body_end]
            .split_whitespace()
            .map(|tok| {
                let value: f64 = tok.parse().map_err(|e| format!("array {name}: {e}"))?;
                // f64 parsing accepts "NaN"/"inf"; a field value must be a
                // measurement, so refuse those tokens by name.
                if value.is_finite() {
                    Ok(value)
                } else {
                    Err(format!("array {name} carries non-finite token {tok:?}"))
                }
            })
            .collect()
    };

    let velocity_flat = array("velocity")?;
    if velocity_flat.len() != cells * 3 {
        return Err(format!(
            "velocity carries {} values for {cells} cells",
            velocity_flat.len()
        ));
    }
    // The length is checked above to be exactly `cells * 3`, so the chunked
    // view has no remainder to drop.
    let velocity = velocity_flat.as_chunks::<3>().0.to_vec();
    let density = array("density")?;
    let pressure = array("pressure")?;
    if density.len() != cells || pressure.len() != cells {
        return Err(format!(
            "density has {} and pressure has {} values for {cells} cells",
            density.len(),
            pressure.len()
        ));
    }
    if points == 0 {
        return Err("a field needs at least one point".to_string());
    }
    // Dims come from the writer's FieldData when present (exact); files
    // written before B5 fall back to factorising points/cells, which is
    // ambiguous for some shapes and is only kept for those old files.
    let dims = match array("blackbird_dims") {
        Ok(values) => {
            if values.len() != 3 || values.iter().any(|v| *v < 1.0 || v.fract() != 0.0) {
                return Err(format!(
                    "blackbird_dims {values:?} is not three positive integers"
                ));
            }
            let dims = [values[0] as usize, values[1] as usize, values[2] as usize];
            if dims[0] * dims[1] * dims[2] != cells
                || (dims[0] + 1) * (dims[1] + 1) * (dims[2] + 1) != points
            {
                return Err(format!(
                    "blackbird_dims {dims:?} disagrees with {cells} cells / {points} points"
                ));
            }
            dims
        }
        Err(_) => infer_dims(points, cells)?,
    };
    let (origin, spacing) = recover_lattice(text, points, dims)?;
    Ok(VtuField {
        title: text
            .rsplit("<!--")
            .next()
            .and_then(|t| t.split("-->").next())
            .unwrap_or("")
            .trim()
            .to_string(),
        dims,
        origin,
        spacing,
        velocity,
        density,
        pressure,
    })
}

/// Recover origin and spacing from the `Points` DataArray and check every
/// point sits on the uniform lattice those imply. The writer emits exactly
/// that lattice; anything else is not a file this reader claims to read.
fn recover_lattice(
    text: &str,
    points: usize,
    dims: [usize; 3],
) -> Result<([f64; 3], [f64; 3]), String> {
    let points_tag = text.find("<Points>").ok_or("no <Points> element")?;
    // Skip past `<Points>` and then past the DataArray opening tag.
    let after_points = text[points_tag..]
        .find('>')
        .map(|open| points_tag + open + 1)
        .ok_or("no <Points> element")?;
    let body_start = text[after_points..]
        .find('>')
        .map(|close| after_points + close + 1)
        .ok_or("Points DataArray has no closing '>'")?;
    let body_end = text[body_start..]
        .find("</DataArray>")
        .ok_or("Points DataArray is unterminated")?
        + body_start;
    let coords: Vec<f64> = text[body_start..body_end]
        .split_whitespace()
        .map(|tok| {
            let value: f64 = tok.parse().map_err(|e| format!("Points: {e}"))?;
            if value.is_finite() {
                Ok(value)
            } else {
                Err(format!("Points carries non-finite token {tok:?}"))
            }
        })
        .collect::<Result<_, _>>()?;
    if coords.len() != points * 3 {
        return Err(format!(
            "Points carries {} values for {points} points",
            coords.len()
        ));
    }
    let point = |i: usize| [coords[3 * i], coords[3 * i + 1], coords[3 * i + 2]];
    let [px, py, _pz] = [dims[0] + 1, dims[1] + 1, dims[2] + 1];
    let origin = point(0);
    // Neighbours along each axis in the writer's x-fastest node order.
    let spacing = [
        point(1)[0] - origin[0],
        point(px)[1] - origin[1],
        point(px * py)[2] - origin[2],
    ];
    for (axis, &value) in spacing.iter().enumerate() {
        if !value.is_finite() || value <= 0.0 {
            return Err(format!(
                "Points lattice spacing[{axis}] is {value}; not the uniform grid the writer emits"
            ));
        }
    }
    for (index, chunk) in coords.as_chunks::<3>().0.iter().enumerate() {
        let (i, j, k) = (index % px, (index / px) % py, index / (px * py));
        for axis in 0..3 {
            let step = [i, j, k][axis] as f64;
            let want = origin[axis] + spacing[axis] * step;
            let tol = 1e-9 * want.abs().max(1.0);
            if (chunk[axis] - want).abs() > tol {
                return Err(format!(
                    "point {index} is {chunk:?}, off the uniform lattice \
                     (origin {origin:?}, spacing {spacing:?})"
                ));
            }
        }
    }
    Ok((origin, spacing))
}

fn infer_dims(points: usize, cells: usize) -> Result<[usize; 3], String> {
    for nz in 1..=cells {
        for ny in 1..=cells {
            for nx in 1..=cells {
                if nx * ny * nz != cells {
                    continue;
                }
                if (nx + 1) * (ny + 1) * (nz + 1) == points {
                    return Ok([nx, ny, nz]);
                }
            }
        }
    }
    Err(format!(
        "{points} points and {cells} cells do not form a box grid"
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn small_field() -> VtuField {
        let dims = [3usize, 2, 2];
        let n = dims[0] * dims[1] * dims[2];
        VtuField {
            title: "test".to_string(),
            dims,
            origin: [0.0, 0.0, 0.0],
            spacing: [0.1, 0.2, 0.3],
            velocity: (0..n)
                .map(|i| {
                    [
                        i as f64 * 0.1,
                        -(i as f64) * 0.25,
                        1.0 / (i as f64 + 1.0),
                    ]
                })
                .collect(),
            density: (0..n).map(|i| 1.0 + i as f64 * 1.0e-6).collect(),
            pressure: (0..n).map(|i| 0.3 + i as f64 / 7.0).collect(),
        }
    }

    #[test]
    fn the_writer_and_reader_recover_the_arrays_to_the_last_bit() {
        let f = small_field();
        let text = f.to_vtu().expect("a valid field writes");
        assert!(text.contains("<VTKFile type=\"UnstructuredGrid\""));
        let back = read_vtu(&text).expect("our own file parses");
        assert_eq!(back.dims, f.dims);
        assert_eq!(back.density.len(), f.density.len());
        let mut worst: f64 = 0.0;
        for (a, b) in back.density.iter().zip(f.density.iter()) {
            worst = worst.max((a - b).abs());
        }
        for (a, b) in back.pressure.iter().zip(f.pressure.iter()) {
            worst = worst.max((a - b).abs());
        }
        for (a, b) in back.velocity.iter().zip(f.velocity.iter()) {
            for k in 0..3 {
                worst = worst.max((a[k] - b[k]).abs());
            }
        }
        println!("vtu round trip: worst array difference {worst:e}");
        assert!(worst <= 1.0e-12, "round trip lost data: {worst:e}");
    }

    #[test]
    fn a_field_that_does_not_match_its_shape_is_refused() {
        let mut f = small_field();
        f.density.pop();
        let err = f.to_vtu().unwrap_err();
        assert!(err.contains("density"), "{err}");
    }

    // ---- B5: VTU spec-conformance gate ----
    //
    // The XML parser below is written from the XML 1.0 / VTK XML file-format
    // rules, not from `to_vtu`: it checks well-formedness (matching tags,
    // quoted attributes, legal comments, one root), then the VTK XML
    // semantics an external reader relies on (Piece counts, DataArray
    // type/format/components, offsets, cell types, connectivity geometry).
    // External-reader verification (VTK 9.7.3 + meshio 5.3.5) is recorded in
    // docs/MODULE_MAP.md B5 and reproduced by scripts/verify_vtk_external.py
    // on files dumped via BLACKBIRD_VTK_DUMP_DIR.

    #[derive(Debug)]
    struct Xml {
        name: String,
        attrs: Vec<(String, String)>,
        children: Vec<Xml>,
        text: String,
    }

    impl Xml {
        fn attr(&self, name: &str) -> Option<&str> {
            self.attrs
                .iter()
                .find(|(n, _)| n == name)
                .map(|(_, v)| v.as_str())
        }
        fn child(&self, name: &str) -> Option<&Xml> {
            self.children.iter().find(|c| c.name == name)
        }
        fn find_all<'a>(&'a self, name: &str, out: &mut Vec<&'a Xml>) {
            if self.name == name {
                out.push(self);
            }
            for child in &self.children {
                child.find_all(name, out);
            }
        }
        fn numbers(&self) -> Vec<f64> {
            self.text
                .split_whitespace()
                .map(|tok| tok.parse().expect("DataArray token is a number"))
                .collect()
        }
    }

    fn check_entities(s: &str, what: &str) -> Result<(), String> {
        let mut rest = s;
        while let Some(i) = rest.find('&') {
            let tail = &rest[i..];
            let ok = ["&amp;", "&lt;", "&gt;", "&quot;", "&apos;"]
                .iter()
                .any(|e| tail.starts_with(e))
                || (tail.starts_with("&#") && tail[2..].contains(';'));
            if !ok {
                return Err(format!("unescaped '&' in {what}: {s:?}"));
            }
            rest = &tail[1..];
        }
        Ok(())
    }

    fn parse_xml(text: &str) -> Result<Xml, String> {
        let mut stack: Vec<Xml> = Vec::new();
        let mut root: Option<Xml> = None;
        let mut pos = 0usize;
        let attach = |node: Xml, stack: &mut Vec<Xml>, root: &mut Option<Xml>| {
            if let Some(parent) = stack.last_mut() {
                parent.children.push(node);
            } else if root.is_none() {
                *root = Some(node);
            } else {
                return Err("more than one root element".to_string());
            }
            Ok::<(), String>(())
        };
        while pos < text.len() {
            let rest = &text[pos..];
            if let Some(decl) = rest.strip_prefix("<?") {
                let end = decl.find("?>").ok_or("unterminated <?...?> declaration")?;
                pos += 2 + end + 2;
            } else if let Some(comment) = rest.strip_prefix("<!--") {
                let end = comment.find("-->").ok_or("unterminated XML comment")?;
                let inner = &comment[..end];
                if inner.contains("--") || inner.ends_with('-') {
                    return Err(format!("XML comment {inner:?} contains '--'"));
                }
                pos += 4 + end + 3;
            } else if let Some(close) = rest.strip_prefix("</") {
                let end = close.find('>').ok_or("unterminated closing tag")?;
                let name = close[..end].trim();
                let node = stack
                    .pop()
                    .ok_or_else(|| format!("closing </{name}> with no open element"))?;
                if node.name != name {
                    return Err(format!("</{name}> closes <{}>", node.name));
                }
                attach(node, &mut stack, &mut root)?;
                pos += 2 + end + 1;
            } else if rest.starts_with('<') {
                let end = rest.find('>').ok_or("unterminated opening tag")?;
                let inner = &rest[1..end];
                let (inner, self_closing) = match inner.strip_suffix('/') {
                    Some(stripped) => (stripped.trim_end(), true),
                    None => (inner, false),
                };
                let mut parts = inner.splitn(2, char::is_whitespace);
                let name = parts.next().unwrap_or("").to_string();
                if name.is_empty() {
                    return Err("tag with no name".to_string());
                }
                let mut attrs = Vec::new();
                let mut attr_rest = parts.next().unwrap_or("").trim_start();
                while !attr_rest.is_empty() {
                    let eq = attr_rest
                        .find('=')
                        .ok_or_else(|| format!("attribute in <{name}> has no '='"))?;
                    let attr_name = attr_rest[..eq].trim().to_string();
                    let after_eq = attr_rest[eq + 1..].trim_start();
                    let quote = after_eq.chars().next().ok_or("attribute with no value")?;
                    if quote != '"' && quote != '\'' {
                        return Err(format!("attribute {attr_name} value is not quoted"));
                    }
                    let value_end = after_eq[1..]
                        .find(quote)
                        .ok_or_else(|| format!("attribute {attr_name} value is unterminated"))?;
                    let value = &after_eq[1..1 + value_end];
                    check_entities(value, "attribute value")?;
                    if attrs
                        .iter()
                        .any(|(n, _): &(String, String)| *n == attr_name)
                    {
                        return Err(format!("duplicate attribute {attr_name} on <{name}>"));
                    }
                    attrs.push((attr_name, value.to_string()));
                    attr_rest = after_eq[1 + value_end + 1..].trim_start();
                }
                let node = Xml {
                    name,
                    attrs,
                    children: Vec::new(),
                    text: String::new(),
                };
                if self_closing {
                    attach(node, &mut stack, &mut root)?;
                } else {
                    stack.push(node);
                }
                pos += end + 1;
            } else {
                let end = rest.find('<').unwrap_or(rest.len());
                let chunk = &rest[..end];
                check_entities(chunk, "element text")?;
                if let Some(top) = stack.last_mut() {
                    top.text.push_str(chunk);
                } else if !chunk.trim().is_empty() {
                    return Err(format!("text outside the root element: {chunk:?}"));
                }
                pos += end;
            }
        }
        if let Some(open) = stack.last() {
            return Err(format!("<{}> is never closed", open.name));
        }
        root.ok_or_else(|| "no root element".to_string())
    }

    #[test]
    fn vtu_export_conforms_to_the_vtk_xml_specification() {
        let mut f = small_field();
        f.origin = [0.5, -1.0, 2.0];
        let text = f.to_vtu().expect("a valid field writes");
        if let Ok(dir) = std::env::var("BLACKBIRD_VTK_DUMP_DIR") {
            let path = std::path::Path::new(&dir).join("blackbird_field.vtu");
            std::fs::write(&path, &text)
                .unwrap_or_else(|e| panic!("dumping {}: {e}", path.display()));
        }
        let root = parse_xml(&text).expect("well-formed XML");
        assert_eq!(root.name, "VTKFile");
        assert_eq!(root.attr("type"), Some("UnstructuredGrid"));
        assert!(root.attr("version").is_some(), "VTKFile needs a version");
        assert!(
            matches!(root.attr("byte_order"), Some("LittleEndian" | "BigEndian")),
            "byte_order {:?}",
            root.attr("byte_order")
        );
        // ASCII form throughout: no appended binary section to misread.
        let mut appended = Vec::new();
        root.find_all("AppendedData", &mut appended);
        assert!(
            appended.is_empty(),
            "ascii writer must not emit AppendedData"
        );

        let grid = root.child("UnstructuredGrid").expect("UnstructuredGrid");
        let dims_array = grid
            .child("FieldData")
            .and_then(|fd| fd.child("DataArray"))
            .expect("FieldData blackbird_dims");
        assert_eq!(dims_array.attr("Name"), Some("blackbird_dims"));
        assert_eq!(dims_array.numbers(), vec![3.0, 2.0, 2.0]);

        let piece = grid.child("Piece").expect("Piece");
        let n_cells = 3 * 2 * 2;
        let n_points = 4 * 3 * 3;
        assert_eq!(piece.attr("NumberOfCells"), Some("12"));
        assert_eq!(piece.attr("NumberOfPoints"), Some("36"));

        // Every DataArray: known VTK type, ascii format.
        let mut arrays = Vec::new();
        root.find_all("DataArray", &mut arrays);
        for array in &arrays {
            assert_eq!(array.attr("format"), Some("ascii"), "{array:?}");
            assert!(
                matches!(
                    array.attr("type"),
                    Some("Float64" | "Float32" | "Int32" | "Int64" | "UInt8" | "UInt32")
                ),
                "DataArray type {:?}",
                array.attr("type")
            );
        }
        fn named<'a>(section: &'a Xml, name: &str) -> &'a Xml {
            section
                .children
                .iter()
                .find(|c| c.name == "DataArray" && c.attr("Name") == Some(name))
                .unwrap_or_else(|| panic!("no {name} DataArray in <{}>", section.name))
        }

        // Points: 3 components, exact lattice.
        let points_section = piece.child("Points").expect("Points");
        let points = &points_section.children[0];
        assert_eq!(points.attr("NumberOfComponents"), Some("3"));
        let coords = points.numbers();
        assert_eq!(coords.len(), 3 * n_points);
        let point = |id: usize| [coords[3 * id], coords[3 * id + 1], coords[3 * id + 2]];

        // Cells: connectivity / offsets / types agree with the counts, the
        // type is hexahedron (12), and each cell's corners sit where the
        // hexahedron corner order says they must.
        let cells_section = piece.child("Cells").expect("Cells");
        let connectivity = named(cells_section, "connectivity").numbers();
        let offsets = named(cells_section, "offsets").numbers();
        let types = named(cells_section, "types").numbers();
        assert_eq!(connectivity.len(), 8 * n_cells);
        assert_eq!(offsets.len(), n_cells);
        for (i, &offset) in offsets.iter().enumerate() {
            assert_eq!(offset, 8.0 * (i + 1) as f64, "offsets must step by 8");
        }
        assert!(types.iter().all(|&t| t == 12.0), "types {types:?}");
        const HEX_CORNERS: [[usize; 3]; 8] = [
            [0, 0, 0],
            [1, 0, 0],
            [1, 1, 0],
            [0, 1, 0],
            [0, 0, 1],
            [1, 0, 1],
            [1, 1, 1],
            [0, 1, 1],
        ];
        for cell in 0..n_cells {
            let (i, j, k) = (cell % 3, (cell / 3) % 2, cell / 6);
            for (corner, offset) in HEX_CORNERS.iter().enumerate() {
                let id = connectivity[8 * cell + corner] as usize;
                assert!(id < n_points, "connectivity id {id} out of range");
                let got = point(id);
                for axis in 0..3 {
                    let step = [i, j, k][axis] + offset[axis];
                    let want = f.origin[axis] + f.spacing[axis] * step as f64;
                    assert!(
                        (got[axis] - want).abs() < 1e-12,
                        "cell {cell} corner {corner} axis {axis}: {got:?} vs {want}"
                    );
                }
            }
        }

        // CellData: declared scalars/vectors exist, counts and values match.
        let cell_data = piece.child("CellData").expect("CellData");
        assert_eq!(cell_data.attr("Scalars"), Some("density"));
        assert_eq!(cell_data.attr("Vectors"), Some("velocity"));
        let velocity = named(cell_data, "velocity");
        assert_eq!(velocity.attr("NumberOfComponents"), Some("3"));
        let velocity_values = velocity.numbers();
        assert_eq!(velocity_values.len(), 3 * n_cells);
        for (cell, want) in f.velocity.iter().enumerate() {
            assert_eq!(&velocity_values[3 * cell..3 * cell + 3], want);
        }
        assert_eq!(named(cell_data, "density").numbers(), f.density);
        assert_eq!(named(cell_data, "pressure").numbers(), f.pressure);
    }

    #[test]
    fn vtu_round_trip_recovers_dims_origin_spacing_and_title() {
        // Asymmetric dims: factorising 24 cells / 60 points alone cannot
        // distinguish [2,3,4] from [4,3,2]; the FieldData dims must win.
        let dims = [2usize, 3, 4];
        let n = dims[0] * dims[1] * dims[2];
        let f = VtuField {
            title: "asymmetric field".to_string(),
            dims,
            origin: [0.5, -1.0, 2.0],
            spacing: [0.1, 0.2, 0.3],
            velocity: vec![[1.0, 2.0, 3.0]; n],
            density: vec![1.5; n],
            pressure: vec![0.5; n],
        };
        let back = read_vtu(&f.to_vtu().expect("valid field")).expect("round trip");
        assert_eq!(back.dims, dims);
        assert_eq!(back.title, "asymmetric field");
        for axis in 0..3 {
            assert!((back.origin[axis] - f.origin[axis]).abs() < 1e-12);
            assert!((back.spacing[axis] - f.spacing[axis]).abs() < 1e-12);
        }
    }

    #[test]
    fn vtu_export_refuses_invalid_inputs_by_name() {
        let mut f = small_field();
        f.dims = [0, 2, 2];
        assert!(f.to_vtu().unwrap_err().contains("dims[0] is 0"));
        let mut f = small_field();
        f.dims = [usize::MAX, 2, 1];
        assert!(f.to_vtu().unwrap_err().contains("overflow"));
        let mut f = small_field();
        f.spacing[1] = 0.0;
        assert!(f.to_vtu().unwrap_err().contains("spacing[1]"));
        let mut f = small_field();
        f.spacing[0] = -0.1;
        assert!(f.to_vtu().unwrap_err().contains("spacing[0]"));
        let mut f = small_field();
        f.origin[2] = f64::INFINITY;
        assert!(f.to_vtu().unwrap_err().contains("origin[2] is not finite"));
        let mut f = small_field();
        f.title = "a -- b".to_string();
        assert!(f.to_vtu().unwrap_err().contains("XML comment"));
        let mut f = small_field();
        f.title = "trailing-".to_string();
        assert!(f.to_vtu().unwrap_err().contains("XML comment"));
        let mut f = small_field();
        f.title = "bad\u{1}title".to_string();
        assert!(f.to_vtu().unwrap_err().contains("U+0001"));
        let mut f = small_field();
        f.pressure[0] = f64::NAN;
        assert!(f
            .to_vtu()
            .unwrap_err()
            .contains("pressure at cell 0 is not finite"));

        // The reader refuses a non-finite token instead of importing NaN.
        let text = small_field().to_vtu().expect("valid field");
        let poisoned = text.replacen("\n          1.0\n", "\n          NaN\n", 1);
        assert_ne!(poisoned, text, "density first value must be replaceable");
        let err = read_vtu(&poisoned).unwrap_err();
        assert!(err.contains("non-finite"), "{err}");
    }
}
