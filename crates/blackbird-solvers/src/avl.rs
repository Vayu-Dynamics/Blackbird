// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! AVL input parsing, mapping to the Blackbird VLM, and AVL emission.
//!
//! Grammar source: AVL 3.40 User Primer, Drela & Youngren, last update
//! 22 Feb 22, https://web.mit.edu/drela/Public/web/avl/avl_doc.txt -
//! section 5.2.1 (file header), section 5.3 (keyword hierarchy and data
//! formats), and section 5.4 (spacing). The coordinate system is X
//! downstream, Y out the right wing, and Z up.

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::vlm::VlmWingConfig;

/// Errors reported while parsing an AVL file or mapping it to a VLM config.
#[derive(Debug, Error)]
pub enum AvlError {
    /// Failure to read an AVL file in a path-based helper.
    #[error("failed to read AVL file: {0}")]
    Io(String),
    /// An unrecognised keyword was encountered.
    #[error("unknown AVL keyword '{keyword}' at line {line}")]
    UnknownKeyword {
        /// The unrecognised keyword token.
        keyword: String,
        /// The 1-based line number of the keyword.
        line: usize,
    },
    /// A SECTION, or another structural data line, was malformed.
    #[error("malformed SECTION at line {line}: {detail}")]
    MalformedSection {
        /// The 1-based line number of the malformed data.
        line: usize,
        /// Human-readable details naming the keyword and problem.
        detail: String,
    },
    /// A surface contained fewer than the two sections AVL requires.
    #[error("surface '{surface}' has fewer than 2 sections (AVL requires at least 2)")]
    TooFewSections {
        /// The name of the offending surface.
        surface: String,
    },
    /// A SECTION data line gave a non-positive chord.
    #[error("section chord <= 0 at line {line}")]
    NonPositiveChord {
        /// The 1-based line number of the SECTION data line.
        line: usize,
    },
    /// One of the five AVL header lines could not be parsed.
    #[error("invalid AVL header at line {line}: {detail}")]
    InvalidHeader {
        /// The 1-based line number of the header line.
        line: usize,
        /// Human-readable details of the header problem.
        detail: String,
    },
    /// The file contained no lifting SURFACE.
    #[error("no lifting SURFACE in AVL file")]
    NoLiftingSurface,
    /// An AVL surface could not be represented by the VLM configuration.
    #[error("cannot map AVL surface to VLM config: {detail}")]
    InvalidMapping {
        /// Human-readable details of the mapping problem.
        detail: String,
    },
}

/// One AVL CONTROL definition, stored verbatim as declared in the file
/// (AVL primer section 5.3: `name gain Xhinge hx hy hz SgnDup`).
/// Solved through the thin-airfoil flap-effectiveness model in
/// [`control_effectiveness`]: a deflection input (degrees of the control
/// variable) becomes `gain * input` degrees of flap, which enters the
/// lattice as an equivalent section-incidence increment
/// `tau(Xhinge) * gain * input` on the panels the control spans. On a
/// `YDUPLICATE` mirror copy the increment carries the `SgnDup` sign
/// (`+1` flap/elevator-like, `-1` aileron-like). This is a stated
/// equivalent-incidence model, not a hinged-panel geometry: the hinge
/// vector is validated and recorded, and a hinge axis far from the local
/// span direction is warned about by name because the model does not use
/// it.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AvlControl {
    /// Control-surface name.
    pub name: String,
    /// Deflection gain (control deflection per unit input).
    pub gain: f64,
    /// Chord fraction of the hinge line.
    pub x_hinge: f64,
    /// Hinge-line direction vector.
    pub hinge: [f64; 3],
    /// Hinge sign / duplicate flag.
    pub sign_dup: f64,
}

/// One AVL SECTION, after SCALE, TRANSLATE, and ANGLE have been applied.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AvlSection {
    /// Leading-edge x coordinate [m].
    pub x_le: f64,
    /// Leading-edge y coordinate [m].
    pub y_le: f64,
    /// Leading-edge z coordinate [m].
    pub z_le: f64,
    /// Section chord [m].
    pub chord_m: f64,
    /// Section incidence angle [deg], including any surface ANGLE.
    pub ainc_deg: f64,
    /// Recorded airfoil declaration, for example `NACA 0012`.
    pub airfoil: Option<String>,
    /// CONTROL definitions attached to this section, with hinge geometry.
    pub controls: Vec<AvlControl>,
}

/// One AVL SURFACE with its sections and resolved lattice counts.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AvlSurface {
    /// Surface name from the line following SURFACE.
    pub name: String,
    /// Last surface airfoil declaration, if any.
    pub airfoil: Option<String>,
    /// Accumulated ANGLE/AINC value [deg].
    pub angle_deg: f64,
    /// Sections in file order.
    pub sections: Vec<AvlSection>,
    /// Whether YDUPLICATE was declared for this surface.
    pub duplicated: bool,
    /// Maximum absolute consecutive leading-edge x step [m].
    pub max_sweep_m: f64,
    /// Maximum absolute consecutive leading-edge z step [m].
    pub max_dihedral_m: f64,
    /// Surface-level or accumulated per-section spanwise count.
    pub n_span: Option<usize>,
    /// Chordwise count from the SURFACE data line.
    pub n_chord: Option<usize>,
    /// YDUPLICATE mirroring plane [m], if declared.
    pub ydupl_m: Option<f64>,
    /// COMPONENT index, if declared (recorded and re-emitted; it groups
    /// surfaces for AVL trim bookkeeping and does not change the lattice).
    #[serde(default)]
    pub component: Option<i64>,
    /// INDEX value, if declared (recorded and re-emitted, as COMPONENT).
    #[serde(default)]
    pub index: Option<i64>,
}

/// One AVL BODY, recorded but not solved by the VLM.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AvlBody {
    /// Body name from the line following BODY.
    pub name: String,
    /// Number of body stations from the BODY data line.
    pub n_body: usize,
    /// Body station spacing from the BODY data line.
    pub bspace: f64,
    /// BFILE filename, if declared.
    pub bfile: Option<String>,
    /// YDUPLICATE plane [m], if declared (recorded; body not solved).
    #[serde(default)]
    pub yduplicate_m: Option<f64>,
    /// SCALE factors, if declared (recorded; body not solved).
    #[serde(default)]
    pub scale: Option<[f64; 3]>,
    /// TRANSLATE offsets [m], if declared (recorded; body not solved).
    #[serde(default)]
    pub translate_m: Option<[f64; 3]>,
}

/// A parsed AVL file: the section 5.2.1 header plus surfaces and bodies.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AvlFile {
    /// Header title line.
    pub title: String,
    /// Header Mach number.
    pub mach: f64,
    /// Header reference area [m^2].
    pub sref_m2: f64,
    /// Header reference chord [m].
    pub cref_m: f64,
    /// Header reference span [m].
    pub bref_m: f64,
    /// Header symmetry flags (iYsym, iZsym, Zsym): mirror flags and the
    /// symmetry-plane offset [m] from the header line.
    pub symmetry: (i64, i64, f64),
    /// Header moment-reference point Xref [m]; pitching moment is taken
    /// about this point.
    #[serde(default)]
    pub xref_m: f64,
    /// Header moment-reference point Yref [m].
    #[serde(default)]
    pub yref_m: f64,
    /// Header moment-reference point Zref [m].
    #[serde(default)]
    pub zref_m: f64,
    /// Optional sixth header line: profile-drag coefficient CDp. Recorded
    /// and re-emitted; the lattice reports induced drag only, so a
    /// non-zero CDp is warned about by name at parse time.
    #[serde(default)]
    pub cdp: Option<f64>,
    /// Lifting surfaces in file order.
    pub surfaces: Vec<AvlSurface>,
    /// Bodies in file order.
    pub bodies: Vec<AvlBody>,
    /// Non-fatal parsing and capability warnings.
    pub warnings: Vec<String>,
}

/// Parse AVL text using the primer section 5.2.1 header and section 5.3 keyword hierarchy.
pub fn parse_avl(text: &str) -> Result<AvlFile, AvlError> {
    let mut lines: Vec<(usize, String)> = Vec::new();
    for (index, raw_line) in text.lines().enumerate() {
        let line_number = index + 1;
        let without_comment = match raw_line.find('!') {
            Some(position) => &raw_line[..position],
            None => raw_line,
        };
        let trimmed = without_comment.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        lines.push((line_number, trimmed.to_string()));
    }

    if lines.len() < 5 {
        let line = lines.last().map(|entry| entry.0).unwrap_or(1);
        return Err(AvlError::InvalidHeader {
            line,
            detail: format!("expected 5 header lines, found {}", lines.len()),
        });
    }

    let title = lines[0].1.clone();
    let mach_values = header_floats(&lines[1].1, lines[1].0, 1, "Mach")?;
    let mach = mach_values[0];
    // iYsym and iZsym are integer mirror flags; Zsym is the plane offset.
    // parse_int_token accepts integral floats, so "0.0" headers still parse.
    let symmetry_tokens: Vec<&str> = lines[2].1.split_whitespace().collect();
    if symmetry_tokens.len() != 3 {
        return Err(AvlError::InvalidHeader {
            line: lines[2].0,
            detail: format!(
                "expected 3 iYsym iZsym Zsym value(s), found {}",
                symmetry_tokens.len()
            ),
        });
    }
    let symmetry_error = |detail: String| AvlError::InvalidHeader {
        line: lines[2].0,
        detail: format!("iYsym iZsym Zsym: {detail}"),
    };
    let symmetry = (
        parse_int_token(symmetry_tokens[0]).map_err(&symmetry_error)?,
        parse_int_token(symmetry_tokens[1]).map_err(&symmetry_error)?,
        parse_f64_token(symmetry_tokens[2]).map_err(symmetry_error)?,
    );
    let reference_values = header_floats(&lines[3].1, lines[3].0, 3, "Sref Cref Bref")?;
    let sref_m2 = reference_values[0];
    let cref_m = reference_values[1];
    let bref_m = reference_values[2];
    for (name, value) in [("Sref", sref_m2), ("Cref", cref_m), ("Bref", bref_m)] {
        if value <= 0.0 {
            return Err(AvlError::InvalidHeader {
                line: lines[3].0,
                detail: format!("{name} must be positive, found {value}"),
            });
        }
    }
    if mach < 0.0 {
        return Err(AvlError::InvalidHeader {
            line: lines[1].0,
            detail: format!("Mach must not be negative, found {mach}"),
        });
    }
    let reference_point_values = header_floats(&lines[4].1, lines[4].0, 3, "Xref Yref Zref")?;
    let (xref_m, yref_m, zref_m) = (
        reference_point_values[0],
        reference_point_values[1],
        reference_point_values[2],
    );

    let mut start_index = 5usize;
    let mut cdp: Option<f64> = None;
    if start_index < lines.len() {
        let candidate_tokens: Vec<&str> = lines[start_index].1.split_whitespace().collect();
        if candidate_tokens.len() == 1 {
            if let Ok(value) = parse_f64_token(candidate_tokens[0]) {
                // The optional sixth header line is the CDp value.
                cdp = Some(value);
                start_index += 1;
            }
        }
    }

    let mut source = DataSource {
        lines,
        index: start_index,
        pending: None,
    };
    let mut surfaces: Vec<AvlSurface> = Vec::new();
    let mut bodies: Vec<AvlBody> = Vec::new();
    let mut warnings: Vec<String> = Vec::new();
    if let Some(value) = cdp {
        if value != 0.0 {
            warnings.push(format!(
                "header CDp {value} is recorded but not added - the lattice \
                 reports induced drag only, no profile drag"
            ));
        }
    }
    if symmetry.0 != 0 || symmetry.1 != 0 {
        warnings.push(format!(
            "header symmetry iYsym={} iZsym={} Zsym={} is recorded but not \
             applied as a mirroring rule - declare YDUPLICATE on each \
             half-surface that should be mirrored",
            symmetry.0, symmetry.1, symmetry.2
        ));
    }
    let mut current = Current::None;

    while let Some((line_number, raw_line)) = source.next_data() {
        let trimmed_line = raw_line.trim().to_string();
        if trimmed_line.is_empty() {
            continue;
        }
        let (first_token, remainder) = match trimmed_line.find(char::is_whitespace) {
            Some(position) => (
                trimmed_line[..position].to_string(),
                trimmed_line[position..].trim().to_string(),
            ),
            None => (trimmed_line.clone(), String::new()),
        };
        let keyword = first_token.to_ascii_uppercase();
        let dispatch_owned = match canonical_keyword(&keyword) {
            Some(value) => value,
            None => {
                return Err(AvlError::UnknownKeyword {
                    keyword: keyword.clone(),
                    line: line_number,
                })
            }
        };
        let dispatch = dispatch_owned.as_str();
        if !remainder.is_empty() {
            source.pending = Some((line_number, remainder));
        }

        if dispatch == "SURFACE" {
            close_current(&mut current, &mut surfaces, &mut bodies, &mut warnings)?;
            let (name_line, name_text) = match source.next_data() {
                Some(value) => value,
                None => {
                    return Err(malformed(
                        line_number,
                        "SURFACE keyword is missing the surface name line".to_string(),
                    ))
                }
            };
            let surface_name = name_text.trim().to_string();
            if surface_name.is_empty() {
                return Err(malformed(name_line, "SURFACE name is empty".to_string()));
            }
            if surfaces.iter().any(|s| s.name == surface_name) {
                return Err(malformed(
                    name_line,
                    format!(
                        "duplicate SURFACE name '{surface_name}' - surface \
                         names must be unique so results can name them"
                    ),
                ));
            }
            let (counts_line, counts_text) = match source.next_data() {
                Some(value) => value,
                None => {
                    return Err(malformed(
                        line_number,
                        format!(
                            "SURFACE '{}' keyword is missing its Nchord data line",
                            surface_name
                        ),
                    ))
                }
            };
            let tokens: Vec<&str> = counts_text.split_whitespace().collect();
            if tokens.is_empty() {
                return Err(malformed(
                    counts_line,
                    format!("SURFACE '{}' data line is empty", surface_name),
                ));
            }
            let n_chord_value = match parse_usize_token(tokens[0]) {
                Ok(value) => value,
                Err(detail) => {
                    return Err(malformed(
                        counts_line,
                        format!("SURFACE '{}' Nchord: {}", surface_name, detail),
                    ))
                }
            };
            if n_chord_value < 1 {
                return Err(malformed(
                    counts_line,
                    format!(
                        "SURFACE '{}' Nchord must be at least 1, found {}",
                        surface_name, n_chord_value
                    ),
                ));
            }
            if tokens.len() >= 2 {
                if let Err(detail) = parse_f64_token(tokens[1]) {
                    return Err(malformed(
                        counts_line,
                        format!("SURFACE '{}' Cspace: {}", surface_name, detail),
                    ));
                }
            }
            let mut n_span_value: Option<usize> = None;
            if tokens.len() >= 3 {
                match parse_usize_token(tokens[2]) {
                    Ok(value) => n_span_value = Some(value),
                    Err(detail) => {
                        return Err(malformed(
                            counts_line,
                            format!("SURFACE '{}' Nspan: {}", surface_name, detail),
                        ))
                    }
                }
            }
            if tokens.len() >= 4 {
                if let Err(detail) = parse_f64_token(tokens[3]) {
                    return Err(malformed(
                        counts_line,
                        format!("SURFACE '{}' Sspace: {}", surface_name, detail),
                    ));
                }
            }
            if tokens.len() > 4 {
                return Err(malformed(
                    counts_line,
                    format!(
                        "SURFACE '{}' data line has {} values, expected at \
                         most 4 (Nchord Cspace Nspan Sspace); extra value \
                         '{}' is not silently dropped",
                        surface_name,
                        tokens.len(),
                        tokens[4]
                    ),
                ));
            }
            let has_surface_nspan = n_span_value.is_some();
            current = Current::Surface(Box::new(SurfaceBuilder {
                surface: AvlSurface {
                    name: surface_name,
                    airfoil: None,
                    angle_deg: 0.0,
                    sections: Vec::new(),
                    duplicated: false,
                    max_sweep_m: 0.0,
                    max_dihedral_m: 0.0,
                    n_span: n_span_value,
                    n_chord: Some(n_chord_value),
                    ydupl_m: None,
                    component: None,
                    index: None,
                },
                pending_scale: None,
                pending_translate: None,
                first_airfoil: None,
                has_surface_nspan,
                per_section_nspan: Vec::new(),
                ydupl_line: None,
            }));
            continue;
        }

        if dispatch == "BODY" {
            close_current(&mut current, &mut surfaces, &mut bodies, &mut warnings)?;
            let (name_line, name_text) = match source.next_data() {
                Some(value) => value,
                None => {
                    return Err(malformed(
                        line_number,
                        "BODY keyword is missing the body name line".to_string(),
                    ))
                }
            };
            let body_name = name_text.trim().to_string();
            if body_name.is_empty() {
                return Err(malformed(name_line, "BODY name is empty".to_string()));
            }
            if bodies.iter().any(|b| b.name == body_name) {
                return Err(malformed(
                    name_line,
                    format!("duplicate BODY name '{body_name}'"),
                ));
            }
            let (counts_line, counts_text) = match source.next_data() {
                Some(value) => value,
                None => {
                    return Err(malformed(
                        line_number,
                        format!(
                            "BODY '{}' keyword is missing its Nbody data line",
                            body_name
                        ),
                    ))
                }
            };
            let tokens: Vec<&str> = counts_text.split_whitespace().collect();
            if tokens.is_empty() {
                return Err(malformed(
                    counts_line,
                    format!("BODY '{}' data line is empty", body_name),
                ));
            }
            let n_body_value = match parse_usize_token(tokens[0]) {
                Ok(value) => value,
                Err(detail) => {
                    return Err(malformed(
                        counts_line,
                        format!("BODY '{}' Nbody: {}", body_name, detail),
                    ))
                }
            };
            let mut bspace_value = 0.0;
            if tokens.len() >= 2 {
                match parse_f64_token(tokens[1]) {
                    Ok(value) => bspace_value = value,
                    Err(detail) => {
                        return Err(malformed(
                            counts_line,
                            format!("BODY '{}' Bspace: {}", body_name, detail),
                        ))
                    }
                }
            }
            if tokens.len() > 2 {
                return Err(malformed(
                    counts_line,
                    format!(
                        "BODY '{}' data line has {} values, expected at most \
                         2 (Nbody Bspace); extra value '{}' is not silently \
                         dropped",
                        body_name,
                        tokens.len(),
                        tokens[2]
                    ),
                ));
            }
            current = Current::Body(BodyBuilder {
                body: AvlBody {
                    name: body_name,
                    n_body: n_body_value,
                    bspace: bspace_value,
                    bfile: None,
                    yduplicate_m: None,
                    scale: None,
                    translate_m: None,
                },
            });
            continue;
        }

        match &mut current {
            Current::None => {
                return Err(malformed(
                    line_number,
                    format!("keyword '{}' appears before any SURFACE or BODY", keyword),
                ));
            }
            Current::Body(builder) => match dispatch {
                "YDUPLICATE" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let values = parse_float_list(&data_text, data_line, dispatch, 1)?;
                    if builder.body.yduplicate_m.is_some() {
                        return Err(malformed(
                            line_number,
                            format!("duplicate YDUPLICATE in BODY '{}'", builder.body.name),
                        ));
                    }
                    builder.body.yduplicate_m = Some(values[0]);
                }
                "SCALE" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let values = parse_float_list(&data_text, data_line, dispatch, 3)?;
                    if builder.body.scale.is_some() {
                        return Err(malformed(
                            line_number,
                            format!("duplicate SCALE in BODY '{}'", builder.body.name),
                        ));
                    }
                    builder.body.scale = Some([values[0], values[1], values[2]]);
                }
                "TRANSLATE" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let values = parse_float_list(&data_text, data_line, dispatch, 3)?;
                    if builder.body.translate_m.is_some() {
                        return Err(malformed(
                            line_number,
                            format!("duplicate TRANSLATE in BODY '{}'", builder.body.name),
                        ));
                    }
                    builder.body.translate_m = Some([values[0], values[1], values[2]]);
                }
                "BFILE" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let filename = data_text.trim().to_string();
                    if filename.is_empty() {
                        return Err(malformed(data_line, "BFILE data line is empty".to_string()));
                    }
                    if builder.body.bfile.is_some() {
                        return Err(malformed(
                            line_number,
                            format!("duplicate BFILE in BODY '{}'", builder.body.name),
                        ));
                    }
                    builder.body.bfile = Some(filename);
                }
                _ => {
                    return Err(malformed(
                        line_number,
                        format!("keyword '{}' is not valid inside a BODY", keyword),
                    ));
                }
            },
            Current::Surface(builder) => match dispatch {
                "SECTION" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let tokens: Vec<&str> = data_text.split_whitespace().collect();
                    if tokens.len() < 5 {
                        return Err(malformed(
                            data_line,
                            format!(
                                "SECTION data line has {} values, expected at least 5 \
                                 (Xle Yle Zle Chord Ainc)",
                                tokens.len()
                            ),
                        ));
                    }
                    let mut values: Vec<f64> = Vec::with_capacity(5);
                    for token in &tokens[..5] {
                        match parse_f64_token(token) {
                            Ok(value) => values.push(value),
                            Err(detail) => {
                                return Err(malformed(
                                    data_line,
                                    format!("SECTION data line: {}", detail),
                                ))
                            }
                        }
                    }
                    if values[3] <= 0.0 {
                        return Err(AvlError::NonPositiveChord { line: data_line });
                    }
                    let mut per_section_nspan: Option<usize> = None;
                    if tokens.len() >= 6 {
                        match parse_usize_token(tokens[5]) {
                            Ok(value) => per_section_nspan = Some(value),
                            Err(detail) => {
                                return Err(malformed(
                                    data_line,
                                    format!("SECTION Nspan: {}", detail),
                                ))
                            }
                        }
                    }
                    if tokens.len() >= 7 {
                        if let Err(detail) = parse_f64_token(tokens[6]) {
                            return Err(malformed(
                                data_line,
                                format!("SECTION Sspace: {}", detail),
                            ));
                        }
                    }
                    if tokens.len() > 7 {
                        return Err(malformed(
                            data_line,
                            format!(
                                "SECTION data line on surface '{}' has {} \
                                 values, expected at most 7 (Xle Yle Zle \
                                 Chord Ainc Nspan Sspace); extra value '{}' \
                                 is not silently dropped",
                                builder.surface.name,
                                tokens.len(),
                                tokens[7]
                            ),
                        ));
                    }
                    if let Some(prev) = builder.surface.sections.last() {
                        let dx = values[0] - prev.x_le;
                        let dy = values[1] - prev.y_le;
                        let dz = values[2] - prev.z_le;
                        if (dx * dx + dy * dy + dz * dz).sqrt() < 1.0e-9 {
                            return Err(malformed(
                                data_line,
                                format!(
                                    "duplicate consecutive SECTION on surface \
                                     '{}' at ({}, {}, {}) - a zero-length span \
                                     segment has no lattice panel",
                                    builder.surface.name, values[0], values[1], values[2]
                                ),
                            ));
                        }
                    }
                    builder.surface.sections.push(AvlSection {
                        x_le: values[0],
                        y_le: values[1],
                        z_le: values[2],
                        chord_m: values[3],
                        ainc_deg: values[4],
                        airfoil: None,
                        controls: Vec::new(),
                    });
                    builder.per_section_nspan.push(per_section_nspan);
                }
                "NACA" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let tokens: Vec<&str> = data_text.split_whitespace().collect();
                    let code = if tokens.is_empty() { "" } else { tokens[0] };
                    let valid_code =
                        code.len() == 4 && code.bytes().all(|byte| byte.is_ascii_digit());
                    if !valid_code {
                        return Err(malformed(
                            data_line,
                            format!("NACA code '{}' must be exactly 4 ASCII digits", code),
                        ));
                    }
                    if tokens.len() > 1 {
                        return Err(malformed(
                            data_line,
                            format!(
                                "NACA data line has {} values, expected 1;                                  extra value '{}' is not silently dropped",
                                tokens.len(),
                                tokens[1]
                            ),
                        ));
                    }
                    record_airfoil(builder, format!("NACA {}", code), &mut warnings);
                }
                "AFILE" | "AFIL" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let filename = data_text.trim().to_string();
                    if filename.is_empty() {
                        return Err(malformed(
                            data_line,
                            format!("{} data line is empty", dispatch),
                        ));
                    }
                    record_airfoil(builder, format!("AFILE {}", filename), &mut warnings);
                }
                "AIRFOIL" => {
                    let mut coordinate_count = 0usize;
                    loop {
                        let peeked = source.peek_data();
                        let (coordinate_line, coordinate_text) = match peeked {
                            Some(value) => value,
                            None => break,
                        };
                        let _ = coordinate_line;
                        let tokens: Vec<&str> = coordinate_text.split_whitespace().collect();
                        if tokens.len() != 2 {
                            break;
                        }
                        if parse_f64_token(tokens[0]).is_err()
                            || parse_f64_token(tokens[1]).is_err()
                        {
                            break;
                        }
                        let _consumed = source.next_data();
                        coordinate_count += 1;
                    }
                    source.clear_pending();
                    if coordinate_count == 0 {
                        return Err(malformed(
                            line_number,
                            format!(
                                "AIRFOIL on surface '{}' has no coordinate                                  lines (expected x y pairs)",
                                builder.surface.name
                            ),
                        ));
                    }
                    warnings.push(format!(
                        "AIRFOIL inline coordinates ({coordinate_count} points)                          on surface '{}' are counted but not used - the VLM                          is a flat-plate lattice",
                        builder.surface.name
                    ));
                    record_airfoil(builder, "AIRFOIL inline".to_string(), &mut warnings);
                }
                "CLAF" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let values = parse_float_list(&data_text, data_line, dispatch, 1)?;
                    warnings.push(format!(
                        "CLAF {} lift-slope scaling on surface '{}' is ignored - \
                         Blackbird VLM uses the thin-airfoil slope 2*pi",
                        values[0], builder.surface.name
                    ));
                }
                "CDCL" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let _values = parse_float_list(&data_text, data_line, dispatch, 6)?;
                    warnings.push(format!(
                        "CDCL profile-drag polar on surface '{}' is ignored - \
                         Blackbird VLM reports induced drag only",
                        builder.surface.name
                    ));
                }
                "CONTROL" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let tokens: Vec<&str> = data_text.split_whitespace().collect();
                    if tokens.len() != 7 {
                        let surface_name = builder.surface.name.clone();
                        return Err(malformed(
                            data_line,
                            format!(
                                "CONTROL data line on surface '{}' has {} tokens, \
                                 expected 7 (name gain Xhinge hx hy hz SgnDup)",
                                surface_name,
                                tokens.len()
                            ),
                        ));
                    }
                    // CONTROL data line: name gain Xhinge hx hy hz SgnDup.
                    // Store every value so emit can write them back verbatim;
                    // fabricating hinge geometry on emit would corrupt the
                    // round-trip.
                    let mut numbers = [0.0f64; 6];
                    for (index, token) in tokens[1..].iter().enumerate() {
                        numbers[index] = match parse_f64_token(token) {
                            Ok(value) => value,
                            Err(detail) => {
                                let surface_name = builder.surface.name.clone();
                                return Err(malformed(
                                    data_line,
                                    format!(
                                        "CONTROL data line on surface '{}': {}",
                                        surface_name, detail
                                    ),
                                ));
                            }
                        };
                    }
                    if builder.surface.sections.is_empty() {
                        let surface_name = builder.surface.name.clone();
                        return Err(malformed(
                            line_number,
                            format!(
                                "CONTROL on surface '{}' appears before any SECTION",
                                surface_name
                            ),
                        ));
                    }
                    let control = AvlControl {
                        name: tokens[0].to_string(),
                        gain: numbers[0],
                        x_hinge: numbers[1],
                        hinge: [numbers[2], numbers[3], numbers[4]],
                        sign_dup: numbers[5],
                    };
                    if !(0.0..=1.0).contains(&control.x_hinge) {
                        return Err(malformed(
                            data_line,
                            format!(
                                "CONTROL '{}' on surface '{}' has Xhinge {} \
                                 outside 0..=1 (hinge chord fraction)",
                                control.name, builder.surface.name, control.x_hinge
                            ),
                        ));
                    }
                    let hinge_len = (control.hinge[0].powi(2)
                        + control.hinge[1].powi(2)
                        + control.hinge[2].powi(2))
                    .sqrt();
                    if hinge_len <= 0.0 {
                        return Err(malformed(
                            data_line,
                            format!(
                                "CONTROL '{}' on surface '{}' has a zero \
                                 hinge vector (hx hy hz)",
                                control.name, builder.surface.name
                            ),
                        ));
                    }
                    if control.sign_dup != 1.0 && control.sign_dup != -1.0 {
                        return Err(malformed(
                            data_line,
                            format!(
                                "CONTROL '{}' on surface '{}' has SgnDup {} \
                                 - AVL defines +1 (same sign on the mirror) \
                                 or -1 (reversed on the mirror)",
                                control.name, builder.surface.name, control.sign_dup
                            ),
                        ));
                    }
                    if let Some(section) = builder.surface.sections.last_mut() {
                        if section.controls.iter().any(|c| c.name == control.name) {
                            return Err(malformed(
                                data_line,
                                format!(
                                    "duplicate CONTROL '{}' on one SECTION of \
                                     surface '{}'",
                                    control.name, builder.surface.name
                                ),
                            ));
                        }
                        section.controls.push(control);
                    }
                }
                "DESIGN" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    warnings.push(format!(
                        "DESIGN '{}' on surface '{}' (line {data_line}) is \
                         recorded in this warning only - design-variable \
                         linkage is not modelled",
                        data_text.trim(),
                        builder.surface.name
                    ));
                }
                "COMPONENT" | "INDEX" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let tokens: Vec<&str> = data_text.split_whitespace().collect();
                    if tokens.len() != 1 {
                        return Err(malformed(
                            data_line,
                            format!(
                                "{} data line must contain exactly one \
                                 integer, found {} value(s)",
                                dispatch,
                                tokens.len()
                            ),
                        ));
                    }
                    let value = match parse_int_token(tokens[0]) {
                        Ok(value) => value,
                        Err(detail) => {
                            return Err(malformed(
                                data_line,
                                format!("{} data line: {}", dispatch, detail),
                            ))
                        }
                    };
                    let slot = if dispatch == "COMPONENT" {
                        &mut builder.surface.component
                    } else {
                        &mut builder.surface.index
                    };
                    if slot.is_some() {
                        return Err(malformed(
                            line_number,
                            format!(
                                "duplicate {} in SURFACE '{}'",
                                dispatch, builder.surface.name
                            ),
                        ));
                    }
                    *slot = Some(value);
                }
                "YDUPLICATE" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let values = parse_float_list(&data_text, data_line, dispatch, 1)?;
                    if builder.surface.duplicated {
                        return Err(malformed(
                            line_number,
                            format!("duplicate YDUPLICATE in SURFACE '{}'", builder.surface.name),
                        ));
                    }
                    builder.surface.duplicated = true;
                    builder.surface.ydupl_m = Some(values[0]);
                    builder.ydupl_line = Some(line_number);
                }
                "SCALE" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let values = parse_float_list(&data_text, data_line, dispatch, 3)?;
                    if builder.pending_scale.is_some() {
                        return Err(malformed(
                            line_number,
                            format!(
                                "duplicate SCALE in SURFACE '{}' - one SCALE \
                                 per surface is represented, a second would \
                                 silently replace the first",
                                builder.surface.name
                            ),
                        ));
                    }
                    if values.iter().any(|v| *v <= 0.0) {
                        return Err(malformed(
                            data_line,
                            format!(
                                "SCALE in SURFACE '{}' must be positive on \
                                 every axis, found {} {} {}",
                                builder.surface.name, values[0], values[1], values[2]
                            ),
                        ));
                    }
                    builder.pending_scale = Some([values[0], values[1], values[2]]);
                }
                "TRANSLATE" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let values = parse_float_list(&data_text, data_line, dispatch, 3)?;
                    if builder.pending_translate.is_some() {
                        return Err(malformed(
                            line_number,
                            format!(
                                "duplicate TRANSLATE in SURFACE '{}' - one \
                                 TRANSLATE per surface is represented, a \
                                 second would silently replace the first",
                                builder.surface.name
                            ),
                        ));
                    }
                    builder.pending_translate = Some([values[0], values[1], values[2]]);
                }
                "ANGLE" | "AINC" => {
                    let (data_line, data_text) = require_data(&mut source, line_number, dispatch)?;
                    let values = parse_float_list(&data_text, data_line, dispatch, 1)?;
                    builder.surface.angle_deg += values[0];
                }
                "NOWAKE" => {
                    source.clear_pending();
                    let surface_name = builder.surface.name.clone();
                    warnings.push(format!(
                        "{} on surface '{}' is ignored - \
                         Blackbird VLM always sheds a wake",
                        keyword, surface_name
                    ));
                }
                "NOALBE" => {
                    source.clear_pending();
                    let surface_name = builder.surface.name.clone();
                    warnings.push(format!(
                        "{} on surface '{}' is ignored - \
                         Blackbird VLM has no perturbation-only surfaces",
                        keyword, surface_name
                    ));
                }
                "NOLOAD" => {
                    source.clear_pending();
                    let surface_name = builder.surface.name.clone();
                    warnings.push(format!(
                        "{} on surface '{}' is ignored - \
                         Blackbird VLM always includes every lifting surface in the totals",
                        keyword, surface_name
                    ));
                }
                "BFILE" => {
                    return Err(malformed(
                        line_number,
                        format!("keyword '{}' is not valid inside a SURFACE", keyword),
                    ));
                }
                _ => {
                    return Err(malformed(
                        line_number,
                        format!("keyword '{}' is not valid inside a SURFACE", keyword),
                    ));
                }
            },
        }
    }

    close_current(&mut current, &mut surfaces, &mut bodies, &mut warnings)?;
    if surfaces.is_empty() {
        return Err(AvlError::NoLiftingSurface);
    }

    Ok(AvlFile {
        title,
        mach,
        sref_m2,
        cref_m,
        bref_m,
        symmetry,
        xref_m,
        yref_m,
        zref_m,
        cdp,
        surfaces,
        bodies,
        warnings,
    })
}

/// Map an AVL surface to the straight tapered-wing VLM configuration.
/// Lattice counts above the VLM limits are clamped and reported through
/// `warnings` (the same channel `avl_solve_json` returns), never silently.
pub fn avl_to_vlm_config(
    surface: &AvlSurface,
    alpha_deg: f64,
    mach: f64,
    warnings: &mut Vec<String>,
) -> Result<VlmWingConfig, AvlError> {
    if surface.sections.len() < 2 {
        return Err(AvlError::InvalidMapping {
            detail: format!("surface '{}' has fewer than 2 sections", surface.name),
        });
    }

    let mut effective_ys: Vec<f64> = Vec::with_capacity(surface.sections.len());
    let mut max_effective_y = 0.0f64;
    for section in &surface.sections {
        let effective_y = effective_abs_y(section, surface);
        if effective_y > max_effective_y {
            max_effective_y = effective_y;
        }
        effective_ys.push(effective_y);
    }
    let span_m = 2.0 * max_effective_y;
    if span_m <= 0.0 {
        return Err(AvlError::InvalidMapping {
            detail: format!("surface '{}' has zero span", surface.name),
        });
    }

    let mut sorted: Vec<(f64, &AvlSection)> = Vec::with_capacity(surface.sections.len());
    for (effective_y, section) in effective_ys.iter().copied().zip(surface.sections.iter()) {
        sorted.push((effective_y, section));
    }
    sorted.sort_by(|left, right| {
        left.0
            .partial_cmp(&right.0)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    let (first_y, first_section) = sorted[0];
    let root_chord_m = if first_y <= 1.0e-12 {
        first_section.chord_m
    } else {
        let (second_y, second_section) = sorted[1];
        if second_y == first_y {
            first_section.chord_m
        } else {
            first_section.chord_m
                + (second_section.chord_m - first_section.chord_m) * (0.0 - first_y)
                    / (second_y - first_y)
        }
    };
    if root_chord_m <= 0.0 {
        return Err(AvlError::InvalidMapping {
            detail: format!(
                "surface '{}' has non-positive extrapolated root chord {:.6}",
                surface.name, root_chord_m
            ),
        });
    }

    let tip_chord_m = sorted[sorted.len() - 1].1.chord_m;

    let n_span_raw = surface.n_span.unwrap_or(24);
    let n_span = n_span_raw.min(48);
    if n_span_raw > 48 {
        warnings.push(format!(
            "Nspan {} on surface '{}' exceeds the VLM lattice limit and was clamped to 48",
            n_span_raw, surface.name
        ));
    }
    if n_span < 2 {
        return Err(AvlError::InvalidMapping {
            detail: format!(
                "surface '{}' has Nspan {} which is below the VLM minimum of 2",
                surface.name, n_span_raw
            ),
        });
    }
    let n_chord_raw = surface.n_chord.unwrap_or(4);
    let n_chord = n_chord_raw.min(8);
    if n_chord_raw > 8 {
        warnings.push(format!(
            "Nchord {} on surface '{}' exceeds the VLM lattice limit and was clamped to 8",
            n_chord_raw, surface.name
        ));
    }
    if n_chord < 1 {
        return Err(AvlError::InvalidMapping {
            detail: format!(
                "surface '{}' has Nchord {} which is below the VLM minimum of 1",
                surface.name, n_chord_raw
            ),
        });
    }

    Ok(VlmWingConfig {
        span_m,
        root_chord_m,
        tip_chord_m,
        n_span,
        n_chord,
        alpha_deg,
        mach,
        ground_height_m: None,
    })
}

/// The parsed surface as lattice stations: leading-edge sweep and dihedral
/// included, mirrored when the surface is duplicated.
///
/// `VlmWingConfig` carries one span, root chord and tip chord. That is enough
/// for a straight tapered wing, and not enough for a file whose sections have
/// different leading-edge `x` and `z`: solving such a file as a flat unswept
/// sheet solves a different aircraft. This maps every section to the station the
/// lattice needs, and mirrors the right half about `YDUPLICATE` so the lattice
/// spans the whole wing.
pub fn avl_to_vlm_stations(surface: &AvlSurface) -> Vec<crate::vlm::VlmStation> {
    let mut right: Vec<crate::vlm::VlmStation> = Vec::new();
    for section in &surface.sections {
        let station = crate::vlm::VlmStation {
            y_m: effective_abs_y(section, surface),
            chord_m: section.chord_m,
            x_le_m: section.x_le,
            z_le_m: section.z_le,
            ainc_deg: section.ainc_deg,
        };
        // Two sections at the same station (a duplicate line) are one station;
        // keep the first, which is the order the file listed them in.
        if right
            .last()
            .is_some_and(|prev| (prev.y_m - station.y_m).abs() < 1.0e-9)
        {
            continue;
        }
        right.push(station);
    }
    right.sort_by(|a, b| {
        a.y_m
            .partial_cmp(&b.y_m)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    let starts_at_root = right.first().is_some_and(|s| s.y_m.abs() < 1.0e-9);
    if !surface.duplicated && starts_at_root {
        return right;
    }
    // Mirror the right half onto the left. A station on the centreline is not
    // duplicated, or the list would not be strictly increasing.
    let mut left: Vec<crate::vlm::VlmStation> = right
        .iter()
        .rev()
        .filter(|s| s.y_m.abs() >= 1.0e-9)
        .map(|s| crate::vlm::VlmStation { y_m: -s.y_m, ..*s })
        .collect();
    left.extend(right);
    left
}

/// Emit an AVL file that re-parses to the same surface and body geometry.
pub fn emit_avl(file: &AvlFile) -> String {
    let mut output = String::new();
    output.push_str(&file.title);
    output.push('\n');
    output.push_str(&format!("{:.6}\n", file.mach));
    output.push_str(&format!(
        "{} {} {:.6}\n",
        file.symmetry.0, file.symmetry.1, file.symmetry.2
    ));
    output.push_str(&format!(
        "{:.6} {:.6} {:.6}\n",
        file.sref_m2, file.cref_m, file.bref_m
    ));
    output.push_str(&format!(
        "{:.6} {:.6} {:.6}\n",
        file.xref_m, file.yref_m, file.zref_m
    ));
    if let Some(cdp) = file.cdp {
        output.push_str(&format!("{cdp:.6}\n"));
    }

    for surface in &file.surfaces {
        output.push_str("SURFACE\n");
        output.push_str(&surface.name);
        output.push('\n');
        output.push_str(&format!(
            "{} 0.000000 {} 0.000000\n",
            surface.n_chord.unwrap_or(4),
            surface.n_span.unwrap_or(24)
        ));
        if surface.angle_deg != 0.0 {
            output.push_str("ANGLE\n");
            output.push_str(&format!("{:.6}\n", surface.angle_deg));
        }
        if surface.duplicated {
            output.push_str("YDUPLICATE\n");
            output.push_str(&format!("{:.6}\n", surface.ydupl_m.unwrap_or(0.0)));
        }
        if let Some(component) = surface.component {
            output.push_str(&format!("COMPONENT\n{component}\n"));
        }
        if let Some(index) = surface.index {
            output.push_str(&format!("INDEX\n{index}\n"));
        }
        for (section_index, section) in surface.sections.iter().enumerate() {
            // ANGLE is emitted separately and is re-applied by the parser on
            // re-reading, so subtract it here to avoid applying it twice.
            let emitted_ainc_deg = section.ainc_deg - surface.angle_deg;
            output.push_str(&format!(
                "SECTION\n{:.6} {:.6} {:.6} {:.6} {:.6}\n",
                section.x_le, section.y_le, section.z_le, section.chord_m, emitted_ainc_deg
            ));

            let effective_airfoil = match &section.airfoil {
                Some(airfoil) => Some(airfoil.clone()),
                None if section_index == 0 => surface.airfoil.clone(),
                None => None,
            };
            if let Some(airfoil) = effective_airfoil {
                if let Some(code) = airfoil.strip_prefix("NACA ") {
                    output.push_str("NACA\n");
                    output.push_str(code.trim());
                    output.push('\n');
                } else if let Some(path) = airfoil.strip_prefix("AFILE ") {
                    output.push_str("AFILE\n");
                    output.push_str(path.trim());
                    output.push('\n');
                }
            }

            for control in &section.controls {
                // Stored hinge geometry, emitted verbatim so a
                // parse -> emit -> parse round-trip preserves it.
                output.push_str("CONTROL\n");
                output.push_str(&format!(
                    "{} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6}\n",
                    control.name,
                    control.gain,
                    control.x_hinge,
                    control.hinge[0],
                    control.hinge[1],
                    control.hinge[2],
                    control.sign_dup
                ));
            }
        }
    }

    for body in &file.bodies {
        output.push_str("BODY\n");
        output.push_str(&body.name);
        output.push('\n');
        output.push_str(&format!("{} {:.6}\n", body.n_body, body.bspace));
        if let Some(yduplicate) = body.yduplicate_m {
            output.push_str(&format!("YDUPLICATE\n{yduplicate:.6}\n"));
        }
        if let Some(scale) = body.scale {
            output.push_str(&format!(
                "SCALE\n{:.6} {:.6} {:.6}\n",
                scale[0], scale[1], scale[2]
            ));
        }
        if let Some(translate) = body.translate_m {
            output.push_str(&format!(
                "TRANSLATE\n{:.6} {:.6} {:.6}\n",
                translate[0], translate[1], translate[2]
            ));
        }
        if let Some(bfile) = &body.bfile {
            output.push_str("BFILE\n");
            output.push_str(bfile);
            output.push('\n');
        }
    }

    output
}

/// Thin-airfoil flap effectiveness `tau` for a plain flap hinged at chord
/// fraction `x_hinge`: `tau = 1 - (theta_h - sin(theta_h)) / pi` with
/// `cos(theta_h) = 1 - 2 * x_hinge`, so a flap deflection `delta` changes
/// section lift by `2 * pi * tau * delta` — the same as an equivalent
/// section-incidence increment of `tau * delta`. `tau(0) = 1` (the whole
/// section rotates), `tau(0.75) ~= 0.61`, `tau(1) = 0`.
pub fn control_effectiveness(x_hinge: f64) -> f64 {
    let theta_h = (1.0 - 2.0 * x_hinge).clamp(-1.0, 1.0).acos();
    1.0 - (theta_h - theta_h.sin()) / std::f64::consts::PI
}

/// One control surface as represented in a solve: where it lives, its
/// flap effectiveness, and the equivalent incidence the requested
/// deflection produced on the unmirrored copy.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AvlControlSummary {
    /// Surface carrying the control.
    pub surface: String,
    /// Control name from the CONTROL line.
    pub name: String,
    /// Hinge chord fraction.
    pub x_hinge: f64,
    /// Deflection gain from the CONTROL line.
    pub gain: f64,
    /// Mirror sign from the CONTROL line (+1 same, -1 reversed).
    pub sign_dup: f64,
    /// Thin-airfoil flap effectiveness at `x_hinge`.
    pub effectiveness_tau: f64,
    /// Requested deflection input [deg of the control variable].
    pub deflection_input_deg: f64,
    /// Equivalent section-incidence increment on the unmirrored copy
    /// [deg]: `tau * gain * deflection_input_deg`. The mirrored copy
    /// carries `sign_dup` times this.
    pub equivalent_incidence_deg: f64,
}

/// Measured geometry of one surface after SCALE/TRANSLATE/ANGLE and
/// YDUPLICATE mirroring: the geometry the lattice actually integrates.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AvlSurfaceGeometry {
    /// Surface name.
    pub name: String,
    /// Span [m]: extent along the dominant span axis (y for a wing, z
    /// for a fin), mirrored copy included.
    pub span_m: f64,
    /// Leading-edge y extent [m], mirrored copy included.
    pub y_extent_m: f64,
    /// Leading-edge z extent [m], mirrored copy included.
    pub z_extent_m: f64,
    /// Planform area [m^2]: trapezoidal sum over section segments
    /// (mirrored copy included) of mean chord times segment length, so
    /// sweep/dihedral lengthen the segment as they lengthen the surface.
    pub area_m2: f64,
    /// Area / span [m].
    pub mean_chord_m: f64,
    /// Sections declared in the file for this surface.
    pub declared_sections: usize,
    /// Section segments integrated, mirrored copy included.
    pub segments: usize,
    /// Minimum leading-edge coordinates [x, y, z] over all sections,
    /// mirrored copy included [m].
    pub le_min_m: [f64; 3],
    /// Maximum leading-edge coordinates [x, y, z] [m].
    pub le_max_m: [f64; 3],
}

/// Per-surface result of a multi-surface solve. Coefficients are
/// referenced to the header Sref/Cref/Bref, like the totals, so the
/// per-surface `cl`/`cy`/`cdi`/`cm` sum to the totals.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AvlSurfaceResult {
    /// Surface name.
    pub name: String,
    /// Measured geometry that was integrated.
    pub geometry: AvlSurfaceGeometry,
    /// Lattice panels on this surface.
    pub panel_count: usize,
    /// Lift coefficient contribution (force z, header Sref).
    pub cl: f64,
    /// Sideforce coefficient contribution (force y, header Sref).
    pub cy: f64,
    /// Induced-drag coefficient contribution (Trefftz plane, header Sref).
    pub cdi: f64,
    /// Pitching-moment coefficient contribution about the header
    /// reference point (header Sref/Cref).
    pub cm: f64,
}

/// Result of solving every lifting surface of an AVL file together on
/// one horseshoe lattice, so wing/tail/fin interference is in the
/// numbers. Flat-plate sections (airfoil shape recorded, not used),
/// Prandtl-Glauert `1/sqrt(1-M^2)` scaling of force/moment coefficients,
/// induced drag from the Trefftz plane. No AVL-binary numbers are
/// claimed: this is Blackbird's lattice on AVL geometry.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AvlSolveResult {
    /// Angle of attack solved at [deg].
    pub alpha_deg: f64,
    /// Mach solved at (Prandtl-Glauert scaling; refused above 0.7).
    pub mach: f64,
    /// Header reference area the coefficients use [m^2].
    pub sref_m2: f64,
    /// Header reference chord [m].
    pub cref_m: f64,
    /// Header reference span [m].
    pub bref_m: f64,
    /// Total lift coefficient (header Sref).
    pub cl: f64,
    /// Total sideforce coefficient (header Sref).
    pub cy: f64,
    /// Total induced-drag coefficient (Trefftz plane, header Sref).
    pub cdi: f64,
    /// Pitching-moment coefficient about the header reference point.
    pub cm: f64,
    /// Rolling-moment coefficient about the header reference point
    /// (header Sref/Bref).
    pub c_roll: f64,
    /// Yawing-moment coefficient about the header reference point
    /// (header Sref/Bref).
    pub c_yaw: f64,
    /// Total lattice panels across all surfaces.
    pub panel_count: usize,
    /// Every surface, in file order, with its contribution.
    pub surfaces: Vec<AvlSurfaceResult>,
    /// Every control declared in the file, with the deflection applied.
    pub controls: Vec<AvlControlSummary>,
    /// Solve-time warnings (lattice clamps, hinge-axis model limits).
    pub warnings: Vec<String>,
}

/// One section segment to integrate: consecutive declared sections, or
/// their YDUPLICATE mirror. Segments are kept separate (no phantom
/// segment across a root cutout gap).
struct AvlSegment {
    a: AvlSection,
    b: AvlSection,
    mirrored: bool,
}

fn mirrored_section(section: &AvlSection, ydupl: f64) -> AvlSection {
    AvlSection {
        x_le: section.x_le,
        y_le: 2.0 * ydupl - section.y_le,
        z_le: section.z_le,
        chord_m: section.chord_m,
        ainc_deg: section.ainc_deg,
        airfoil: section.airfoil.clone(),
        controls: section.controls.clone(),
    }
}

/// Declared segments plus, for a YDUPLICATE surface, their mirror copy.
fn surface_segments(surface: &AvlSurface) -> Vec<AvlSegment> {
    let mut segments: Vec<AvlSegment> = surface
        .sections
        .windows(2)
        .map(|pair| AvlSegment {
            a: pair[0].clone(),
            b: pair[1].clone(),
            mirrored: false,
        })
        .collect();
    if surface.duplicated {
        let ydupl = surface.ydupl_m.unwrap_or(0.0);
        for pair in surface.sections.windows(2) {
            segments.push(AvlSegment {
                a: mirrored_section(&pair[0], ydupl),
                b: mirrored_section(&pair[1], ydupl),
                mirrored: true,
            });
        }
    }
    segments
}

fn section_le(section: &AvlSection) -> [f64; 3] {
    [section.x_le, section.y_le, section.z_le]
}

/// Measure one surface's integrated geometry (mirroring included).
pub fn avl_surface_geometry(surface: &AvlSurface) -> Result<AvlSurfaceGeometry, AvlError> {
    if surface.sections.len() < 2 {
        return Err(AvlError::TooFewSections {
            surface: surface.name.clone(),
        });
    }
    let segments = surface_segments(surface);
    let mut le_min = [f64::INFINITY; 3];
    let mut le_max = [f64::NEG_INFINITY; 3];
    let mut area_m2 = 0.0;
    for segment in &segments {
        for section in [&segment.a, &segment.b] {
            let le = section_le(section);
            for axis in 0..3 {
                le_min[axis] = le_min[axis].min(le[axis]);
                le_max[axis] = le_max[axis].max(le[axis]);
            }
        }
        let a = section_le(&segment.a);
        let b = section_le(&segment.b);
        let length = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
        if length < 1.0e-12 {
            return Err(AvlError::InvalidMapping {
                detail: format!(
                    "surface '{}' has a zero-length section segment at ({}, {}, {})",
                    surface.name, a[0], a[1], a[2]
                ),
            });
        }
        area_m2 += 0.5 * (segment.a.chord_m + segment.b.chord_m) * length;
    }
    let y_extent_m = le_max[1] - le_min[1];
    let z_extent_m = le_max[2] - le_min[2];
    let span_m = y_extent_m.max(z_extent_m);
    if span_m <= 0.0 {
        return Err(AvlError::InvalidMapping {
            detail: format!(
                "surface '{}' has zero span (sections share one y and z)",
                surface.name
            ),
        });
    }
    Ok(AvlSurfaceGeometry {
        name: surface.name.clone(),
        span_m,
        y_extent_m,
        z_extent_m,
        area_m2,
        mean_chord_m: area_m2 / span_m,
        declared_sections: surface.sections.len(),
        segments: segments.len(),
        le_min_m: le_min,
        le_max_m: le_max,
    })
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

/// Rotate `v` about unit axis `axis` by `angle_rad` (Rodrigues).
fn rotate_about(v: [f64; 3], axis: [f64; 3], angle_rad: f64) -> [f64; 3] {
    let c = angle_rad.cos();
    let s = angle_rad.sin();
    let kxv = cross(axis, v);
    let kdv = dot(axis, v);
    [
        v[0] * c + kxv[0] * s + axis[0] * kdv * (1.0 - c),
        v[1] * c + kxv[1] * s + axis[1] * kdv * (1.0 - c),
        v[2] * c + kxv[2] * s + axis[2] * kdv * (1.0 - c),
    ]
}

struct AvlPanel {
    surface_idx: usize,
    strip_idx: usize,
    bound_a: [f64; 3],
    bound_b: [f64; 3],
    colloc: [f64; 3],
    normal: [f64; 3],
    strip_width_m: f64,
    strip_le_a: [f64; 3],
    strip_le_b: [f64; 3],
}

/// Solve every lifting surface of `file` together.
///
/// `deflections` maps control names to deflection inputs in degrees of
/// the control variable (actual flap angle is `gain * input`; see
/// [`AvlControl`]). A deflection naming a control the file does not
/// declare, or naming one twice, is refused by name. Controls with no
/// deflection entry sit at zero.
///
/// Section incidence is a right-hand rotation about the oriented span
/// axis (root-to-tip for a wing gives leading-edge-up positive, as in
/// AVL; for a fin it rotates the chord toward +y). Sweep, dihedral,
/// TRANSLATE and SCALE are already in the section coordinates the
/// parser produced, and every panel is placed from those coordinates,
/// so the lattice is the file's geometry, not a tapered-wing summary.
pub fn solve_avl(
    file: &AvlFile,
    alpha_deg: f64,
    mach: f64,
    deflections: &[(String, f64)],
) -> Result<AvlSolveResult, AvlError> {
    if file.surfaces.is_empty() {
        return Err(AvlError::NoLiftingSurface);
    }
    if !alpha_deg.is_finite() || alpha_deg.abs() > 180.0 {
        return Err(AvlError::InvalidMapping {
            detail: format!("alpha_deg {alpha_deg} must be finite within -180..=180"),
        });
    }
    if !mach.is_finite() || mach < 0.0 || mach > crate::vlm::VLM_PG_MACH_LIMIT {
        return Err(AvlError::InvalidMapping {
            detail: format!(
                "mach {mach} is outside 0..={} (Prandtl-Glauert limit of this lattice)",
                crate::vlm::VLM_PG_MACH_LIMIT
            ),
        });
    }
    for (name, value) in [
        ("Sref", file.sref_m2),
        ("Cref", file.cref_m),
        ("Bref", file.bref_m),
    ] {
        if !value.is_finite() || value <= 0.0 {
            return Err(AvlError::InvalidMapping {
                detail: format!("header {name} must be positive, found {value}"),
            });
        }
    }
    // Declared controls, first occurrence per (surface, name).
    let mut control_summaries: Vec<AvlControlSummary> = Vec::new();
    for surface in &file.surfaces {
        for section in &surface.sections {
            for control in &section.controls {
                if control_summaries
                    .iter()
                    .any(|c| c.surface == surface.name && c.name == control.name)
                {
                    continue;
                }
                let input = deflections
                    .iter()
                    .find(|(name, _)| name == &control.name)
                    .map(|(_, value)| *value)
                    .unwrap_or(0.0);
                let tau = control_effectiveness(control.x_hinge);
                control_summaries.push(AvlControlSummary {
                    surface: surface.name.clone(),
                    name: control.name.clone(),
                    x_hinge: control.x_hinge,
                    gain: control.gain,
                    sign_dup: control.sign_dup,
                    effectiveness_tau: tau,
                    deflection_input_deg: input,
                    equivalent_incidence_deg: tau * control.gain * input,
                });
            }
        }
    }
    for (index, (name, value)) in deflections.iter().enumerate() {
        if !value.is_finite() {
            return Err(AvlError::InvalidMapping {
                detail: format!("deflection for control '{name}' is not finite: {value}"),
            });
        }
        if deflections[..index].iter().any(|(other, _)| other == name) {
            return Err(AvlError::InvalidMapping {
                detail: format!("deflection for control '{name}' given twice"),
            });
        }
        if !control_summaries.iter().any(|c| &c.name == name) {
            let declared: Vec<&str> = control_summaries.iter().map(|c| c.name.as_str()).collect();
            return Err(AvlError::InvalidMapping {
                detail: format!(
                    "deflection names control '{name}' which the file does not \
                     declare (declared: {})",
                    if declared.is_empty() {
                        "none".to_string()
                    } else {
                        declared.join(", ")
                    }
                ),
            });
        }
    }

    let mut warnings: Vec<String> = Vec::new();
    let mut panels: Vec<AvlPanel> = Vec::new();
    let mut geometries: Vec<AvlSurfaceGeometry> = Vec::new();
    let mut strip_count = 0usize;
    let mut hinge_warned: Vec<(String, String)> = Vec::new();

    for (surface_idx, surface) in file.surfaces.iter().enumerate() {
        let geometry = avl_surface_geometry(surface)?;
        let vertical = geometry.z_extent_m > geometry.y_extent_m;
        let segments = surface_segments(surface);

        let n_chord_raw = surface.n_chord.unwrap_or(4);
        if n_chord_raw < 1 {
            return Err(AvlError::InvalidMapping {
                detail: format!(
                    "surface '{}' has Nchord {n_chord_raw} below 1",
                    surface.name
                ),
            });
        }
        let n_chord = n_chord_raw.min(8);
        if n_chord_raw > 8 {
            warnings.push(format!(
                "Nchord {n_chord_raw} on surface '{}' exceeds the lattice limit and was clamped to 8",
                surface.name
            ));
        }
        let n_span_raw = surface.n_span.unwrap_or(24);
        if n_span_raw < 1 {
            return Err(AvlError::InvalidMapping {
                detail: format!("surface '{}' has Nspan {n_span_raw} below 1", surface.name),
            });
        }
        let n_span_target = n_span_raw.min(48);
        if n_span_raw > 48 {
            warnings.push(format!(
                "Nspan {n_span_raw} on surface '{}' exceeds the lattice limit and was clamped to 48",
                surface.name
            ));
        }
        // Span panels per segment: proportional to segment length, at
        // least one each, largest-remainder to the target.
        let lengths: Vec<f64> = segments
            .iter()
            .map(|seg| {
                let a = section_le(&seg.a);
                let b = section_le(&seg.b);
                norm([b[0] - a[0], b[1] - a[1], b[2] - a[2]])
            })
            .collect();
        let total_length: f64 = lengths.iter().sum();
        let mut per_segment: Vec<usize> = vec![1; segments.len()];
        if n_span_target > segments.len() {
            let extra = n_span_target - segments.len();
            let mut remainders: Vec<(usize, f64)> = Vec::new();
            let mut assigned = 0usize;
            for (i, length) in lengths.iter().enumerate() {
                let share = extra as f64 * length / total_length;
                let whole = share.floor() as usize;
                per_segment[i] += whole;
                assigned += whole;
                remainders.push((i, share - whole as f64));
            }
            remainders.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));
            for (i, _) in remainders.iter().take(extra - assigned) {
                per_segment[*i] += 1;
            }
        } else if n_span_target < segments.len() {
            warnings.push(format!(
                "Nspan {n_span_target} on surface '{}' is below its {} section \
                 segments; one span panel per segment is used",
                surface.name,
                segments.len()
            ));
        }

        for (segment, &span_panels) in segments.iter().zip(per_segment.iter()) {
            // Orient the segment along +y (wing) or +z (fin) so bound
            // vortices and normals are consistent across the surface,
            // mirrored copy included.
            let (mut sec_a, mut sec_b) = (segment.a.clone(), segment.b.clone());
            let axis_component = if vertical {
                sec_b.z_le - sec_a.z_le
            } else {
                sec_b.y_le - sec_a.y_le
            };
            if axis_component < 0.0 {
                std::mem::swap(&mut sec_a, &mut sec_b);
            }
            let le_a = section_le(&sec_a);
            let le_b = section_le(&sec_b);
            let span_vec = [le_b[0] - le_a[0], le_b[1] - le_a[1], le_b[2] - le_a[2]];
            let span_len = norm(span_vec);
            let span_hat = [
                span_vec[0] / span_len,
                span_vec[1] / span_len,
                span_vec[2] / span_len,
            ];
            let base_normal_raw = cross([1.0, 0.0, 0.0], span_hat);
            let base_normal_len = norm(base_normal_raw);
            if base_normal_len < 1.0e-9 {
                return Err(AvlError::InvalidMapping {
                    detail: format!(
                        "surface '{}' has a section segment parallel to the \
                         freestream (x) axis at ({}, {}, {}) - no lifting panel exists there",
                        surface.name, le_a[0], le_a[1], le_a[2]
                    ),
                });
            }
            let base_normal = [
                base_normal_raw[0] / base_normal_len,
                base_normal_raw[1] / base_normal_len,
                base_normal_raw[2] / base_normal_len,
            ];
            // Controls spanning this segment: declared on either endpoint
            // section of this copy. Equivalent incidence adds to the
            // section incidence; the mirrored copy carries SgnDup.
            let mut control_incidence_deg = 0.0;
            let mut seen_controls: Vec<String> = Vec::new();
            for section in [&sec_a, &sec_b] {
                for control in &section.controls {
                    if seen_controls.contains(&control.name) {
                        continue;
                    }
                    seen_controls.push(control.name.clone());
                    let summary = control_summaries
                        .iter()
                        .find(|c| c.surface == surface.name && c.name == control.name);
                    let input = summary.map(|c| c.deflection_input_deg).unwrap_or(0.0);
                    let tau = control_effectiveness(control.x_hinge);
                    let sign = if segment.mirrored {
                        control.sign_dup
                    } else {
                        1.0
                    };
                    control_incidence_deg += sign * tau * control.gain * input;
                    let hinge_len = norm(control.hinge);
                    if hinge_len > 0.0 {
                        let cos_angle = (dot(control.hinge, span_hat) / hinge_len).abs();
                        let key = (surface.name.clone(), control.name.clone());
                        if cos_angle < 0.866 && !hinge_warned.contains(&key) {
                            hinge_warned.push(key);
                            warnings.push(format!(
                                "CONTROL '{}' on surface '{}' has a hinge axis \
                                 more than 30 deg from the local span direction; \
                                 the equivalent-incidence model uses Xhinge only \
                                 and does not use the hinge vector",
                                control.name, surface.name
                            ));
                        }
                    }
                }
            }

            for j in 0..span_panels {
                let t0 = j as f64 / span_panels as f64;
                let t1 = (j + 1) as f64 / span_panels as f64;
                let tm = 0.5 * (t0 + t1);
                let lerp3 = |t: f64| {
                    [
                        le_a[0] + (le_b[0] - le_a[0]) * t,
                        le_a[1] + (le_b[1] - le_a[1]) * t,
                        le_a[2] + (le_b[2] - le_a[2]) * t,
                    ]
                };
                let chord_at = |t: f64| sec_a.chord_m + (sec_b.chord_m - sec_a.chord_m) * t;
                let ainc_at = |t: f64| sec_a.ainc_deg + (sec_b.ainc_deg - sec_a.ainc_deg) * t;
                let strip_le_a = lerp3(t0);
                let strip_le_b = lerp3(t1);
                let strip_width_m = norm([
                    strip_le_b[0] - strip_le_a[0],
                    strip_le_b[1] - strip_le_a[1],
                    strip_le_b[2] - strip_le_a[2],
                ]);
                let strip_idx = strip_count;
                strip_count += 1;
                for i in 0..n_chord {
                    let bound_frac = (i as f64 + 0.25) / n_chord as f64;
                    let colloc_frac = (i as f64 + 0.75) / n_chord as f64;
                    let chord_dir_at =
                        |t: f64| rotate_about([1.0, 0.0, 0.0], span_hat, ainc_at(t).to_radians());
                    let bound_point = |t: f64| {
                        let le = lerp3(t);
                        let dir = chord_dir_at(t);
                        let d = bound_frac * chord_at(t);
                        [le[0] + dir[0] * d, le[1] + dir[1] * d, le[2] + dir[2] * d]
                    };
                    let le_m = lerp3(tm);
                    let dir_m = chord_dir_at(tm);
                    let d_m = colloc_frac * chord_at(tm);
                    let colloc = [
                        le_m[0] + dir_m[0] * d_m,
                        le_m[1] + dir_m[1] * d_m,
                        le_m[2] + dir_m[2] * d_m,
                    ];
                    let normal = rotate_about(
                        base_normal,
                        span_hat,
                        (ainc_at(tm) + control_incidence_deg).to_radians(),
                    );
                    panels.push(AvlPanel {
                        surface_idx,
                        strip_idx,
                        bound_a: bound_point(t0),
                        bound_b: bound_point(t1),
                        colloc,
                        normal,
                        strip_width_m,
                        strip_le_a,
                        strip_le_b,
                    });
                }
            }
        }
        geometries.push(geometry);
    }

    if panels.len() > blackbird_core::scene::MAX_VLM_PANELS {
        return Err(AvlError::InvalidMapping {
            detail: format!(
                "{} surfaces lattice to {} panels, above the dense-solve budget \
                 MAX_VLM_PANELS = {}; reduce Nspan/Nchord",
                file.surfaces.len(),
                panels.len(),
                blackbird_core::scene::MAX_VLM_PANELS
            ),
        });
    }

    let alpha = alpha_deg.to_radians();
    // Relative wind in body axes (x downstream, z up) at nose-up alpha:
    // it heads downstream and up through the body frame.
    let freestream = [alpha.cos(), 0.0, alpha.sin()];
    let n = panels.len();
    let mut a_mat = nalgebra::DMatrix::<f64>::zeros(n, n);
    let mut rhs = nalgebra::DVector::<f64>::zeros(n);
    for i in 0..n {
        // No-penetration in the kernel's sign convention, matching
        // `vlm::solve_vlm_wing_with_stations`: a flat wing at alpha > 0
        // gets rhs -sin(alpha), a section at incidence ainc gets
        // -sin(alpha + ainc), and positive circulation is positive lift
        // under the Kutta-Joukowski force below.
        rhs[i] = -dot(freestream, panels[i].normal);
        for j in 0..n {
            let v = crate::vlm::horseshoe_velocity(
                panels[i].colloc,
                panels[j].bound_a,
                panels[j].bound_b,
            );
            a_mat[(i, j)] = dot(v, panels[i].normal);
        }
    }
    let gamma = a_mat
        .lu()
        .solve(&rhs)
        .ok_or_else(|| AvlError::InvalidMapping {
            detail: "multi-surface lattice matrix is singular (coincident or \
                 degenerate panels?)"
                .to_string(),
        })?;

    let beta = (1.0 - mach * mach).sqrt();
    let reference = [file.xref_m, file.yref_m, file.zref_m];
    // Per-surface force/moment sums, and per-strip circulation for the
    // Trefftz-plane induced drag.
    let mut force = vec![[0.0f64; 3]; file.surfaces.len()];
    let mut moment = vec![[0.0f64; 3]; file.surfaces.len()];
    let mut strip_gamma = vec![0.0f64; strip_count];
    let mut strip_surface = vec![0usize; strip_count];
    let mut strip_normal = vec![[0.0f64; 3]; strip_count];
    let mut strip_width = vec![0.0f64; strip_count];
    let mut strip_mid_yz = vec![[0.0f64; 2]; strip_count];
    let mut strip_le = vec![([0.0f64; 3], [0.0f64; 3]); strip_count];
    let mut filaments: Vec<(f64, f64, f64)> = Vec::new(); // (y, z, kappa)
    let mut panel_counts = vec![0usize; file.surfaces.len()];
    for (i, panel) in panels.iter().enumerate() {
        let g = gamma[i];
        panel_counts[panel.surface_idx] += 1;
        let bound_vec = [
            panel.bound_b[0] - panel.bound_a[0],
            panel.bound_b[1] - panel.bound_a[1],
            panel.bound_b[2] - panel.bound_a[2],
        ];
        let f = cross(freestream, bound_vec);
        let f = [g * f[0], g * f[1], g * f[2]];
        for axis in 0..3 {
            force[panel.surface_idx][axis] += f[axis];
        }
        let r = [
            panel.colloc[0] - reference[0],
            panel.colloc[1] - reference[1],
            panel.colloc[2] - reference[2],
        ];
        let m = cross(r, f);
        for axis in 0..3 {
            moment[panel.surface_idx][axis] += m[axis];
        }
        if strip_gamma[panel.strip_idx] == 0.0 && strip_width[panel.strip_idx] == 0.0 {
            strip_surface[panel.strip_idx] = panel.surface_idx;
            strip_normal[panel.strip_idx] = panel.normal;
            strip_width[panel.strip_idx] = panel.strip_width_m;
            strip_mid_yz[panel.strip_idx] = [
                0.5 * (panel.strip_le_a[1] + panel.strip_le_b[1]),
                0.5 * (panel.strip_le_a[2] + panel.strip_le_b[2]),
            ];
            strip_le[panel.strip_idx] = (panel.strip_le_a, panel.strip_le_b);
        }
        strip_gamma[panel.strip_idx] += g;
    }
    for strip in 0..strip_count {
        // Trailing filaments at the strip's leading-edge ends: the leg at
        // the bound-vortex head runs downstream (+x, strength +Gamma),
        // the leg at the tail runs upstream (strength -Gamma along +x).
        let (le_a, le_b) = strip_le[strip];
        filaments.push((le_a[1], le_a[2], 0.0));
        filaments.push((le_b[1], le_b[2], 0.0));
        let last = filaments.len();
        filaments[last - 2].2 -= strip_gamma[strip];
        filaments[last - 1].2 += strip_gamma[strip];
    }
    let mut surface_cdi = vec![0.0f64; file.surfaces.len()];
    for strip in 0..strip_count {
        let (y, z) = (strip_mid_yz[strip][0], strip_mid_yz[strip][1]);
        let mut v_trefftz = [0.0f64; 3];
        for &(fy, fz, kappa) in &filaments {
            let dy = y - fy;
            let dz = z - fz;
            let r2 = dy * dy + dz * dz;
            if r2 < 1.0e-18 {
                continue;
            }
            // Infinite line vortex along +x: v = kappa/(2 pi r^2) (x cross r).
            let k = kappa / (2.0 * std::f64::consts::PI * r2);
            v_trefftz[1] += k * (-dz);
            v_trefftz[2] += k * dy;
        }
        let contribution =
            -strip_gamma[strip] * dot(v_trefftz, strip_normal[strip]) * strip_width[strip]
                / file.sref_m2;
        surface_cdi[strip_surface[strip]] += contribution;
    }

    let coeff = |value: f64| 2.0 * value / (file.sref_m2 * beta);
    let mut surfaces_out: Vec<AvlSurfaceResult> = Vec::new();
    let mut total_force = [0.0f64; 3];
    let mut total_moment = [0.0f64; 3];
    for (idx, geometry) in geometries.into_iter().enumerate() {
        for axis in 0..3 {
            total_force[axis] += force[idx][axis];
            total_moment[axis] += moment[idx][axis];
        }
        surfaces_out.push(AvlSurfaceResult {
            name: geometry.name.clone(),
            geometry,
            panel_count: panel_counts[idx],
            cl: coeff(force[idx][2]),
            cy: coeff(force[idx][1]),
            cdi: surface_cdi[idx],
            cm: 2.0 * moment[idx][1] / (file.sref_m2 * file.cref_m * beta),
        });
    }

    Ok(AvlSolveResult {
        alpha_deg,
        mach,
        sref_m2: file.sref_m2,
        cref_m: file.cref_m,
        bref_m: file.bref_m,
        cl: coeff(total_force[2]),
        cy: coeff(total_force[1]),
        cdi: surface_cdi.iter().sum(),
        cm: 2.0 * total_moment[1] / (file.sref_m2 * file.cref_m * beta),
        c_roll: 2.0 * total_moment[0] / (file.sref_m2 * file.bref_m * beta),
        c_yaw: 2.0 * total_moment[2] / (file.sref_m2 * file.bref_m * beta),
        panel_count: n,
        surfaces: surfaces_out,
        controls: control_summaries,
        warnings,
    })
}

/// Solve every lifting surface of a parsed AVL file together and build
/// the JSON object shared by the CLI (`blackbird vlm --avl`) and the MCP
/// `vlm.avl` tool: `{file, surfaces, warnings, solved_surfaces,
/// unsolved_surfaces, vlm, notes}` plus the legacy `solved_surface`
/// (first surface name) key. `vlm` is the [`AvlSolveResult`]: totals
/// referenced to the header Sref/Cref/Bref, per-surface contributions,
/// measured geometry and control summaries. The lattice is flat-plate:
/// section airfoil shapes are recorded for provenance and never used.
pub fn avl_solve_json(
    file: &AvlFile,
    file_label: &str,
    alpha_deg: f64,
    mach: f64,
) -> Result<serde_json::Value, AvlError> {
    avl_solve_json_with_controls(file, file_label, alpha_deg, mach, &[])
}

/// [`avl_solve_json`] with control deflection inputs (degrees of each
/// control variable; see [`solve_avl`]).
pub fn avl_solve_json_with_controls(
    file: &AvlFile,
    file_label: &str,
    alpha_deg: f64,
    mach: f64,
    deflections: &[(String, f64)],
) -> Result<serde_json::Value, AvlError> {
    let result = solve_avl(file, alpha_deg, mach, deflections)?;
    let mut warnings = file.warnings.clone();
    warnings.extend(result.warnings.iter().cloned());
    let solved: Vec<&str> = file.surfaces.iter().map(|s| s.name.as_str()).collect();
    Ok(serde_json::json!({
        "file": file_label,
        "surfaces": file.surfaces,
        "warnings": warnings,
        "solved_surface": solved.first().copied().unwrap_or(""),
        "solved_surfaces": solved,
        "unsolved_surfaces": Vec::<&str>::new(),
        "vlm": result,
        "notes": "All lifting surfaces are solved together on one flat-plate horseshoe lattice (interference included); bodies are parsed, recorded and warned about, not solved. Section airfoil shapes are recorded for provenance and do not affect the solve. Sweep, dihedral, incidence, SCALE and TRANSLATE are in the section coordinates every panel is placed from; YDUPLICATE mirrors its half-surface. Controls enter as a thin-airfoil equivalent incidence tau(Xhinge)*gain*deflection (mirrored copy signed by SgnDup), not as hinged-panel geometry. Coefficients use the header Sref/Cref/Bref and moment reference point, with Prandtl-Glauert scaling; induced drag is Trefftz-plane. No AVL-binary numbers are claimed.",
    }))
}

/// Effective spanwise station for mapping, including YDUPLICATE mirroring.
fn effective_abs_y(section: &AvlSection, surface: &AvlSurface) -> f64 {
    let direct_y = section.y_le.abs();
    if surface.duplicated {
        let ydupl = surface.ydupl_m.unwrap_or(0.0);
        let mirrored_y = (2.0 * ydupl - section.y_le).abs();
        direct_y.max(mirrored_y)
    } else {
        direct_y
    }
}

/// Sequence of cleaned data lines with support for data after a keyword.
#[derive(Debug)]
struct DataSource {
    lines: Vec<(usize, String)>,
    index: usize,
    pending: Option<(usize, String)>,
}

impl DataSource {
    fn next_data(&mut self) -> Option<(usize, String)> {
        if let Some(value) = self.pending.take() {
            return Some(value);
        }
        if self.index < self.lines.len() {
            let value = self.lines[self.index].clone();
            self.index += 1;
            Some(value)
        } else {
            None
        }
    }

    fn peek_data(&self) -> Option<(usize, String)> {
        if let Some(value) = &self.pending {
            return Some(value.clone());
        }
        self.lines.get(self.index).cloned()
    }

    fn clear_pending(&mut self) {
        self.pending = None;
    }
}

/// Surface under construction, with pending transforms and warning state.
#[derive(Debug)]
struct SurfaceBuilder {
    surface: AvlSurface,
    pending_scale: Option<[f64; 3]>,
    pending_translate: Option<[f64; 3]>,
    first_airfoil: Option<String>,
    has_surface_nspan: bool,
    per_section_nspan: Vec<Option<usize>>,
    ydupl_line: Option<usize>,
}

/// Body under construction.
#[derive(Debug)]
struct BodyBuilder {
    body: AvlBody,
}

/// The surface or body currently being parsed.
#[derive(Debug)]
enum Current {
    None,
    Surface(Box<SurfaceBuilder>),
    Body(BodyBuilder),
}

/// Build a MalformedSection error.
fn malformed(line: usize, detail: String) -> AvlError {
    AvlError::MalformedSection { line, detail }
}

/// Parse one floating-point token, accepting Fortran-style `D` exponents.
fn parse_f64_token(token: &str) -> Result<f64, String> {
    let cleaned = token.replace(['D', 'd'], "E");
    let value = cleaned
        .parse::<f64>()
        .map_err(|_| format!("'{}' is not a number", token))?;
    if !value.is_finite() {
        return Err(format!("'{}' is not a finite number", token));
    }
    Ok(value)
}

/// Record an airfoil declaration on the current section (or the surface,
/// before its first section), warning by name when it replaces an earlier
/// declaration instead of silently overwriting it.
fn record_airfoil(builder: &mut SurfaceBuilder, airfoil: String, warnings: &mut Vec<String>) {
    if builder.first_airfoil.is_none() {
        builder.first_airfoil = Some(airfoil.clone());
    }
    match builder.surface.sections.last_mut() {
        Some(section) => {
            if let Some(existing) = &section.airfoil {
                warnings.push(format!(
                    "duplicate airfoil declaration on a SECTION of surface \
                     '{}': '{existing}' replaced by '{airfoil}'",
                    builder.surface.name
                ));
            }
            section.airfoil = Some(airfoil.clone());
        }
        None => {
            if let Some(existing) = &builder.surface.airfoil {
                warnings.push(format!(
                    "duplicate airfoil declaration on surface '{}' before \
                     its first SECTION: '{existing}' replaced by '{airfoil}'",
                    builder.surface.name
                ));
            }
        }
    }
    builder.surface.airfoil = Some(airfoil);
}

/// Parse one unsigned integer token, accepting integral floats like `24.0`.
fn parse_usize_token(token: &str) -> Result<usize, String> {
    if let Ok(value) = token.parse::<usize>() {
        return Ok(value);
    }
    let float_value = parse_f64_token(token)?;
    if float_value >= 0.0 && float_value.fract() == 0.0 && float_value <= usize::MAX as f64 {
        Ok(float_value as usize)
    } else {
        Err(format!("'{}' is not a non-negative integer", token))
    }
}

/// Parse one signed integer token, accepting integral floats.
fn parse_int_token(token: &str) -> Result<i64, String> {
    if let Ok(value) = token.parse::<i64>() {
        return Ok(value);
    }
    let float_value = parse_f64_token(token)?;
    if float_value.fract() == 0.0
        && float_value >= i64::MIN as f64
        && float_value <= i64::MAX as f64
    {
        Ok(float_value as i64)
    } else {
        Err(format!("'{}' is not an integer", token))
    }
}

/// Parse a complete header data line into the expected number of floats.
fn header_floats(
    text: &str,
    line: usize,
    expected: usize,
    what: &str,
) -> Result<Vec<f64>, AvlError> {
    let tokens: Vec<&str> = text.split_whitespace().collect();
    if tokens.len() != expected {
        return Err(AvlError::InvalidHeader {
            line,
            detail: format!(
                "expected {} {} value(s), found {}",
                expected,
                what,
                tokens.len()
            ),
        });
    }
    let mut values = Vec::with_capacity(expected);
    for token in tokens {
        match parse_f64_token(token) {
            Ok(value) => values.push(value),
            Err(detail) => {
                return Err(AvlError::InvalidHeader {
                    line,
                    detail: format!("{}: {}", what, detail),
                })
            }
        }
    }
    Ok(values)
}

/// Parse a data line into exactly the expected number of floats.
fn parse_float_list(
    text: &str,
    line: usize,
    keyword: &str,
    expected: usize,
) -> Result<Vec<f64>, AvlError> {
    let tokens: Vec<&str> = text.split_whitespace().collect();
    if tokens.len() != expected {
        return Err(malformed(
            line,
            format!(
                "{} data line has {} values, expected {}",
                keyword,
                tokens.len(),
                expected
            ),
        ));
    }
    let mut values = Vec::with_capacity(expected);
    for token in tokens {
        match parse_f64_token(token) {
            Ok(value) => values.push(value),
            Err(detail) => {
                return Err(malformed(
                    line,
                    format!("{} data line: {}", keyword, detail),
                ))
            }
        }
    }
    Ok(values)
}

/// Take the next data line, reporting a named keyword if the file has ended.
fn require_data(
    source: &mut DataSource,
    keyword_line: usize,
    keyword: &str,
) -> Result<(usize, String), AvlError> {
    match source.next_data() {
        Some(value) => Ok(value),
        None => Err(malformed(
            keyword_line,
            format!("{} keyword is missing its data line", keyword),
        )),
    }
}

/// Canonicalise a keyword; only its first four characters are significant.
fn canonical_keyword(keyword: &str) -> Option<String> {
    const KNOWN: [&str; 22] = [
        "SURFACE",
        "COMPONENT",
        "INDEX",
        "YDUPLICATE",
        "SCALE",
        "TRANSLATE",
        "ANGLE",
        "AINC",
        "NOWAKE",
        "NOALBE",
        "NOLOAD",
        "CDCL",
        "SECTION",
        "NACA",
        "AIRFOIL",
        "AFILE",
        "AFIL",
        "CLAF",
        "CONTROL",
        "DESIGN",
        "BODY",
        "BFILE",
    ];
    if KNOWN.contains(&keyword) {
        return Some(keyword.to_string());
    }
    let prefix = keyword.get(..4)?;
    match prefix {
        "SURF" => Some("SURFACE".to_string()),
        "COMP" => Some("COMPONENT".to_string()),
        "INDE" => Some("INDEX".to_string()),
        "YDUP" => Some("YDUPLICATE".to_string()),
        "SCAL" => Some("SCALE".to_string()),
        "TRAN" => Some("TRANSLATE".to_string()),
        "ANGL" => Some("ANGLE".to_string()),
        "AINC" => Some("AINC".to_string()),
        "NOWA" => Some("NOWAKE".to_string()),
        "NOAL" => Some("NOALBE".to_string()),
        "NOLO" => Some("NOLOAD".to_string()),
        "CDCL" => Some("CDCL".to_string()),
        "SECT" => Some("SECTION".to_string()),
        "NACA" => Some("NACA".to_string()),
        "AIRF" => Some("AIRFOIL".to_string()),
        "AFIL" => Some("AFILE".to_string()),
        "CLAF" => Some("CLAF".to_string()),
        "CONT" => Some("CONTROL".to_string()),
        "DESI" => Some("DESIGN".to_string()),
        "BODY" => Some("BODY".to_string()),
        "BFIL" => Some("BFILE".to_string()),
        _ => None,
    }
}

/// Close and store the surface or body currently being parsed.
fn close_current(
    current: &mut Current,
    surfaces: &mut Vec<AvlSurface>,
    bodies: &mut Vec<AvlBody>,
    warnings: &mut Vec<String>,
) -> Result<(), AvlError> {
    let taken = std::mem::replace(current, Current::None);
    match taken {
        Current::None => Ok(()),
        Current::Surface(builder) => {
            let surface = finalize_surface(*builder, warnings)?;
            surfaces.push(surface);
            Ok(())
        }
        Current::Body(builder) => {
            let body = finalize_body(builder, warnings);
            bodies.push(body);
            Ok(())
        }
    }
}

/// Finalise a body, recording that bodies are parsed but not solved.
fn finalize_body(builder: BodyBuilder, warnings: &mut Vec<String>) -> AvlBody {
    warnings.push(format!(
        "body '{}' is parsed but not solved - slender-body fuselage \
         modelling is out of scope",
        builder.body.name
    ));
    builder.body
}

/// Apply pending transforms, accumulate Nspan, validate, and warn at surface close.
fn finalize_surface(
    mut builder: SurfaceBuilder,
    warnings: &mut Vec<String>,
) -> Result<AvlSurface, AvlError> {
    if let Some(scale) = builder.pending_scale {
        for section in &mut builder.surface.sections {
            section.x_le *= scale[0];
            section.y_le *= scale[1];
            section.z_le *= scale[2];
            section.chord_m *= scale[0];
        }
    }
    if let Some(translation) = builder.pending_translate {
        for section in &mut builder.surface.sections {
            section.x_le += translation[0];
            section.y_le += translation[1];
            section.z_le += translation[2];
        }
    }

    let angle_deg = builder.surface.angle_deg;
    for section in &mut builder.surface.sections {
        section.ainc_deg += angle_deg;
    }

    if builder.surface.sections.len() < 2 {
        return Err(AvlError::TooFewSections {
            surface: builder.surface.name.clone(),
        });
    }
    if builder.surface.duplicated {
        let ydupl = builder.surface.ydupl_m.unwrap_or(0.0);
        let has_below = builder
            .surface
            .sections
            .iter()
            .any(|sec| sec.y_le < ydupl - 1.0e-9);
        let has_above = builder
            .surface
            .sections
            .iter()
            .any(|sec| sec.y_le > ydupl + 1.0e-9);
        if has_below && has_above {
            return Err(malformed(
                builder.ydupl_line.unwrap_or(0),
                format!(
                    "SURFACE '{}' declares YDUPLICATE {ydupl} but its \
                     sections lie on both sides of the plane - give one \
                     half-surface to mirror, or drop YDUPLICATE",
                    builder.surface.name
                ),
            ));
        }
    }

    if !builder.has_surface_nspan {
        let section_count = builder.surface.sections.len();
        let accumulated: usize = builder
            .per_section_nspan
            .iter()
            .take(section_count - 1)
            .filter_map(|value| *value)
            .sum();
        if accumulated > 0 {
            builder.surface.n_span = Some(accumulated);
        }
    }

    let mut max_sweep_m = 0.0f64;
    let mut max_dihedral_m = 0.0f64;
    for pair in builder.surface.sections.windows(2) {
        // Reported, not warned about: `avl_to_vlm_stations` now places each
        // station's leading edge where the file puts it, so a swept or raised
        // surface is solved as the geometry it is.
        let sweep = (pair[1].x_le - pair[0].x_le).abs();
        let dihedral = (pair[1].z_le - pair[0].z_le).abs();
        if sweep > max_sweep_m {
            max_sweep_m = sweep;
        }
        if dihedral > max_dihedral_m {
            max_dihedral_m = dihedral;
        }
    }
    builder.surface.max_sweep_m = max_sweep_m;
    builder.surface.max_dihedral_m = max_dihedral_m;

    if let Some(airfoil) = builder
        .first_airfoil
        .clone()
        .or_else(|| builder.surface.airfoil.clone())
    {
        warnings.push(format!(
            "airfoil {} on surface '{}' is recorded for provenance - the \
             VLM is a flat-plate lattice and does not use the section shape",
            airfoil, builder.surface.name
        ));
    }

    // Controls are applied by the solver's equivalent-incidence model
    // (see `control_effectiveness`); at zero deflection input they are
    // represented geometry with no force increment, which the solve
    // report states per control rather than as a parse warning.

    Ok(builder.surface)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vlm::solve_vlm_wing;
    use std::path::PathBuf;

    fn reference_text() -> String {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("cases")
            .join("avl_rect_wing")
            .join("rect_wing.avl");
        std::fs::read_to_string(path).unwrap()
    }

    #[test]
    fn rect_wing_parses_and_maps() {
        let text = reference_text();
        let file = parse_avl(&text).unwrap();
        assert_eq!(file.surfaces.len(), 1);
        let surface = &file.surfaces[0];
        assert_eq!(surface.name, "RectWing");
        assert_eq!(surface.sections.len(), 2);
        assert!(surface.duplicated);
        assert_eq!(file.warnings.len(), 1, "warnings: {:?}", file.warnings);
        assert!(
            file.warnings[0].contains("flat-plate"),
            "{}",
            file.warnings[0]
        );

        let config = avl_to_vlm_config(surface, 5.0, 0.0, &mut Vec::new()).unwrap();
        assert!((config.span_m - 6.0).abs() < 1.0e-9);
        assert!((config.root_chord_m - 1.0).abs() < 1.0e-9);
        assert!((config.tip_chord_m - 1.0).abs() < 1.0e-9);
        assert_eq!(config.n_span, 24);
        assert_eq!(config.n_chord, 4);

        let result = solve_vlm_wing(&config).unwrap();
        assert!(result.cl > 0.0);
        let aspect_ratio = result.aspect_ratio;
        let expected_cdi = result.cl * result.cl / (std::f64::consts::PI * aspect_ratio * 0.98);
        assert!(
            ((result.cdi - expected_cdi).abs() / expected_cdi) < 0.05,
            "cdi {} expected {}",
            result.cdi,
            expected_cdi
        );
        let alpha_rad = 5.0f64.to_radians();
        let helmbold_cl = (2.0 * std::f64::consts::PI * aspect_ratio
            / (2.0 + (aspect_ratio * aspect_ratio + 4.0).sqrt()))
            * alpha_rad;
        let relative_difference = (helmbold_cl - result.cl) / helmbold_cl;
        assert!(
            relative_difference > 0.0 && relative_difference < 0.10,
            "helmbold {} cl {} relative difference {}",
            helmbold_cl,
            result.cl,
            relative_difference
        );
    }

    #[test]
    fn round_trip_reparse_matches() {
        let text = reference_text();
        let file = parse_avl(&text).unwrap();
        let emitted = emit_avl(&file);
        let reparsed = parse_avl(&emitted).unwrap();
        assert_eq!(reparsed.surfaces.len(), file.surfaces.len());
        let original = &file.surfaces[0];
        let round_tripped = &reparsed.surfaces[0];
        assert_eq!(round_tripped.name, original.name);
        assert_eq!(round_tripped.sections.len(), original.sections.len());
        for (before, after) in original.sections.iter().zip(round_tripped.sections.iter()) {
            assert!((before.x_le - after.x_le).abs() < 1.0e-9);
            assert!((before.y_le - after.y_le).abs() < 1.0e-9);
            assert!((before.z_le - after.z_le).abs() < 1.0e-9);
            assert!((before.chord_m - after.chord_m).abs() < 1.0e-9);
            assert!((before.ainc_deg - after.ainc_deg).abs() < 1.0e-9);
        }
    }

    #[test]
    fn yduplicate_mirrors_half_wing() {
        let text = r"Test Wing
0.0
0 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
HalfWing
4 0.0
YDUPLICATE
0.0
SECTION
0.0 0.0 0.0 2.0 0.0
SECTION
0.0 2.0 0.0 1.0 0.0
";
        let file = parse_avl(text).unwrap();
        let config = avl_to_vlm_config(&file.surfaces[0], 5.0, 0.0, &mut Vec::new()).unwrap();
        assert!((config.span_m - 4.0).abs() < 1.0e-9);
        assert!((config.root_chord_m - 2.0).abs() < 1.0e-9);
        assert!((config.tip_chord_m - 1.0).abs() < 1.0e-9);
    }

    #[test]
    fn scale_translate_applied() {
        let text = r"Test Wing
0.0
0 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
Wing
4 0.0
SCALE
1.0 2.0 1.0
TRANSLATE
0.5 0.0 0.0
SECTION
0.0 0.0 0.0 1.0 0.0
SECTION
0.0 1.0 0.0 1.0 0.0
";
        let file = parse_avl(text).unwrap();
        let sections = &file.surfaces[0].sections;
        assert!((sections[0].y_le - 0.0).abs() < 1.0e-9);
        assert!((sections[1].y_le - 2.0).abs() < 1.0e-9);
        assert!((sections[0].x_le - 0.5).abs() < 1.0e-9);
        assert!((sections[1].x_le - 0.5).abs() < 1.0e-9);
        assert!((sections[0].chord_m - 1.0).abs() < 1.0e-9);
        assert!((sections[1].chord_m - 1.0).abs() < 1.0e-9);
    }

    #[test]
    fn unknown_keyword_names_keyword_and_line() {
        let text = r"Test Wing
0.0
0 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
Wing
4 0.0 24 0.0
FROBNICATE
";
        let error = parse_avl(text).unwrap_err();
        let message = error.to_string();
        assert!(message.contains("FROBNICATE"), "{}", message);
        assert!(message.contains("line 9"), "{}", message);
    }

    #[test]
    fn malformed_section_fails() {
        let text = r"Test Wing
0.0
0 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
Wing
4 0.0
SECTION
0.0 0.0 0.0
";
        let error = parse_avl(text).unwrap_err();
        assert!(error.to_string().contains("SECTION"), "{}", error);
    }

    #[test]
    fn too_few_sections_fails() {
        let text = r"Test Wing
0.0
0 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
Wing
4 0.0
SECTION
0.0 0.0 0.0 1.0 0.0
";
        match parse_avl(text) {
            Err(AvlError::TooFewSections { surface }) => {
                assert_eq!(surface, "Wing");
            }
            other => panic!("expected TooFewSections, found {:?}", other),
        }
    }

    #[test]
    fn nonpositive_chord_fails() {
        let text = r"Test Wing
0.0
0 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
Wing
4 0.0
SECTION
0.0 0.0 0.0 0.0 0.0
SECTION
0.0 2.0 0.0 1.0 0.0
";
        let error = parse_avl(text).unwrap_err();
        assert!(error.to_string().contains("chord"), "{}", error);
    }

    #[test]
    fn sweep_warns_and_body_warns() {
        let text = r"Test Wing
0.0
0 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
Wing
4 0.0 24 0.0
SECTION
0.0 0.0 0.0 1.0 0.0
SECTION
0.5 2.0 0.0 1.0 0.0
BODY
Fuselage
12 0.5
";
        let file = parse_avl(text).unwrap();
        assert!((file.surfaces[0].max_sweep_m - 0.5).abs() < 1.0e-12);
        // Sweep is no longer a warning: `avl_to_vlm_stations` places each
        // station's leading edge where the file puts it, so the lattice solves
        // the swept planform. A "parsed but not solved" warning here would be a
        // lie, and the section geometry below is the evidence.
        assert!(
            !file
                .warnings
                .iter()
                .any(|warning| warning.contains("sweep")),
            "sweep is solved now; it must not still warn: {:?}",
            file.warnings
        );
        let stations = avl_to_vlm_stations(&file.surfaces[0]);
        assert!(
            stations.iter().any(|s| s.x_le_m.abs() > 0.1),
            "the stations must carry the file's leading-edge sweep: {stations:?}"
        );
        // A body is still parsed and not solved, and still says so.
        assert!(
            file.warnings
                .iter()
                .any(|warning| warning.contains("Fuselage")),
            "{:?}",
            file.warnings
        );
        assert_eq!(file.bodies.len(), 1);
        assert_eq!(file.bodies[0].name, "Fuselage");
    }

    #[test]
    fn control_parsed_and_applied_at_deflection() {
        let text = r"Test Wing
0.0
0 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
Wing
4 0.0
SECTION
0.0 0.0 0.0 1.0 0.0
CONTROL
flaperon 1.0 0.7 0.0 1.0 0.0 1.0
SECTION
0.0 2.0 0.0 1.0 0.0
";
        let file = parse_avl(text).unwrap();
        assert!(file.surfaces[0].sections[0]
            .controls
            .iter()
            .any(|control| control.name == "flaperon"));
        assert!(
            !file
                .warnings
                .iter()
                .any(|warning| warning.contains("not applied")),
            "controls are applied now; no such warning: {:?}",
            file.warnings
        );
        // At alpha 0 the undeflected half-wing lifts ~nothing; flaperon
        // +10 deg (tau(0.7)*10 = 6.6 deg equivalent incidence on the
        // root-to-tip segment) lifts clearly.
        let base = solve_avl(&file, 0.0, 0.0, &[]).unwrap();
        assert!(base.cl.abs() < 1.0e-9, "base cl {}", base.cl);
        let deflected = solve_avl(&file, 0.0, 0.0, &[("flaperon".to_string(), 10.0)]).unwrap();
        assert!(deflected.cl > 0.05, "flaperon +10 cl {}", deflected.cl);
    }

    #[test]
    fn interpolated_root_chord() {
        let full_wing_text = r"Test Wing
0.0
0 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
FullWing
4 0.0
SECTION
0.0 -2.0 0.0 1.0 0.0
SECTION
0.0 2.0 0.0 1.0 0.0
";
        let full_wing = parse_avl(full_wing_text).unwrap();
        let full_config =
            avl_to_vlm_config(&full_wing.surfaces[0], 5.0, 0.0, &mut Vec::new()).unwrap();
        assert!((full_config.root_chord_m - 1.0).abs() < 1.0e-9);
        assert!((full_config.span_m - 4.0).abs() < 1.0e-9);

        let tapered_text = r"Test Wing
0.0
0 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
HalfWing
4 0.0
YDUPLICATE
0.0
SECTION
0.0 1.0 0.0 1.5 0.0
SECTION
0.0 3.0 0.0 0.5 0.0
";
        let tapered = parse_avl(tapered_text).unwrap();
        let tapered_config =
            avl_to_vlm_config(&tapered.surfaces[0], 5.0, 0.0, &mut Vec::new()).unwrap();
        assert!((tapered_config.root_chord_m - 2.0).abs() < 1.0e-9);
        assert!((tapered_config.tip_chord_m - 0.5).abs() < 1.0e-9);
        assert!((tapered_config.span_m - 6.0).abs() < 1.0e-9);
    }

    #[test]
    fn control_round_trip_preserves_hinge_geometry() {
        let text = r"Test Wing
0.0
0 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
Wing
4 0.0
SECTION
0.0 0.0 0.0 1.0 0.0
CONTROL
flaperon 0.8 0.65 0.1 0.9 -0.2 -1.0
SECTION
0.0 2.0 0.0 1.0 0.0
";
        let file = parse_avl(text).unwrap();
        let control = &file.surfaces[0].sections[0].controls[0];
        assert_eq!(control.name, "flaperon");
        assert!((control.gain - 0.8).abs() < 1.0e-9);
        assert!((control.x_hinge - 0.65).abs() < 1.0e-9);
        assert!((control.hinge[0] - 0.1).abs() < 1.0e-9);
        assert!((control.hinge[1] - 0.9).abs() < 1.0e-9);
        assert!((control.hinge[2] + 0.2).abs() < 1.0e-9);
        assert!((control.sign_dup + 1.0).abs() < 1.0e-9);

        let emitted = emit_avl(&file);
        let reparsed = parse_avl(&emitted).unwrap();
        let round_tripped = &reparsed.surfaces[0].sections[0].controls[0];
        assert_eq!(round_tripped.name, control.name);
        assert!((round_tripped.gain - control.gain).abs() < 1.0e-9);
        assert!((round_tripped.x_hinge - control.x_hinge).abs() < 1.0e-9);
        for axis in 0..3 {
            assert!((round_tripped.hinge[axis] - control.hinge[axis]).abs() < 1.0e-9);
        }
        assert!((round_tripped.sign_dup - control.sign_dup).abs() < 1.0e-9);
    }

    #[test]
    fn symmetry_round_trip_preserves_header() {
        let text = r"Test Wing
0.0
1 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
Wing
4 0.0
SECTION
0.0 0.0 0.0 1.0 0.0
SECTION
0.0 2.0 0.0 1.0 0.0
";
        let file = parse_avl(text).unwrap();
        assert_eq!(file.symmetry, (1, 0, 0.0));
        let emitted = emit_avl(&file);
        let reparsed = parse_avl(&emitted).unwrap();
        assert_eq!(reparsed.symmetry, (1, 0, 0.0));
    }

    #[test]
    fn lattice_counts_clamp_with_warning() {
        let text = r"Test Wing
0.0
0 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
Wing
12 0.0 64 0.0
SECTION
0.0 0.0 0.0 1.0 0.0
SECTION
0.0 2.0 0.0 1.0 0.0
";
        let file = parse_avl(text).unwrap();
        let mut warnings = Vec::new();
        let config = avl_to_vlm_config(&file.surfaces[0], 5.0, 0.0, &mut warnings).unwrap();
        assert_eq!(config.n_span, 48);
        assert_eq!(config.n_chord, 8);
        assert!(
            warnings
                .iter()
                .any(|warning| warning.contains("Nspan 64") && warning.contains("48")),
            "{warnings:?}"
        );
        assert!(
            warnings
                .iter()
                .any(|warning| warning.contains("Nchord 12") && warning.contains("8")),
            "{warnings:?}"
        );
    }

    #[test]
    fn naca_airfoil_recorded_flat_plate_note() {
        let text = r"Test Wing
0.0
0 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
Wing
4 0.0
SECTION
0.0 0.0 0.0 1.0 0.0
NACA
2412
SECTION
0.0 2.0 0.0 1.0 0.0
NACA
2412
";
        let file = parse_avl(text).unwrap();
        assert!(
            file.warnings
                .iter()
                .any(|warning| warning.contains("NACA 2412") && warning.contains("flat-plate")),
            "{:?}",
            file.warnings
        );
    }

    /// Wing + tailplane + fin with sweep, dihedral, twist, ANGLE,
    /// SCALE/TRANSLATE, YDUPLICATE and three controls. Geometry numbers
    /// in the gate below are hand-computed from these coordinates.
    fn multi_surface_text() -> &'static str {
        r"Multi surface gate
0.0
0 0 0.0
8.0 1.3 6.0
0.4 0.0 0.0
SURFACE
Wing
4 0.0 24 0.0
YDUPLICATE
0.0
SECTION
0.0 0.0 0.0 1.6 2.0
CONTROL
aileron 1.0 0.75 0.0 1.0 0.0 -1.0
SECTION
0.6 3.0 0.3 1.0 0.0
CONTROL
aileron 1.0 0.75 0.0 1.0 0.0 -1.0
SURFACE
Tailplane
4 0.0 16 0.0
YDUPLICATE
0.0
ANGLE
-2.0
TRANSLATE
4.0 0.0 0.2
SECTION
0.0 0.0 0.0 0.9 0.0
CONTROL
elevator 1.0 0.7 0.0 1.0 0.0 1.0
SECTION
0.3 1.2 0.0 0.6 0.0
CONTROL
elevator 1.0 0.7 0.0 1.0 0.0 1.0
SURFACE
Fin
4 0.0 12 0.0
SCALE
1.0 1.0 2.0
TRANSLATE
3.8 0.0 0.0
SECTION
0.0 0.0 0.1 1.0 0.0
CONTROL
rudder 1.0 0.7 0.0 0.0 1.0 1.0
SECTION
0.3 0.0 0.7 0.7 0.0
CONTROL
rudder 1.0 0.7 0.0 0.0 1.0 1.0
"
    }

    #[test]
    fn multi_surface_geometry_matches_hand_computed_values() {
        let file = parse_avl(multi_surface_text()).unwrap();
        assert_eq!(file.surfaces.len(), 3);
        // ANGLE + TRANSLATE landed on the tail sections; SCALE (z x2)
        // then TRANSLATE landed on the fin sections.
        let tail = &file.surfaces[1];
        assert!((tail.sections[0].x_le - 4.0).abs() < 1.0e-12);
        assert!((tail.sections[0].z_le - 0.2).abs() < 1.0e-12);
        assert!((tail.sections[0].ainc_deg + 2.0).abs() < 1.0e-12);
        let fin = &file.surfaces[2];
        assert!((fin.sections[1].x_le - 4.1).abs() < 1.0e-12);
        assert!((fin.sections[1].z_le - 1.4).abs() < 1.0e-12);

        let wing = avl_surface_geometry(&file.surfaces[0]).unwrap();
        // Segment (0,0,0)->(0.6,3,0.3): length sqrt(0.36+9+0.09)=sqrt(9.45).
        let wing_area = 2.0 * 0.5 * (1.6 + 1.0) * 9.45f64.sqrt();
        assert!((wing.span_m - 6.0).abs() < 1.0e-12, "span {}", wing.span_m);
        assert!((wing.y_extent_m - 6.0).abs() < 1.0e-12);
        // Dihedral height: tip z 0.3 on both mirrored halves.
        assert!((wing.z_extent_m - 0.3).abs() < 1.0e-12);
        assert!(
            (wing.area_m2 - wing_area).abs() < 1.0e-9,
            "{} vs {wing_area}",
            wing.area_m2
        );
        assert_eq!(wing.segments, 2);
        assert!((wing.le_min_m[1] + 3.0).abs() < 1.0e-12);
        assert!((wing.le_max_m[1] - 3.0).abs() < 1.0e-12);
        assert!((wing.le_max_m[0] - 0.6).abs() < 1.0e-12, "sweep in LE x");

        let tail_g = avl_surface_geometry(tail).unwrap();
        // Segment (4,0,0.2)->(4.3,1.2,0.2): length sqrt(0.09+1.44).
        let tail_area = 2.0 * 0.5 * (0.9 + 0.6) * 1.53f64.sqrt();
        assert!((tail_g.span_m - 2.4).abs() < 1.0e-12);
        assert!((tail_g.area_m2 - tail_area).abs() < 1.0e-9);
        assert!((tail_g.le_min_m[0] - 4.0).abs() < 1.0e-12);

        let fin_g = avl_surface_geometry(fin).unwrap();
        // Segment (3.8,0,0.2)->(4.1,0,1.4): length sqrt(0.09+1.44).
        let fin_area = 0.5 * (1.0 + 0.7) * 1.53f64.sqrt();
        assert!(
            (fin_g.span_m - 1.2).abs() < 1.0e-12,
            "fin span is its height"
        );
        assert!((fin_g.y_extent_m).abs() < 1.0e-12);
        assert!((fin_g.z_extent_m - 1.2).abs() < 1.0e-12);
        assert!((fin_g.area_m2 - fin_area).abs() < 1.0e-9);
    }

    #[test]
    fn multi_surface_solve_and_control_deflections() {
        let file = parse_avl(multi_surface_text()).unwrap();
        let base = solve_avl(&file, 5.0, 0.0, &[]).unwrap();
        assert_eq!(base.surfaces.len(), 3);
        assert!(base.cl > 0.2, "total cl {}", base.cl);
        assert!(base.cdi > 0.0, "cdi {}", base.cdi);
        // Symmetric aircraft at zero deflection: no sideforce.
        assert!(base.cy.abs() < 1.0e-6, "cy {}", base.cy);
        // Per-surface contributions sum to the total.
        let cl_sum: f64 = base.surfaces.iter().map(|s| s.cl).sum();
        assert!((cl_sum - base.cl).abs() < 1.0e-12);
        let cdi_sum: f64 = base.surfaces.iter().map(|s| s.cdi).sum();
        assert!((cdi_sum - base.cdi).abs() < 1.0e-12);
        // Tail sits in the wing downwash at -2 deg incidence: it carries
        // far less lift than the wing (the interference is in the solve).
        assert!(
            base.surfaces[1].cl < 0.25 * base.surfaces[0].cl,
            "wing cl {} tail cl {}",
            base.surfaces[0].cl,
            base.surfaces[1].cl
        );
        assert_eq!(base.controls.len(), 3);
        let elevator = base.controls.iter().find(|c| c.name == "elevator").unwrap();
        // tau(0.7): theta=acos(-0.4), tau = 1-(theta-sin theta)/pi.
        let theta = (-0.4f64).acos();
        let tau = 1.0 - (theta - theta.sin()) / std::f64::consts::PI;
        assert!((elevator.effectiveness_tau - tau).abs() < 1.0e-12);
        assert_eq!(elevator.deflection_input_deg, 0.0);

        // Elevator +10 deg (TE down): tail lift and total CL rise by a
        // hand-estimated amount: (S_t/Sref)*a_t*tau*10deg in radians,
        // S_t=1.855, a_t~3.4/rad -> ~0.09 before interference relief.
        let up = solve_avl(&file, 5.0, 0.0, &[("elevator".to_string(), 10.0)]).unwrap();
        let d_cl = up.cl - base.cl;
        assert!((0.04..0.16).contains(&d_cl), "elevator +10 dCL {d_cl}");
        assert!(up.surfaces[1].cl > base.surfaces[1].cl);
        let summary = up.controls.iter().find(|c| c.name == "elevator").unwrap();
        assert!((summary.equivalent_incidence_deg - tau * 10.0).abs() < 1.0e-12);
        // Elevator -10 mirrors it (linear lattice, small sin curvature).
        let down = solve_avl(&file, 5.0, 0.0, &[("elevator".to_string(), -10.0)]).unwrap();
        assert!(down.cl < base.cl, "elevator -10 cl {}", down.cl);
        assert!(
            ((up.cl - base.cl) + (down.cl - base.cl)).abs() < 0.2 * d_cl,
            "antisymmetry: up {} down {}",
            up.cl - base.cl,
            down.cl - base.cl
        );

        // Rudder +10: sideforce toward -y (positive equivalent incidence
        // about the fin's +z span axis), hand estimate ~-0.03; lift
        // barely moves.
        let rudder = solve_avl(&file, 5.0, 0.0, &[("rudder".to_string(), 10.0)]).unwrap();
        assert!(
            (-0.07..-0.01).contains(&rudder.cy),
            "rudder +10 cy {}",
            rudder.cy
        );
        assert!(
            (rudder.cl - base.cl).abs() < 0.01,
            "rudder dCL {}",
            rudder.cl - base.cl
        );
        assert!(rudder.c_yaw.abs() > 0.005, "rudder yaw {}", rudder.c_yaw);

        // Aileron +10 with SgnDup -1: antisymmetric lift, rolling
        // moment with little total CL change.
        let aileron = solve_avl(&file, 5.0, 0.0, &[("aileron".to_string(), 10.0)]).unwrap();
        assert!(
            aileron.c_roll > 0.005,
            "aileron roll {} (right semispan lift up)",
            aileron.c_roll
        );
        assert!(
            (aileron.cl - base.cl).abs() < 0.25 * d_cl,
            "aileron dCL {} vs elevator {d_cl}",
            aileron.cl - base.cl
        );
    }

    #[test]
    fn single_surface_regression_rect_wing() {
        let file = parse_avl(&reference_text()).unwrap();
        let result = solve_avl(&file, 5.0, 0.0, &[]).unwrap();
        assert_eq!(result.surfaces.len(), 1);
        let geometry = &result.surfaces[0].geometry;
        assert!((geometry.span_m - 6.0).abs() < 1.0e-12);
        assert!((geometry.area_m2 - 6.0).abs() < 1.0e-12);
        // Same band the CLI gate pins for this wing (lifting-line ~0.39).
        assert!((0.32..0.44).contains(&result.cl), "cl {}", result.cl);
        // CDi near CL^2/(pi*AR*e), AR=6: ~0.008.
        assert!((0.005..0.012).contains(&result.cdi), "cdi {}", result.cdi);
        assert!(result.cy.abs() < 1.0e-9, "cy {}", result.cy);
        assert!(
            result.cm < 0.0,
            "lift aft of Xref=0 pitches nose-down: {}",
            result.cm
        );
        // JSON path: every surface solved, none left unsolved.
        let json = avl_solve_json(&file, "rect_wing.avl", 5.0, 0.0).unwrap();
        assert_eq!(json["solved_surfaces"][0], "RectWing");
        assert_eq!(json["unsolved_surfaces"].as_array().unwrap().len(), 0);
        assert!((json["vlm"]["cl"].as_f64().unwrap() - result.cl).abs() < 1.0e-12);
    }

    #[test]
    fn full_span_wing_without_yduplicate_solves_both_halves() {
        // Sections given tip-to-tip; the left segment must orient the
        // same way as the right or its lift would cancel.
        let text = r"Full span
0.0
0 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
SURFACE
Wing
4 0.0 24 0.0
SECTION
0.0 -3.0 0.0 1.0 0.0
SECTION
0.0 0.0 0.0 1.0 0.0
SECTION
0.0 3.0 0.0 1.0 0.0
";
        let file = parse_avl(text).unwrap();
        let geometry = avl_surface_geometry(&file.surfaces[0]).unwrap();
        assert!((geometry.span_m - 6.0).abs() < 1.0e-12);
        assert!((geometry.area_m2 - 6.0).abs() < 1.0e-12);
        let result = solve_avl(&file, 5.0, 0.0, &[]).unwrap();
        assert!((0.32..0.44).contains(&result.cl), "cl {}", result.cl);
        assert!(result.c_roll.abs() < 1.0e-9, "roll {}", result.c_roll);
    }

    #[test]
    fn bad_avl_files_are_refused_by_name() {
        let header = "Bad\n0.0\n0 0 0.0\n6.0 1.0 6.0\n0.0 0.0 0.0\n";
        let wing =
            "SURFACE\nWing\n4 0.0\nSECTION\n0.0 0.0 0.0 1.0 0.0\nSECTION\n0.0 2.0 0.0 1.0 0.0\n";
        let cases: Vec<(String, &str)> = vec![
            (format!("{header}{wing}{wing}"), "duplicate SURFACE name 'Wing'"),
            (
                format!("{header}SURFACE\nWing\n4 0.0\nSCALE\n1.0 1.0 1.0\nSCALE\n2.0 1.0 1.0\nSECTION\n0.0 0.0 0.0 1.0 0.0\nSECTION\n0.0 2.0 0.0 1.0 0.0\n"),
                "duplicate SCALE",
            ),
            (
                format!("{header}SURFACE\nWing\n4 0.0\nSECTION\n0.0 0.0 0.0 1.0 0.0\nCONTROL\nflap 1.0 0.7 0.0 1.0 0.0 1.0\nCONTROL\nflap 1.0 0.8 0.0 1.0 0.0 1.0\nSECTION\n0.0 2.0 0.0 1.0 0.0\n"),
                "duplicate CONTROL 'flap'",
            ),
            (
                format!("{header}SURFACE\nWing\n4 0.0\nSECTION\n0.0 0.0 0.0 1.0 0.0\nCONTROL\nflap 1.0 1.2 0.0 1.0 0.0 1.0\nSECTION\n0.0 2.0 0.0 1.0 0.0\n"),
                "Xhinge 1.2",
            ),
            (
                format!("{header}SURFACE\nWing\n4 0.0\nSECTION\n0.0 0.0 0.0 1.0 0.0\nCONTROL\nflap 1.0 0.7 0.0 1.0 0.0 0.0\nSECTION\n0.0 2.0 0.0 1.0 0.0\n"),
                "SgnDup 0",
            ),
            (
                format!("{header}SURFACE\nWing\n4 0.0\nSECTION\n0.0 0.0 0.0 1.0 0.0\nCONTROL\nflap 1.0 0.7 0.0 0.0 0.0 1.0\nSECTION\n0.0 2.0 0.0 1.0 0.0\n"),
                "zero hinge vector",
            ),
            (
                format!("{header}SURFACE\nWing\n4 0.0\nYDUPLICATE\n0.0\nSECTION\n0.0 -2.0 0.0 1.0 0.0\nSECTION\n0.0 2.0 0.0 1.0 0.0\n"),
                "both sides of the plane",
            ),
            (
                format!("{header}SURFACE\nWing\n4 0.0\nSECTION\n0.0 0.0 0.0 1.0 0.0\nSECTION\n0.0 0.0 0.0 1.0 0.0\n"),
                "duplicate consecutive SECTION",
            ),
            (
                format!("{header}SURFACE\nWing\n4 0.0\nSECTION\n0.0 0.0 0.0 1.0 0.0 12 0.0 99\nSECTION\n0.0 2.0 0.0 1.0 0.0\n"),
                "extra value '99'",
            ),
            (
                format!("{header}SURFACE\nWing\n4 0.0\nSECTION\n0.0 NaN 0.0 1.0 0.0\nSECTION\n0.0 2.0 0.0 1.0 0.0\n"),
                "not a finite number",
            ),
            (
                "Bad\n0.0\n0 0 0.0\n-6.0 1.0 6.0\n0.0 0.0 0.0\n".to_string() + wing,
                "Sref must be positive",
            ),
            (
                format!("{header}SURFACE\nWing\n4 0.0\nSCALE\n-1.0 1.0 1.0\nSECTION\n0.0 0.0 0.0 1.0 0.0\nSECTION\n0.0 2.0 0.0 1.0 0.0\n"),
                "SCALE in SURFACE 'Wing' must be positive",
            ),
        ];
        for (text, expected) in cases {
            let error = parse_avl(&text).unwrap_err();
            assert!(
                error.to_string().contains(expected),
                "expected '{expected}' in: {error}"
            );
        }
        // Solve-time refusals name the control / limit.
        let file = parse_avl(multi_surface_text()).unwrap();
        let error = solve_avl(&file, 5.0, 0.0, &[("spoiler".to_string(), 5.0)]).unwrap_err();
        assert!(error.to_string().contains("'spoiler'"), "{error}");
        assert!(error.to_string().contains("elevator"), "{error}");
        let error = solve_avl(
            &file,
            5.0,
            0.0,
            &[("elevator".to_string(), 5.0), ("elevator".to_string(), 6.0)],
        )
        .unwrap_err();
        assert!(error.to_string().contains("given twice"), "{error}");
        let error = solve_avl(&file, 5.0, 0.9, &[]).unwrap_err();
        assert!(error.to_string().contains("mach 0.9"), "{error}");
    }

    #[test]
    fn ignored_constructs_warn_by_name() {
        // DESIGN, header symmetry and CDp are recorded/warned, never
        // silently dropped.
        let text = r"Warned
0.0
1 0 0.0
6.0 1.0 6.0
0.0 0.0 0.0
0.02
SURFACE
Wing
4 0.0
SECTION
0.0 0.0 0.0 1.0 0.0
DESIGN
CL_1 1.0
SECTION
0.0 2.0 0.0 1.0 0.0
";
        let file = parse_avl(text).unwrap();
        assert_eq!(file.cdp, Some(0.02));
        for needle in ["CDp 0.02", "iYsym=1", "DESIGN 'CL_1 1.0'"] {
            assert!(
                file.warnings.iter().any(|w| w.contains(needle)),
                "missing warning '{needle}': {:?}",
                file.warnings
            );
        }
        // Round-trip keeps CDp and the reference point.
        let reparsed = parse_avl(&emit_avl(&file)).unwrap();
        assert_eq!(reparsed.cdp, Some(0.02));
    }
}
