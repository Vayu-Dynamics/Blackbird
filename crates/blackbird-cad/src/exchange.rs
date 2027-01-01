// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Milestone 7: exchange-format capability reports and atomic document
//! persistence/recovery. Additive; existing importers/exporters are unchanged.
//!
//! Exact B-rep formats (STEP) and tessellated formats (STL/OBJ/3MF/GLB) are
//! labelled separately. What a format preserves and what it drops is reported
//! explicitly; nothing is silently downgraded.

use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum ExchangeError {
    #[error("I/O error on '{path}': {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("unknown exchange format '{0}'; supported: step, stl, obj, 3mf, glb, msh2, vtk, vtu")]
    UnknownFormat(String),
    #[error("units must be explicitly stated for exchange; got '{0}'")]
    MissingUnits(String),
    #[error("document '{path}' is corrupt: {reason}")]
    Corrupt { path: String, reason: String },
    #[error("document '{path}' and its backup are both unreadable: {reason}")]
    Unrecoverable { path: String, reason: String },
    #[error("JSON error: {0}")]
    Json(#[from] serde_json::Error),
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ExchangeFormat {
    Step,
    Stl,
    Obj,
    ThreeMf,
    Glb,
    Msh2,
    Vtk,
    Vtu,
}

impl ExchangeFormat {
    pub fn parse(s: &str) -> Result<Self, ExchangeError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "step" | "stp" => Ok(Self::Step),
            "stl" => Ok(Self::Stl),
            "obj" => Ok(Self::Obj),
            "3mf" => Ok(Self::ThreeMf),
            "glb" | "gltf" => Ok(Self::Glb),
            "msh2" | "msh" => Ok(Self::Msh2),
            "vtk" => Ok(Self::Vtk),
            "vtu" => Ok(Self::Vtu),
            other => Err(ExchangeError::UnknownFormat(other.into())),
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Step => "step",
            Self::Stl => "stl",
            Self::Obj => "obj",
            Self::ThreeMf => "3mf",
            Self::Glb => "glb",
            Self::Msh2 => "msh2",
            Self::Vtk => "vtk",
            Self::Vtu => "vtu",
        }
    }

    /// True for exact B-rep geometry; false for tessellated/display formats.
    pub fn exact_geometry(self) -> bool {
        matches!(self, Self::Step)
    }

    pub fn preserves_names(self) -> bool {
        matches!(self, Self::Step | Self::Obj | Self::ThreeMf | Self::Glb)
    }

    pub fn preserves_materials(self) -> bool {
        matches!(self, Self::ThreeMf | Self::Glb)
    }

    pub fn preserves_colors(self) -> bool {
        matches!(self, Self::ThreeMf | Self::Glb | Self::Vtk | Self::Vtu)
    }

    pub fn stores_mesh_identity(self) -> bool {
        matches!(self, Self::Msh2)
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ExchangeDirection {
    Import,
    Export,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FormatSupportRow {
    pub format: ExchangeFormat,
    pub exact_geometry: bool,
    pub preserves_names: bool,
    pub preserves_materials: bool,
    pub preserves_colors: bool,
    pub stores_mesh_identity: bool,
    pub note: String,
}

/// Complete capability matrix. Notes name what is dropped so a caller can see
/// the tessellation/exactness distinction.
pub fn format_support_matrix() -> Vec<FormatSupportRow> {
    [
        ExchangeFormat::Step,
        ExchangeFormat::Stl,
        ExchangeFormat::Obj,
        ExchangeFormat::ThreeMf,
        ExchangeFormat::Glb,
        ExchangeFormat::Msh2,
        ExchangeFormat::Vtk,
        ExchangeFormat::Vtu,
    ]
    .into_iter()
    .map(|format| {
        let note = match format {
            ExchangeFormat::Step => {
                "exact B-rep via external kernel/FreeCAD; native writer is tessellated legacy only"
            }
            ExchangeFormat::Stl => "tessellated triangles only; drops names, colours and materials",
            ExchangeFormat::Obj => {
                "tessellated; keeps object/group names, drops physical materials"
            }
            ExchangeFormat::ThreeMf => "tessellated; preserves names, colours and material groups",
            ExchangeFormat::Glb => "tessellated display mesh; preserves names and PBR appearance",
            ExchangeFormat::Msh2 => {
                "solver mesh; stores physical groups and identity annotations when present"
            }
            ExchangeFormat::Vtk => "legacy result fields; display data, not a CAD solid",
            ExchangeFormat::Vtu => "XML result fields; display data, not a CAD solid",
        };
        FormatSupportRow {
            format,
            exact_geometry: format.exact_geometry(),
            preserves_names: format.preserves_names(),
            preserves_materials: format.preserves_materials(),
            preserves_colors: format.preserves_colors(),
            stores_mesh_identity: format.stores_mesh_identity(),
            note: note.into(),
        }
    })
    .collect()
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ExchangeReport {
    pub format: ExchangeFormat,
    pub direction: ExchangeDirection,
    pub exact_geometry: bool,
    pub source_units: String,
    pub preserved: Vec<String>,
    pub dropped: Vec<String>,
    pub note: String,
}

fn validate_units(units: &str) -> Result<(), ExchangeError> {
    match units.trim().to_ascii_lowercase().as_str() {
        "m" | "mm" | "cm" | "in" | "ft" | "declared-in-file" => Ok(()),
        other => Err(ExchangeError::MissingUnits(format!(
            "'{other}' is not a known explicit unit (m, mm, cm, in, ft, declared-in-file)"
        ))),
    }
}

/// Plans/describes one exchange. Units are required and never guessed.
pub fn plan_exchange(
    format: ExchangeFormat,
    direction: ExchangeDirection,
    units: &str,
) -> Result<ExchangeReport, ExchangeError> {
    validate_units(units)?;
    let mut preserved = Vec::new();
    let mut dropped = Vec::new();
    if format.exact_geometry() {
        preserved.push("exact B-rep geometry".into());
    } else {
        preserved.push("tessellated geometry".into());
    }
    if format.preserves_names() && direction == ExchangeDirection::Export {
        preserved.push("names".into());
    } else if direction == ExchangeDirection::Export {
        dropped.push("names".into());
    }
    if format.preserves_materials() && direction == ExchangeDirection::Export {
        preserved.push("materials".into());
    } else {
        dropped.push("physical materials".into());
    }
    if !format.preserves_colors() {
        dropped.push("colours".into());
    }
    if !format.stores_mesh_identity() {
        dropped.push("mesh face/node identity tags".into());
    }
    let note = if format.exact_geometry() {
        "exact geometry path; never a mesh".into()
    } else {
        "tessellated/result data path; do not present as an exact CAD solid".into()
    };
    Ok(ExchangeReport {
        format,
        direction,
        exact_geometry: format.exact_geometry(),
        source_units: units.to_ascii_lowercase(),
        preserved,
        dropped,
        note,
    })
}

/// Atomically writes bytes to `path` via a unique sibling temp file, `sync_all`,
/// `.bak` backup of any existing file, and atomic `rename` (never leaving the
/// primary missing between backup and replace).
pub fn atomic_write_bytes(path: &Path, bytes: &[u8]) -> Result<(), ExchangeError> {
    blackbird_core::io::atomic_write_bytes_with_backup(path, bytes).map_err(|source| {
        ExchangeError::Io {
            path: path.display().to_string(),
            source,
        }
    })
}

fn temp_path(path: &Path, suffix: &str) -> PathBuf {
    let mut name = path
        .file_name()
        .map(|n| n.to_os_string())
        .unwrap_or_else(|| "document".into());
    name.push(format!(".{suffix}"));
    path.with_file_name(name)
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct LoadRecovery {
    pub path: String,
    pub recovered_from_backup: bool,
    pub note: String,
}

/// Loads validated JSON. A corrupt or missing primary is refused by name
/// unless `allow_backup` is true and a valid `.bak` exists, in which case
/// recovery is reported explicitly (`recovered_from_backup = true`). The
/// missing case matters because `atomic_write_bytes` renames the primary to
/// `.bak` before renaming the synced `.tmp` into place: an interrupted save
/// can leave the last valid document only in `.bak`. Corrupt JSON never
/// silently loads as an empty document, and a backup is never substituted
/// without `allow_backup`.
pub fn load_json_with_recovery<T: for<'de> Deserialize<'de>>(
    path: &Path,
    allow_backup: bool,
) -> Result<(T, LoadRecovery), ExchangeError> {
    let primary = match fs::read_to_string(path) {
        Ok(primary) => primary,
        Err(source) if source.kind() == std::io::ErrorKind::NotFound => {
            return recover_from_backup(path, allow_backup, "file does not exist", "missing");
        }
        Err(source) => {
            return Err(ExchangeError::Io {
                path: path.display().to_string(),
                source,
            });
        }
    };
    match serde_json::from_str::<T>(&primary) {
        Ok(value) => Ok((
            value,
            LoadRecovery {
                path: path.display().to_string(),
                recovered_from_backup: false,
                note: "loaded primary document".into(),
            },
        )),
        Err(primary_err) => {
            recover_from_backup(path, allow_backup, &primary_err.to_string(), "corrupt")
        }
    }
}

/// Shared explicit recovery for a corrupt or missing primary. Without
/// `allow_backup` (or with no `.bak`) the primary failure is reported as
/// `Corrupt`, exactly as a strict load would; a corrupt backup on top of a
/// failed primary is `Unrecoverable`, naming both failures.
fn recover_from_backup<T: for<'de> Deserialize<'de>>(
    path: &Path,
    allow_backup: bool,
    primary_err: &str,
    primary_state: &str,
) -> Result<(T, LoadRecovery), ExchangeError> {
    let bak = temp_path(path, "bak");
    if !allow_backup || !bak.exists() {
        return Err(ExchangeError::Corrupt {
            path: path.display().to_string(),
            reason: if primary_state == "missing" {
                primary_err.to_string()
            } else {
                format!("{primary_err}; no backup recovery requested or available")
            },
        });
    }
    let backup = fs::read_to_string(&bak).map_err(|source| ExchangeError::Io {
        path: bak.display().to_string(),
        source,
    })?;
    let value: T =
        serde_json::from_str(&backup).map_err(|backup_err| ExchangeError::Unrecoverable {
            path: path.display().to_string(),
            reason: format!(
                "primary: {primary_err}; backup '{}': {backup_err}",
                bak.display()
            ),
        })?;
    Ok((
        value,
        LoadRecovery {
            path: path.display().to_string(),
            recovered_from_backup: true,
            note: format!(
                "primary was {primary_state} ({primary_err}); recovered from '{}'",
                bak.display()
            ),
        },
    ))
}

/// Saves JSON atomically, leaving the previous valid file as `.bak`.
pub fn save_json_atomic<T: Serialize>(path: &Path, value: &T) -> Result<(), ExchangeError> {
    let bytes = serde_json::to_vec_pretty(value)?;
    atomic_write_bytes(path, &bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_dir(tag: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("blackbird_exchange_{tag}_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
    struct Doc {
        name: String,
        value: f64,
    }

    #[test]
    fn support_matrix_separates_exact_from_tessellated_and_reports_drops() {
        let matrix = format_support_matrix();
        assert_eq!(matrix.len(), 8);
        assert_eq!(matrix.iter().filter(|r| r.exact_geometry).count(), 1);
        let step = plan_exchange(ExchangeFormat::Step, ExchangeDirection::Export, "m").unwrap();
        assert!(step.exact_geometry);
        assert!(!step.preserved.is_empty());
        let stl = plan_exchange(ExchangeFormat::Stl, ExchangeDirection::Export, "mm").unwrap();
        assert!(!stl.exact_geometry);
        assert!(stl.dropped.iter().any(|d| d == "names"));
        assert!(stl.dropped.iter().any(|d| d == "physical materials"));
        assert!(matches!(
            plan_exchange(ExchangeFormat::Stl, ExchangeDirection::Export, ""),
            Err(ExchangeError::MissingUnits(_))
        ));
        assert!(matches!(
            ExchangeFormat::parse("iges"),
            Err(ExchangeError::UnknownFormat(_))
        ));
    }

    #[test]
    fn atomic_save_keeps_backup_and_recovers_corrupt_primary_explicitly() {
        let dir = temp_dir("recovery");
        let path = dir.join("doc.json");
        let v1 = Doc {
            name: "one".into(),
            value: 1.0,
        };
        let v2 = Doc {
            name: "two".into(),
            value: 2.0,
        };
        save_json_atomic(&path, &v1).unwrap();
        save_json_atomic(&path, &v2).unwrap();
        let (loaded, rec) = load_json_with_recovery::<Doc>(&path, false).unwrap();
        assert_eq!(loaded, v2);
        assert!(!rec.recovered_from_backup);
        // Corrupt primary; backup holds v1.
        fs::write(&path, b"{not json").unwrap();
        assert!(matches!(
            load_json_with_recovery::<Doc>(&path, false),
            Err(ExchangeError::Corrupt { .. })
        ));
        let (loaded, rec) = load_json_with_recovery::<Doc>(&path, true).unwrap();
        assert_eq!(loaded, v1);
        assert!(rec.recovered_from_backup);
        assert!(rec.note.contains("recovered"));
        // Corrupt both -> unrecoverable by name.
        fs::write(dir.join("doc.json.bak"), b"also broken").unwrap();
        assert!(matches!(
            load_json_with_recovery::<Doc>(&path, true),
            Err(ExchangeError::Unrecoverable { .. })
        ));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn missing_primary_recovers_from_backup_only_when_allowed() {
        // `atomic_write_bytes` renames the primary to `.bak` before renaming
        // the synced `.tmp` into place, so an interrupted save can leave no
        // primary at all with the last valid document only in `.bak`.
        // Recovery must reach that backup; without `allow_backup` the
        // missing primary is still refused, never silently substituted.
        let dir = temp_dir("missing_primary");
        let path = dir.join("doc.json");
        let v1 = Doc {
            name: "one".into(),
            value: 1.0,
        };
        let v2 = Doc {
            name: "two".into(),
            value: 2.0,
        };
        save_json_atomic(&path, &v1).unwrap();
        save_json_atomic(&path, &v2).unwrap();
        fs::remove_file(&path).unwrap();
        assert!(matches!(
            load_json_with_recovery::<Doc>(&path, false),
            Err(ExchangeError::Corrupt { .. })
        ));
        let (loaded, rec) = load_json_with_recovery::<Doc>(&path, true).unwrap();
        assert_eq!(loaded, v1);
        assert!(rec.recovered_from_backup);
        assert!(rec.note.contains("missing"), "note: {}", rec.note);
        // Missing primary and corrupt backup -> unrecoverable by name.
        fs::write(dir.join("doc.json.bak"), b"also broken").unwrap();
        assert!(matches!(
            load_json_with_recovery::<Doc>(&path, true),
            Err(ExchangeError::Unrecoverable { .. })
        ));
        let _ = fs::remove_dir_all(&dir);
    }
}
