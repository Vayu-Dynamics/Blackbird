// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! XFoil reference polar tables used as ground truth for validation.
//! Also defines the reference-library manifest and validation.

use std::path::Path;

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Deserialize)]
pub struct XfoilRefPoint {
    pub alpha_deg: f64,
    pub cl: f64,
    pub cd: f64,
}

#[derive(Debug, Clone, Deserialize)]
pub struct XfoilRefTable {
    pub airfoil: String,
    pub reynolds: f64,
    pub points: Vec<XfoilRefPoint>,
}

/// Duplicate-key refusal for a reference data file, if any. Call
/// only after a successful parse: serde keeps only the last
/// occurrence of a duplicated key, so the earlier value would be
/// silently dropped and checks below would judge only the survivor.
fn duplicate_key_error(contents: &str, path: &Path) -> Option<String> {
    blackbird_ext_abi::manifest::duplicate_json_key(contents).map(|(key, line, column)| {
        format!(
            "duplicate JSON key `{key}` at line {line}, column {column} in {}",
            path.display()
        )
    })
}

/// Read and parse an XFoil reference table from `path`. On failure the
/// returned error string names the path.
pub fn load_xfoil_ref(path: &Path) -> Result<XfoilRefTable, String> {
    let contents = std::fs::read_to_string(path)
        .map_err(|e| format!("failed to read {}: {}", path.display(), e))?;
    let table: XfoilRefTable = serde_json::from_str(&contents)
        .map_err(|e| format!("failed to parse {}: {}", path.display(), e))?;
    if let Some(err) = duplicate_key_error(&contents, path) {
        return Err(err);
    }
    Ok(table)
}

/// The reference point at exactly `alpha_deg` (within 0.01 deg), else None.
/// No nearest-point fallback: the caller decides about that.
pub fn xfoil_point_at_alpha(table: &XfoilRefTable, alpha_deg: f64) -> Option<&XfoilRefPoint> {
    table
        .points
        .iter()
        .find(|point| (point.alpha_deg - alpha_deg).abs() <= 0.01)
}

/// Kind of reference data an entry points at.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReferenceKind {
    /// An XFoil polar table.
    XfoilPolar,
    /// A lifting-line reference file.
    LiftingLine,
    /// Published AVL output numbers for one wing case (alpha, CL, CDi, e).
    AvlOutput,
}

fn default_unknown() -> String {
    "unknown".to_string()
}

/// One entry in the reference-library manifest.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ReferenceEntry {
    pub id: String,
    pub kind: ReferenceKind,
    pub path: String,
    #[serde(default)]
    pub source: String,
    #[serde(default)]
    pub source_url: Option<String>,
    #[serde(default = "default_unknown")]
    pub source_version: String,
    #[serde(default = "default_unknown")]
    pub retrieved: String,
    #[serde(default)]
    pub notes: String,
}

/// The reference-library manifest (`cases/reference/manifest.json`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ReferenceManifest {
    pub entries: Vec<ReferenceEntry>,
}

/// Read and parse the reference manifest under `project_root`. On failure
/// the returned error string names the path.
pub fn load_reference_manifest(project_root: &Path) -> Result<ReferenceManifest, String> {
    let path = project_root.join("cases/reference/manifest.json");
    let contents = std::fs::read_to_string(&path)
        .map_err(|e| format!("failed to read {}: {}", path.display(), e))?;
    let manifest: ReferenceManifest = serde_json::from_str(&contents)
        .map_err(|e| format!("failed to parse {}: {}", path.display(), e))?;
    if let Some(err) = duplicate_key_error(&contents, &path) {
        return Err(err);
    }
    Ok(manifest)
}

/// Validation result for a single manifest entry.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ReferenceEntryReport {
    pub id: String,
    pub ok: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
    pub provenance_complete: bool,
}

/// Validation result for the whole reference library.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ReferenceLibraryReport {
    pub entries_checked: usize,
    pub entries_ok: usize,
    pub all_ok: bool,
    pub entries: Vec<ReferenceEntryReport>,
}

/// Validate every entry in the reference library under `project_root`.
///
/// Returns `Err` only when the manifest itself cannot be loaded;
/// per-entry problems are reported in the returned report.
pub fn validate_reference_library(project_root: &Path) -> Result<ReferenceLibraryReport, String> {
    let manifest = load_reference_manifest(project_root)?;
    let mut reports = Vec::new();

    for entry in &manifest.entries {
        let provenance_complete =
            !(entry.source.trim().is_empty() || entry.source_version == "unknown");
        let path = project_root.join(&entry.path);
        let mut error: Option<String> = None;

        let contents = match std::fs::read_to_string(&path) {
            Ok(contents) => Some(contents),
            Err(e) => {
                error = Some(format!(
                    "entry {}: failed to read {}: {}",
                    entry.id,
                    path.display(),
                    e
                ));
                None
            }
        };

        if let Some(contents) = contents {
            match serde_json::from_str::<serde_json::Value>(&contents) {
                Ok(value) => {
                    if let Some(err) = duplicate_key_error(&contents, &path) {
                        error = Some(format!("entry {}: {}", entry.id, err));
                    } else {
                        match entry.kind {
                            ReferenceKind::XfoilPolar => match load_xfoil_ref(&path) {
                                Ok(table) => {
                                    if table.points.is_empty() {
                                        error = Some(format!(
                                            "entry {}: xfoil table at {} has no points",
                                            entry.id,
                                            path.display()
                                        ));
                                    }
                                }
                                Err(e) => {
                                    error = Some(format!("entry {}: {}", entry.id, e));
                                }
                            },
                            ReferenceKind::LiftingLine => {
                                for field in ["cl_helmbold", "cdi_lifting_line_at_cl_helmbold"] {
                                    let valid = value
                                        .get(field)
                                        .map(|v| v.as_f64().map(|v| v.is_finite()).unwrap_or(false))
                                        .unwrap_or(false);
                                    if !valid {
                                        error = Some(format!(
                                            "entry {}: missing or non-finite field {} in {}",
                                            entry.id,
                                            field,
                                            path.display()
                                        ));
                                        break;
                                    }
                                }
                            }
                            ReferenceKind::AvlOutput => {
                                // Published AVL output numbers: every field finite, and the
                                // Trefftz identity CL^2 / (pi * A * e) must reproduce the
                                // recorded CDi,ff within 1% — a tampered CL, CDi or e fails
                                // here even when each value on its own looks plausible.
                                let finite = |field: &str| {
                                    value
                                        .get(field)
                                        .and_then(|v| v.as_f64())
                                        .map(|v| v.is_finite())
                                        .unwrap_or(false)
                                };
                                let mut bad: Option<&str> = None;
                                for field in
                                    ["aspect_ratio", "alpha_deg", "cl", "cdi_ff", "oswald_e"]
                                {
                                    if !finite(field) {
                                        bad = Some(field);
                                        break;
                                    }
                                }
                                if let Some(field) = bad {
                                    error = Some(format!(
                                        "entry {}: missing or non-finite field {} in {}",
                                        entry.id,
                                        field,
                                        path.display()
                                    ));
                                } else {
                                    let aspect =
                                        value["aspect_ratio"].as_f64().expect("finite checked");
                                    let cl = value["cl"].as_f64().expect("finite checked");
                                    let cdi_ff = value["cdi_ff"].as_f64().expect("finite checked");
                                    let e = value["oswald_e"].as_f64().expect("finite checked");
                                    let computed = cl * cl / (std::f64::consts::PI * aspect * e);
                                    let rel = (computed - cdi_ff).abs() / cdi_ff.abs();
                                    if !(cdi_ff > 0.0 && e > 0.0 && rel <= 0.01) {
                                        error = Some(format!(
                                    "entry {}: Trefftz inconsistency in {}: CL^2/(pi*A*e) = {:.6} vs recorded cdi_ff {:.6} (rel {:.4})",
                                    entry.id,
                                    path.display(),
                                    computed,
                                    cdi_ff,
                                    rel
                                ));
                                    }
                                }
                            }
                        }
                    }
                }
                Err(e) => {
                    error = Some(format!(
                        "entry {}: failed to parse {}: {}",
                        entry.id,
                        path.display(),
                        e
                    ));
                }
            }
        }

        let ok = error.is_none();
        reports.push(ReferenceEntryReport {
            id: entry.id.clone(),
            ok,
            error,
            provenance_complete,
        });
    }

    let entries_checked = reports.len();
    let entries_ok = reports.iter().filter(|report| report.ok).count();
    let all_ok = entries_ok == entries_checked;

    Ok(ReferenceLibraryReport {
        entries_checked,
        entries_ok,
        all_ok,
        entries: reports,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    #[test]
    fn loads_naca0012_table() {
        let path =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../cases/naca0012_re1e6/xfoil_ref.json");
        let table = load_xfoil_ref(&path).expect("failed to load NACA 0012 XFoil reference table");
        assert_eq!(table.airfoil, "NACA 0012");
        assert_eq!(table.reynolds, 1_000_000.0);
        assert_eq!(table.points.len(), 5);
    }

    #[test]
    fn point_at_alpha_matches_and_misses() {
        let path =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../cases/naca0012_re1e6/xfoil_ref.json");
        let table = load_xfoil_ref(&path).expect("failed to load NACA 0012 XFoil reference table");

        let point = xfoil_point_at_alpha(&table, 4.0).expect("expected a point at 4.0 deg");
        assert!((point.cl - 0.45).abs() < 0.05);

        assert!(xfoil_point_at_alpha(&table, 4.005).is_some());
        assert!(xfoil_point_at_alpha(&table, 3.0).is_none());
        assert!(xfoil_point_at_alpha(&table, 99.0).is_none());
    }

    #[test]
    fn missing_file_error_names_path() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../cases/naca0012_re1e6/does_not_exist.json");
        let err = load_xfoil_ref(&path).expect_err("expected loading a missing file to fail");
        assert!(err.contains(&path.display().to_string()));
    }

    fn repo_root() -> std::path::PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
    }

    #[test]
    fn manifest_loads_four_entries() {
        let manifest =
            load_reference_manifest(&repo_root()).expect("failed to load reference manifest");
        assert_eq!(manifest.entries.len(), 4);

        assert_eq!(manifest.entries[0].id, "xfoil-naca0012-re1e6");
        assert_eq!(manifest.entries[0].kind, ReferenceKind::XfoilPolar);
        assert_eq!(
            manifest.entries[0].path,
            "cases/naca0012_re1e6/xfoil_ref.json"
        );

        assert_eq!(manifest.entries[1].id, "xfoil-naca2412-re1e6");
        assert_eq!(manifest.entries[1].kind, ReferenceKind::XfoilPolar);
        assert_eq!(
            manifest.entries[1].path,
            "cases/naca2412_re1e6/xfoil_ref.json"
        );

        assert_eq!(manifest.entries[2].id, "avl-rect-wing-lifting-line");
        assert_eq!(manifest.entries[2].kind, ReferenceKind::LiftingLine);
        assert_eq!(manifest.entries[2].path, "cases/avl_rect_wing/avl_ref.json");

        assert_eq!(manifest.entries[3].id, "avl-budziak-rect-wing-a10");
        assert_eq!(manifest.entries[3].kind, ReferenceKind::AvlOutput);
        assert_eq!(
            manifest.entries[3].path,
            "cases/avl_rect_wing/budziak_rect_wing_a10.json"
        );
    }

    #[test]
    fn missing_manifest_error_names_path() {
        let dir =
            std::env::temp_dir().join(format!("blackbird-missing-manifest-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("failed to create temp dir");

        let err = load_reference_manifest(&dir).expect_err("expected missing manifest to fail");
        assert!(err.contains("cases/reference/manifest.json"));

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn entry_missing_id_is_parse_error() {
        let value = serde_json::json!({
            "entries": [
                {
                    "kind": "xfoil_polar",
                    "path": "cases/naca0012_re1e6/xfoil_ref.json"
                }
            ]
        });
        let text = serde_json::to_string(&value).expect("failed to serialize manifest value");
        assert!(serde_json::from_str::<ReferenceManifest>(&text).is_err());
    }

    #[test]
    fn validate_library_on_real_repo() {
        let report =
            validate_reference_library(&repo_root()).expect("expected reference library report");
        assert_eq!(report.entries_checked, 4);
        assert_eq!(report.entries_ok, 4);
        assert!(report.all_ok);

        let entry_budziak = report
            .entries
            .iter()
            .find(|entry| entry.id == "avl-budziak-rect-wing-a10")
            .expect("expected Budziak report entry");
        assert!(entry_budziak.ok);
        assert!(entry_budziak.provenance_complete);

        let manifest =
            load_reference_manifest(&repo_root()).expect("failed to load reference manifest");
        let manifest_budziak = manifest
            .entries
            .iter()
            .find(|entry| entry.id == "avl-budziak-rect-wing-a10")
            .expect("expected Budziak manifest entry");
        assert!(manifest_budziak.source.contains("Table 3.1"));

        let entry_2412 = report
            .entries
            .iter()
            .find(|entry| entry.id == "xfoil-naca2412-re1e6")
            .expect("expected NACA 2412 report entry");
        assert!(entry_2412.provenance_complete);

        let manifest_2412 = manifest
            .entries
            .iter()
            .find(|entry| entry.id == "xfoil-naca2412-re1e6")
            .expect("expected NACA 2412 manifest entry");
        assert!(manifest_2412.notes.contains("KNOWN DISCREPANCY"));
        assert!(manifest_2412.notes.contains("0.00945"));

        let entry_0012 = report
            .entries
            .iter()
            .find(|entry| entry.id == "xfoil-naca0012-re1e6")
            .expect("expected NACA 0012 report entry");
        assert!(!entry_0012.provenance_complete);
    }

    #[test]
    fn validate_library_tampered_entry_names_id_and_path() {
        let temp_root =
            std::env::temp_dir().join(format!("blackbird-tampered-library-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&temp_root);
        let manifest_dir = temp_root.join("cases/reference");
        std::fs::create_dir_all(&manifest_dir).expect("failed to create temp manifest dir");

        let value = serde_json::json!({
            "entries": [
                {
                    "id": "tampered-entry",
                    "kind": "xfoil_polar",
                    "path": "cases/does_not_exist.json"
                }
            ]
        });
        let text = serde_json::to_string_pretty(&value).expect("failed to serialize manifest");
        std::fs::write(manifest_dir.join("manifest.json"), text)
            .expect("failed to write temp manifest");

        let report = validate_reference_library(&temp_root).expect("expected a validation report");
        assert_eq!(report.entries_checked, 1);
        assert_eq!(report.entries_ok, 0);
        assert!(!report.all_ok);
        assert_eq!(report.entries.len(), 1);
        assert!(!report.entries[0].ok);
        let error = report.entries[0]
            .error
            .as_deref()
            .expect("expected an error for the tampered entry");
        assert!(error.contains("tampered-entry"));
        assert!(error.contains("cases/does_not_exist.json"));

        let _ = std::fs::remove_dir_all(&temp_root);
    }

    #[test]
    fn avl_output_tampered_cdi_fails_trefftz_consistency() {
        // Same numbers as the real Budziak entry, but cdi_ff bumped from
        // 0.00747 to 0.00900: every field is finite, so only the Trefftz
        // identity CL^2/(pi*A*e) can catch it.
        let temp_root = std::env::temp_dir().join(format!(
            "blackbird-tampered-avl-output-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&temp_root);
        let case_dir = temp_root.join("cases/avl_rect_wing");
        let manifest_dir = temp_root.join("cases/reference");
        std::fs::create_dir_all(&case_dir).expect("failed to create temp case dir");
        std::fs::create_dir_all(&manifest_dir).expect("failed to create temp manifest dir");

        let case = serde_json::json!({
            "aspect_ratio": 10.0,
            "alpha_deg": 5.63,
            "cl": 0.47463,
            "cdi_ff": 0.00900,
            "oswald_e": 0.9594
        });
        std::fs::write(
            case_dir.join("budziak_rect_wing_a10.json"),
            serde_json::to_string_pretty(&case).expect("failed to serialize case"),
        )
        .expect("failed to write temp case");

        let manifest = serde_json::json!({
            "entries": [
                {
                    "id": "avl-budziak-rect-wing-a10",
                    "kind": "avl_output",
                    "path": "cases/avl_rect_wing/budziak_rect_wing_a10.json"
                }
            ]
        });
        std::fs::write(
            manifest_dir.join("manifest.json"),
            serde_json::to_string_pretty(&manifest).expect("failed to serialize manifest"),
        )
        .expect("failed to write temp manifest");

        let report = validate_reference_library(&temp_root).expect("expected a validation report");
        assert_eq!(report.entries_checked, 1);
        assert_eq!(report.entries_ok, 0);
        assert!(!report.all_ok);
        let error = report.entries[0]
            .error
            .as_deref()
            .expect("expected an error for the tampered entry");
        assert!(error.contains("avl-budziak-rect-wing-a10"));
        assert!(error.contains("Trefftz inconsistency"));

        let _ = std::fs::remove_dir_all(&temp_root);
    }

    fn write_temp_library(
        name: &str,
        entry_id: &str,
        kind: &str,
        entry_rel: &str,
        entry_contents: &str,
    ) -> std::path::PathBuf {
        let temp_root =
            std::env::temp_dir().join(format!("blackbird-ref-dup-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&temp_root);
        let entry_path = temp_root.join(entry_rel);
        std::fs::create_dir_all(entry_path.parent().expect("entry parent"))
            .expect("failed to create temp entry dir");
        std::fs::write(&entry_path, entry_contents).expect("failed to write temp entry");
        let manifest_dir = temp_root.join("cases/reference");
        std::fs::create_dir_all(&manifest_dir).expect("failed to create temp manifest dir");
        std::fs::write(
            manifest_dir.join("manifest.json"),
            format!(
                r#"{{"entries":[{{"id":"{entry_id}","kind":"{kind}","path":"{entry_rel}"}}]}}"#
            ),
        )
        .expect("failed to write temp manifest");
        temp_root
    }

    #[test]
    fn validate_library_refuses_duplicate_avl_cdi_ff() {
        // The first cdi_ff (0.009) is Trefftz-inconsistent; the
        // duplicate last value (0.00747) is the consistent one, so
        // a last-wins parse passes a file that states two answers.
        let temp_root = write_temp_library(
            "avl",
            "avl-budziak-rect-wing-a10",
            "avl_output",
            "cases/avl_rect_wing/budziak_rect_wing_a10.json",
            r#"{"aspect_ratio":10.0,"alpha_deg":5.63,"cl":0.47463,"cdi_ff":0.009,"cdi_ff":0.00747,"oswald_e":0.9594}"#,
        );
        let report = validate_reference_library(&temp_root).expect("expected a validation report");
        assert_eq!(report.entries_checked, 1);
        assert_eq!(report.entries_ok, 0);
        assert!(!report.all_ok);
        let error = report.entries[0]
            .error
            .as_deref()
            .expect("expected an error for the duplicate entry");
        assert!(error.contains("avl-budziak-rect-wing-a10"), "{error}");
        assert!(error.contains("duplicate JSON key `cdi_ff`"), "{error}");
        let _ = std::fs::remove_dir_all(&temp_root);
    }

    #[test]
    fn validate_library_refuses_duplicate_lifting_line_field() {
        let temp_root = write_temp_library(
            "lifting",
            "avl-rect-wing-lifting-line",
            "lifting_line",
            "cases/avl_rect_wing/avl_ref.json",
            r#"{"cl_helmbold":"x","cl_helmbold":0.5,"cdi_lifting_line_at_cl_helmbold":0.008455}"#,
        );
        let report = validate_reference_library(&temp_root).expect("expected a validation report");
        assert_eq!(report.entries_ok, 0);
        assert!(!report.all_ok);
        let error = report.entries[0]
            .error
            .as_deref()
            .expect("expected an error for the duplicate entry");
        assert!(error.contains("avl-rect-wing-lifting-line"), "{error}");
        assert!(
            error.contains("duplicate JSON key `cl_helmbold`"),
            "{error}"
        );
        let _ = std::fs::remove_dir_all(&temp_root);
    }

    #[test]
    fn typed_reference_loaders_refuse_duplicate_unknown_keys() {
        let temp_root = write_temp_library(
            "typed",
            "xfoil-dup",
            "xfoil_polar",
            "cases/xfoil_ref.json",
            r#"{"airfoil":"NACA 0012","reynolds":1000000.0,"points":[{"alpha_deg":0.0,"cl":0.0,"cd":0.006}],"shadow":1,"shadow":2}"#,
        );
        let err = load_xfoil_ref(&temp_root.join("cases/xfoil_ref.json"))
            .expect_err("duplicate unknown key in xfoil table must refuse");
        assert!(err.contains("duplicate JSON key `shadow`"), "{err}");

        // Duplicate unknown key in the manifest itself.
        std::fs::write(
            temp_root.join("cases/reference/manifest.json"),
            r#"{"entries":[],"shadow":1,"shadow":2}"#,
        )
        .expect("failed to rewrite temp manifest");
        let err = load_reference_manifest(&temp_root)
            .expect_err("duplicate unknown key in manifest must refuse");
        assert!(err.contains("duplicate JSON key `shadow`"), "{err}");
        let _ = std::fs::remove_dir_all(&temp_root);
    }

    #[test]
    fn reference_duplicate_key_controls_still_load() {
        // Real repo library stays 4/4.
        let report =
            validate_reference_library(&repo_root()).expect("expected reference library report");
        assert_eq!(report.entries_checked, 4);
        assert_eq!(report.entries_ok, 4);
        assert!(report.all_ok);

        // Same key names in different point objects are not duplicates.
        let temp_root = write_temp_library(
            "controls",
            "xfoil-control",
            "xfoil_polar",
            "cases/xfoil_ref.json",
            r#"{"airfoil":"NACA 0012","reynolds":1000000.0,"points":[{"alpha_deg":0.0,"cl":0.0,"cd":0.006},{"alpha_deg":4.0,"cl":0.45,"cd":0.007}]}"#,
        );
        let table = load_xfoil_ref(&temp_root.join("cases/xfoil_ref.json"))
            .expect("repeated keys in sibling objects must load");
        assert_eq!(table.points.len(), 2);
        let report = validate_reference_library(&temp_root).expect("expected a validation report");
        assert_eq!(report.entries_ok, 1);
        let _ = std::fs::remove_dir_all(&temp_root);

        // Duplicate-looking text inside a string value is not a key.
        let temp_root = write_temp_library(
            "string-control",
            "avl-rect-wing-lifting-line",
            "lifting_line",
            "cases/avl_rect_wing/avl_ref.json",
            r#"{"cl_helmbold":0.3952,"cdi_lifting_line_at_cl_helmbold":0.008455,"notes":"{\"cl_helmbold\":\"x\",\"cl_helmbold\":0.5}"}"#,
        );
        let report = validate_reference_library(&temp_root).expect("expected a validation report");
        assert_eq!(report.entries_ok, 1);
        assert!(report.all_ok);
        let _ = std::fs::remove_dir_all(&temp_root);

        // A single inconsistent cdi_ff still fails Trefftz (not the
        // duplicate guard).
        let temp_root = write_temp_library(
            "trefftz-control",
            "avl-budziak-rect-wing-a10",
            "avl_output",
            "cases/avl_rect_wing/budziak_rect_wing_a10.json",
            r#"{"aspect_ratio":10.0,"alpha_deg":5.63,"cl":0.47463,"cdi_ff":0.009,"oswald_e":0.9594}"#,
        );
        let report = validate_reference_library(&temp_root).expect("expected a validation report");
        assert_eq!(report.entries_ok, 0);
        let error = report.entries[0]
            .error
            .as_deref()
            .expect("expected a Trefftz error");
        assert!(error.contains("Trefftz inconsistency"), "{error}");
        let _ = std::fs::remove_dir_all(&temp_root);
    }
}
