// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

use std::path::{Component, Path, PathBuf};

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::scene::{CaseScene, CURRENT_SCHEMA_VERSION};

pub const PROJECT_SCHEMA_VERSION: &str = "0.1.0";

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct UiState {
    #[serde(default = "default_azimuth")]
    pub camera_azimuth_deg: f64,
    #[serde(default = "default_elevation")]
    pub camera_elevation_deg: f64,
    #[serde(default = "default_distance")]
    pub camera_distance: f64,
    #[serde(default = "default_colormap")]
    pub colormap: String,
    #[serde(default)]
    pub clip_enabled: bool,
    #[serde(default)]
    pub clip_plane: f64,
    #[serde(default = "default_live_mode")]
    pub live_mode: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ProjectSettings {
    #[serde(default = "default_units")]
    pub units: String,
    #[serde(default = "default_colormap")]
    pub default_colormap: String,
    #[serde(default = "default_log_verbosity")]
    pub log_verbosity: String,
    /// Selected verify groups by name (`VerifyGroup::name`); empty means
    /// all groups. Stored by the Tests window (F3).
    #[serde(default)]
    pub test_groups: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ProjectRunRef {
    pub run_id: String,
    pub scene_hash: String,
    pub path: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Project {
    pub schema_version: String,
    #[serde(default)]
    pub project_name: String,
    pub scene: CaseScene,
    #[serde(default)]
    pub ui_state: UiState,
    #[serde(default)]
    pub settings: ProjectSettings,
    #[serde(default)]
    pub runs: Vec<ProjectRunRef>,
}

#[derive(Debug, Clone)]
pub struct ProjectLoadReport {
    pub project: Project,
    pub missing_runs: Vec<String>,
    /// True when `load_with_recovery` had to fall back to `<project>.bak`
    /// because the main file was missing or unreadable/corrupt.
    pub recovered_from_backup: bool,
}

#[derive(Debug, Error)]
pub enum ProjectError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("JSON parse error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("unsupported project schema_version '{0}' (supported '0.1.0')")]
    UnknownSchemaVersion(String),
    #[error("missing schema_version field")]
    MissingSchemaVersion,
    #[error(
        "duplicate JSON key `{key}` at line {line}, column {column}: \
         serde keeps only the last occurrence, so the earlier `{key}` \
         would be silently dropped; keep exactly one `{key}` per object"
    )]
    DuplicateJsonKey {
        key: String,
        line: usize,
        column: usize,
    },
    #[error("project_name must not be empty")]
    EmptyProjectName,
    #[error("scene fails preflight: {code}: {message}")]
    PreflightBlocked { code: String, message: String },
    #[error("run path '{0}' escapes the project folder")]
    RunPathEscapes(String),
    #[error("run ref #{index} (run_id '{run_id}') has a blank {field} field")]
    BlankRunRefField {
        index: usize,
        run_id: String,
        field: &'static str,
    },
    #[error("duplicate run_id '{0}' in project runs")]
    DuplicateRunId(String),
    #[error("duplicate run path '{path}' in project runs (run_id '{run_id}')")]
    DuplicateRunPath { path: String, run_id: String },
    #[error("unsupported scene schema_version '{0}' (supported '0.1.0')")]
    UnknownSceneVersion(String),
    #[error("scene error: {0}")]
    Scene(#[from] crate::scene::SceneError),
}

fn default_azimuth() -> f64 {
    45.0
}

fn default_elevation() -> f64 {
    20.0
}

fn default_distance() -> f64 {
    10.0
}

fn default_colormap() -> String {
    "viridis".to_string()
}

fn default_live_mode() -> String {
    "none".to_string()
}

fn default_units() -> String {
    "si".to_string()
}

fn default_log_verbosity() -> String {
    "info".to_string()
}

impl Default for UiState {
    fn default() -> Self {
        Self {
            camera_azimuth_deg: default_azimuth(),
            camera_elevation_deg: default_elevation(),
            camera_distance: default_distance(),
            colormap: default_colormap(),
            clip_enabled: false,
            clip_plane: 0.0,
            live_mode: default_live_mode(),
        }
    }
}

impl Default for ProjectSettings {
    fn default() -> Self {
        Self {
            units: default_units(),
            default_colormap: default_colormap(),
            log_verbosity: default_log_verbosity(),
            test_groups: Vec::new(),
        }
    }
}

/// Sibling path with an extra suffix (`project.json` -> `project.json.tmp-123`).
fn sibling_with_suffix(path: &Path, suffix: &str) -> PathBuf {
    let mut name = path
        .file_name()
        .map(|n| n.to_os_string())
        .unwrap_or_else(|| std::ffi::OsString::from("project"));
    name.push(".");
    name.push(suffix);
    let mut out = path.to_path_buf();
    out.set_file_name(name);
    out
}

/// Counter making each save's temp name unique within the process; with
/// the pid it is unique across concurrent savers too.
static PROJECT_TEMP_COUNTER: std::sync::atomic::AtomicU64 =
    std::sync::atomic::AtomicU64::new(0);

/// Rolling backup path beside the project file (`project.json.bak`).
fn backup_path(path: &Path) -> PathBuf {
    sibling_with_suffix(path, "bak")
}

/// Shared run-ref validation for `save` and `load`: every ref must carry a
/// non-blank `run_id`, `scene_hash` and `path`, run ids and paths must be
/// unique, and the path must stay inside the project folder. The
/// `scene_hash` format is deliberately not pinned: legacy values such as
/// "abc123" remain accepted.
fn validate_run_refs(runs: &[ProjectRunRef]) -> Result<(), ProjectError> {
    let mut seen_run_ids = std::collections::HashSet::new();
    let mut seen_paths = std::collections::HashSet::new();
    for (index, run) in runs.iter().enumerate() {
        for (field, value) in [
            ("run_id", &run.run_id),
            ("scene_hash", &run.scene_hash),
            ("path", &run.path),
        ] {
            if value.trim().is_empty() {
                return Err(ProjectError::BlankRunRefField {
                    index,
                    run_id: run.run_id.clone(),
                    field,
                });
            }
        }
        if !seen_run_ids.insert(run.run_id.as_str()) {
            return Err(ProjectError::DuplicateRunId(run.run_id.clone()));
        }
        if !seen_paths.insert(run.path.as_str()) {
            return Err(ProjectError::DuplicateRunPath {
                path: run.path.clone(),
                run_id: run.run_id.clone(),
            });
        }
        let run_path = Path::new(run.path.as_str());
        if run_path.is_absolute()
            || run_path
                .components()
                .any(|component| matches!(component, Component::ParentDir))
        {
            return Err(ProjectError::RunPathEscapes(run.path.clone()));
        }
    }
    Ok(())
}

impl Project {
    pub fn new(project_name: &str, scene: CaseScene) -> Self {
        Self {
            schema_version: PROJECT_SCHEMA_VERSION.to_string(),
            project_name: project_name.to_string(),
            scene,
            ui_state: UiState::default(),
            settings: ProjectSettings::default(),
            runs: Vec::new(),
        }
    }

    pub fn scene_hash(&self) -> Result<String, ProjectError> {
        Ok(self.scene.canonical_hash()?)
    }

    pub fn save(&self, path: &Path) -> Result<(), ProjectError> {
        if self.project_name.trim().is_empty() {
            return Err(ProjectError::EmptyProjectName);
        }
        validate_run_refs(&self.runs)?;
        let parent_dir = match path.parent() {
            Some(parent) if !parent.as_os_str().is_empty() => parent.to_path_buf(),
            _ => PathBuf::from("."),
        };
        std::fs::create_dir_all(&parent_dir)?;
        std::fs::create_dir_all(parent_dir.join("runs"))?;
        let contents = serde_json::to_string_pretty(self)?;
        // Atomic save: write a sibling temp file, sync it, keep the previous
        // file as `<name>.bak`, then rename over the target. A crash or I/O
        // error leaves the previous valid project (and its backup) intact.
        let n = PROJECT_TEMP_COUNTER.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        let tmp = sibling_with_suffix(path, &format!("tmp-{}-{n}", std::process::id()));
        let backup = backup_path(path);
        // The backup gets its own temp sibling: copying straight over
        // `<name>.bak` would truncate the previous backup in place, so a
        // crash mid-copy could destroy the last recoverable project.
        let backup_tmp = sibling_with_suffix(path, &format!("bak-tmp-{}-{n}", std::process::id()));
        let write_result = (|| -> Result<(), ProjectError> {
            {
                use std::io::Write;
                let mut file = std::fs::File::create(&tmp)?;
                file.write_all(contents.as_bytes())?;
                file.sync_all()?;
            }
            if path.exists() {
                std::fs::copy(path, &backup_tmp)?;
                // Windows `fs::copy` propagates read-only; clear it on the
                // copy so the write handle and later rename can replace it.
                #[cfg(windows)]
                {
                    let mut perms = std::fs::metadata(&backup_tmp)?.permissions();
                    if perms.readonly() {
                        #[allow(clippy::permissions_set_readonly_false)]
                        perms.set_readonly(false);
                        std::fs::set_permissions(&backup_tmp, perms)?;
                    }
                }
                // `File::open` is read-only; Windows requires write access for
                // `FlushFileBuffers` (`sync_all`).
                std::fs::OpenOptions::new()
                    .write(true)
                    .open(&backup_tmp)?
                    .sync_all()?;
                // Replacing an existing read-only backup fails on Windows;
                // clear the flag first so the rename replaces it.
                #[cfg(windows)]
                if backup.exists() {
                    let mut bp = std::fs::metadata(&backup)?.permissions();
                    if bp.readonly() {
                        #[allow(clippy::permissions_set_readonly_false)]
                        bp.set_readonly(false);
                        std::fs::set_permissions(&backup, bp)?;
                    }
                }
                std::fs::rename(&backup_tmp, &backup)?;
            }
            std::fs::rename(&tmp, path)?;
            Ok(())
        })();
        if write_result.is_err() {
            let _ = std::fs::remove_file(&tmp);
            let _ = std::fs::remove_file(&backup_tmp);
        }
        write_result
    }

    /// Path of the rolling backup a `save` keeps beside the project file.
    pub fn backup_path(path: &Path) -> PathBuf {
        backup_path(path)
    }

    pub fn load(path: &Path) -> Result<ProjectLoadReport, ProjectError> {
        let contents = std::fs::read_to_string(path)?;
        let value: serde_json::Value = serde_json::from_str(&contents)?;
        // The Value parse above already dropped any earlier duplicate
        // key silently (including inside the embedded scene, which never
        // passes through `CaseScene::from_json_str`); refuse the raw text
        // instead of loading a project the author did not write.
        if let Some((key, line, column)) =
            blackbird_ext_abi::manifest::duplicate_json_key(&contents)
        {
            return Err(ProjectError::DuplicateJsonKey { key, line, column });
        }
        let version_value = value
            .get("schema_version")
            .ok_or(ProjectError::MissingSchemaVersion)?;
        let version = match version_value.as_str() {
            Some(version) => version.to_string(),
            None => version_value.to_string(),
        };
        if version != PROJECT_SCHEMA_VERSION {
            return Err(ProjectError::UnknownSchemaVersion(version));
        }
        let mut project: Project = serde_json::from_value(value)?;
        if project.project_name.trim().is_empty() {
            return Err(ProjectError::EmptyProjectName);
        }
        if project.scene.schema_version == "0.0.1" {
            project.scene.schema_version = CURRENT_SCHEMA_VERSION.to_string();
        } else if project.scene.schema_version != CURRENT_SCHEMA_VERSION {
            return Err(ProjectError::UnknownSceneVersion(
                project.scene.schema_version.clone(),
            ));
        }
        let preflight_report = crate::preflight::preflight(&project.scene);
        if !preflight_report.ok {
            let (code, message) = match preflight_report.blockers.first() {
                Some(issue) => (issue.code.clone(), issue.message.clone()),
                None => (
                    "preflight_failed".to_string(),
                    preflight_report.summary.clone(),
                ),
            };
            return Err(ProjectError::PreflightBlocked { code, message });
        }
        let base_dir = match path.parent() {
            Some(parent) if !parent.as_os_str().is_empty() => parent.to_path_buf(),
            _ => PathBuf::from("."),
        };
        validate_run_refs(&project.runs)?;
        let mut missing_runs = Vec::new();
        for run in &project.runs {
            let resolved_path = base_dir.join(Path::new(run.path.as_str()));
            // Present means a non-empty regular file: a missing path, a
            // directory, or a 0-byte (truncated) artefact all warn via
            // `missing_runs` rather than refusing the load.
            let present = std::fs::metadata(&resolved_path)
                .map(|metadata| metadata.is_file() && metadata.len() > 0)
                .unwrap_or(false);
            if !present {
                missing_runs.push(run.path.clone());
            }
        }
        Ok(ProjectLoadReport {
            project,
            missing_runs,
            recovered_from_backup: false,
        })
    }

    /// Load a project; if the main file is missing or corrupt and a sibling
    /// `<project>.bak` loads cleanly, return the backup with
    /// `recovered_from_backup = true`. The strict `load` is never weakened:
    /// corruption of the main file is still an error there.
    pub fn load_with_recovery(path: &Path) -> Result<ProjectLoadReport, ProjectError> {
        match Self::load(path) {
            Ok(report) => Ok(report),
            Err(primary) => {
                let backup = backup_path(path);
                if !backup.is_file() {
                    return Err(primary);
                }
                match Self::load(&backup) {
                    Ok(mut report) => {
                        report.recovered_from_backup = true;
                        Ok(report)
                    }
                    Err(_) => Err(primary),
                }
            }
        }
    }

    pub fn summary(&self, missing_runs: &[String]) -> Result<serde_json::Value, ProjectError> {
        Ok(serde_json::json!({
            "project_name": self.project_name,
            "schema_version": self.schema_version,
            "scene_hash": self.scene_hash()?,
            "scene_name": self.scene.case_name,
            "run_count": self.runs.len(),
            "missing_runs": missing_runs,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[allow(clippy::float_cmp)]
    fn round_trip_first_flight_scene() {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_project_test_{}_{}",
            std::process::id(),
            "round_trip_first_flight_scene"
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");

        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let expected_hash = scene.canonical_hash().expect("scene hash");
        let mut project = Project::new("first-flight", scene);
        project.ui_state.camera_azimuth_deg = 120.0;
        project.ui_state.camera_elevation_deg = 15.0;
        project.ui_state.camera_distance = 7.5;
        project.ui_state.colormap = "turbo".to_string();
        project.ui_state.clip_enabled = true;
        project.ui_state.clip_plane = 0.25;
        project.ui_state.live_mode = "cylinder".to_string();
        project.settings.units = "imperial".to_string();
        project.settings.default_colormap = "turbo".to_string();
        project.settings.log_verbosity = "debug".to_string();

        let path = dir.join("project.blackbird.json");
        project.save(&path).expect("save project");

        let loaded = Project::load(&path).expect("load project");
        assert_eq!(
            loaded.project.scene_hash().expect("loaded scene hash"),
            expected_hash
        );
        assert_eq!(
            loaded.project.scene_hash().expect("loaded scene hash"),
            project.scene_hash().expect("project scene hash")
        );
        assert_eq!(loaded.project.ui_state.camera_azimuth_deg, 120.0);
        assert_eq!(loaded.project.ui_state.camera_elevation_deg, 15.0);
        assert_eq!(loaded.project.ui_state.camera_distance, 7.5);
        assert_eq!(loaded.project.ui_state.colormap, "turbo");
        assert!(loaded.project.ui_state.clip_enabled);
        assert_eq!(loaded.project.ui_state.clip_plane, 0.25);
        assert_eq!(loaded.project.ui_state.live_mode, "cylinder");
        assert_eq!(loaded.project.settings.units, "imperial");
        assert_eq!(loaded.project.settings.default_colormap, "turbo");
        assert_eq!(loaded.project.settings.log_verbosity, "debug");

        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn test_groups_round_trip() {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_project_test_{}_{}",
            std::process::id(),
            "test_groups_round_trip"
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");

        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let mut project = Project::new("first-flight", scene);
        project.settings.test_groups = vec!["canonical".to_string(), "demo".to_string()];

        let path = dir.join("project.blackbird.json");
        project.save(&path).expect("save project");

        let loaded = Project::load(&path).expect("load project");
        assert_eq!(
            loaded.project.settings.test_groups,
            vec!["canonical".to_string(), "demo".to_string()]
        );

        // Default is empty (all groups).
        assert_eq!(ProjectSettings::default().test_groups, Vec::<String>::new());

        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn save_rejects_empty_project_name() {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_project_test_{}_{}",
            std::process::id(),
            "save_rejects_empty_project_name"
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");

        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let project = Project::new("   ", scene);
        let path = dir.join("project.blackbird.json");
        let err = project
            .save(&path)
            .expect_err("empty project_name must be rejected at save");
        assert!(
            matches!(err, ProjectError::EmptyProjectName),
            "unexpected error: {err}"
        );
        assert!(
            !path.exists(),
            "save must not write anything for an empty project_name"
        );

        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn unknown_schema_version_rejected() {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_project_test_{}_{}",
            std::process::id(),
            "unknown_schema_version_rejected"
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");

        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let project = Project::new("first-flight", scene);
        let path = dir.join("project.blackbird.json");
        project.save(&path).expect("save project");

        let contents = std::fs::read_to_string(&path).expect("read saved project");
        let modified = contents.replacen("\"0.1.0\"", "\"9.9.9\"", 1);
        assert!(modified.contains("9.9.9"));
        std::fs::write(&path, modified).expect("write modified project");

        let err = Project::load(&path).expect_err("unknown schema version must be rejected");
        assert!(err.to_string().contains("9.9.9"), "unexpected error: {err}");

        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn empty_or_missing_project_name_rejected() {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_project_test_{}_{}",
            std::process::id(),
            "empty_or_missing_project_name_rejected"
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");

        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let project = Project::new("first-flight", scene);
        let path = dir.join("project.blackbird.json");
        project.save(&path).expect("save project");
        let contents = std::fs::read_to_string(&path).expect("read saved project");

        let mut value: serde_json::Value =
            serde_json::from_str(&contents).expect("parse saved project");
        value["project_name"] = serde_json::Value::String(String::new());
        let empty_path = dir.join("empty_name.blackbird.json");
        let empty_contents =
            serde_json::to_string_pretty(&value).expect("serialize empty-name project");
        std::fs::write(&empty_path, empty_contents).expect("write empty-name project");
        let err = Project::load(&empty_path).expect_err("empty project_name must be rejected");
        assert!(
            matches!(err, ProjectError::EmptyProjectName),
            "unexpected error: {err}"
        );

        let mut value: serde_json::Value =
            serde_json::from_str(&contents).expect("parse saved project");
        if let Some(object) = value.as_object_mut() {
            let _ = object.remove("project_name");
        }
        let missing_path = dir.join("missing_name.blackbird.json");
        let missing_contents =
            serde_json::to_string_pretty(&value).expect("serialize missing-name project");
        std::fs::write(&missing_path, missing_contents).expect("write missing-name project");
        let err = Project::load(&missing_path).expect_err("missing project_name must be rejected");
        assert!(
            matches!(err, ProjectError::EmptyProjectName),
            "unexpected error: {err}"
        );

        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn preflight_failing_scene_rejected() {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_project_test_{}_{}",
            std::process::id(),
            "preflight_failing_scene_rejected"
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");

        let mut scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        scene.airfoil = None;
        let project = Project::new("panel-case", scene);
        let path = dir.join("project.blackbird.json");
        let contents = serde_json::to_string_pretty(&project).expect("serialize project");
        std::fs::write(&path, contents).expect("write project");

        let err = Project::load(&path).expect_err("preflight-failing scene must be rejected");
        let message = err.to_string();
        assert!(
            message.contains("missing_airfoil"),
            "unexpected error: {message}"
        );

        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn run_path_escape_rejected_and_missing_run_warns() {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_project_test_{}_{}",
            std::process::id(),
            "run_path_escape_rejected_and_missing_run_warns"
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");

        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let mut project = Project::new("first-flight", scene);
        project.runs = vec![ProjectRunRef {
            run_id: "run-escape".to_string(),
            scene_hash: "abc123".to_string(),
            path: "../x.json".to_string(),
        }];
        let escape_path = dir.join("escape.blackbird.json");
        // save() must refuse an escaping run path before writing anything,
        // so write the JSON directly to keep load-side refusal covered.
        let save_err = project
            .save(&escape_path)
            .expect_err("save must refuse an escaping run path");
        assert!(
            matches!(save_err, ProjectError::RunPathEscapes(_)),
            "unexpected error: {save_err}"
        );
        assert!(
            !escape_path.exists(),
            "a refused save must not write the project file"
        );
        let contents = serde_json::to_string_pretty(&project).expect("serialize escape project");
        std::fs::write(&escape_path, contents).expect("write escape project");
        let err = Project::load(&escape_path).expect_err("run path escape must be rejected");
        assert!(
            matches!(err, ProjectError::RunPathEscapes(_)),
            "unexpected error: {err}"
        );

        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let mut project = Project::new("first-flight", scene);
        project.runs = vec![ProjectRunRef {
            run_id: "run-missing".to_string(),
            scene_hash: "abc123".to_string(),
            path: "runs/missing.json".to_string(),
        }];
        let missing_project_path = dir.join("missing_run.blackbird.json");
        project
            .save(&missing_project_path)
            .expect("save missing-run project");
        let report = Project::load(&missing_project_path).expect("missing run should only warn");
        assert!(report
            .missing_runs
            .contains(&"runs/missing.json".to_string()));
        assert_eq!(report.missing_runs, vec!["runs/missing.json".to_string()]);

        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let mut project = Project::new("first-flight", scene);
        project.runs = vec![ProjectRunRef {
            run_id: "run-present".to_string(),
            scene_hash: "abc123".to_string(),
            path: "runs/present.json".to_string(),
        }];
        let present_project_path = dir.join("present_run.blackbird.json");
        project
            .save(&present_project_path)
            .expect("save present-run project");
        std::fs::write(dir.join("runs").join("present.json"), "{}")
            .expect("create present run file");
        let report = Project::load(&present_project_path).expect("present run should load");
        assert!(
            report.missing_runs.is_empty(),
            "unexpected missing runs: {:?}",
            report.missing_runs
        );

        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn cli_round_trip_summary_matches_scene_hash() {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_project_test_{}_{}",
            std::process::id(),
            "cli_round_trip_summary_matches_scene_hash"
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");

        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let project = Project::new("first-flight", scene);
        let path = dir.join("project.blackbird.json");
        project.save(&path).expect("save project");

        let report = Project::load(&path).expect("load project");
        let summary = report
            .project
            .summary(&report.missing_runs)
            .expect("project summary");
        let parsed: serde_json::Value =
            serde_json::from_str(&summary.to_string()).expect("summary JSON parses");
        assert_eq!(
            parsed["scene_hash"],
            serde_json::json!(project.scene_hash().expect("project scene hash"))
        );
        assert_eq!(parsed["project_name"].as_str(), Some("first-flight"));

        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn save_is_atomic_keeps_a_backup_and_leaves_no_temp_file() {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_project_test_{}_{}",
            std::process::id(),
            "save_is_atomic_keeps_a_backup"
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");
        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let mut project = Project::new("first-flight", scene);
        let path = dir.join("project.blackbird.json");
        project.save(&path).expect("save v1");
        project.project_name = "second".to_string();
        project.save(&path).expect("save v2");

        let main = std::fs::read_to_string(&path).expect("main exists");
        let backup = std::fs::read_to_string(Project::backup_path(&path)).expect("backup exists");
        assert!(main.contains("\"second\""));
        assert!(backup.contains("\"first-flight\""));
        let leftovers: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .filter_map(|e| e.ok())
            .map(|e| e.file_name().to_string_lossy().to_string())
            .filter(|n| n.contains(".tmp-"))
            .collect();
        assert!(leftovers.is_empty(), "temp files left behind: {leftovers:?}");
        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn failed_save_leaves_previous_project_unchanged() {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_project_test_{}_{}",
            std::process::id(),
            "failed_save_leaves_previous_project_unchanged"
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");
        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let project = Project::new("first-flight", scene.clone());
        let path = dir.join("project.blackbird.json");
        project.save(&path).expect("save valid project");
        let before = std::fs::read_to_string(&path).expect("read saved");

        let bad = Project::new("   ", scene);
        assert!(bad.save(&path).is_err());
        let after = std::fs::read_to_string(&path).expect("still readable");
        assert_eq!(before, after, "a refused save must not touch the file");
        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn corrupt_main_load_is_strict_and_recovery_uses_the_backup() {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_project_test_{}_{}",
            std::process::id(),
            "corrupt_main_recovery"
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");
        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let mut project = Project::new("first-flight", scene);
        let path = dir.join("project.blackbird.json");
        project.save(&path).expect("save v1");
        project.project_name = "second".to_string();
        project.save(&path).expect("save v2");
        std::fs::write(&path, "{ not json").expect("corrupt main");

        assert!(Project::load(&path).is_err(), "strict load must refuse corrupt JSON");
        let recovered = Project::load_with_recovery(&path).expect("backup recovers");
        assert!(recovered.recovered_from_backup);
        assert_eq!(recovered.project.project_name, "first-flight");
        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn failed_save_leaves_previous_project_and_backup_intact_and_cleans_tmp() {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_project_test_{}_{}",
            std::process::id(),
            "atomic_preserve_on_error"
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");
        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let mut project = Project::new("v1-valid", scene);
        let path = dir.join("project.blackbird.json");
        project.save(&path).expect("save v1");
        project.project_name = "v2-valid".to_string();
        project.save(&path).expect("save v2");

        // Attempt invalid save; previous primary and backup must remain intact.
        project.project_name = "   ".to_string();
        assert!(matches!(project.save(&path), Err(ProjectError::EmptyProjectName)));
        assert_eq!(Project::load(&path).unwrap().project.project_name, "v2-valid");
        assert_eq!(
            Project::load(&Project::backup_path(&path)).unwrap().project.project_name,
            "v1-valid"
        );
        let leftovers: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .filter_map(|e| e.ok())
            .filter(|e| e.file_name().to_string_lossy().contains(".tmp-"))
            .collect();
        assert!(leftovers.is_empty(), "leftover tmp files: {leftovers:?}");
        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn save_rolls_backup_atomically_and_leaves_no_backup_temp() {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_project_test_{}_{}",
            std::process::id(),
            "save_rolls_backup_atomically"
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");
        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let mut project = Project::new("v1", scene);
        let path = dir.join("project.blackbird.json");
        project.save(&path).expect("save v1");
        project.project_name = "v2".to_string();
        project.save(&path).expect("save v2");
        project.project_name = "v3".to_string();
        project.save(&path).expect("save v3");

        // Backup holds the immediately previous save, loadable as a project.
        assert_eq!(Project::load(&path).unwrap().project.project_name, "v3");
        assert_eq!(
            Project::load(&Project::backup_path(&path))
                .unwrap()
                .project
                .project_name,
            "v2"
        );
        let leftovers: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .filter_map(|e| e.ok())
            .map(|e| e.file_name().to_string_lossy().to_string())
            .filter(|n| n.contains(".tmp-") || n.contains(".bak-tmp-"))
            .collect();
        assert!(leftovers.is_empty(), "temp files left behind: {leftovers:?}");
        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    fn run_ref(run_id: &str, scene_hash: &str, path: &str) -> ProjectRunRef {
        ProjectRunRef {
            run_id: run_id.to_string(),
            scene_hash: scene_hash.to_string(),
            path: path.to_string(),
        }
    }

    fn project_with_runs(runs: Vec<ProjectRunRef>) -> Project {
        let scene = CaseScene::first_flight_naca0012_scene().expect("first-flight scene");
        let mut project = Project::new("first-flight", scene);
        project.runs = runs;
        project
    }

    fn run_ref_test_dir(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_project_test_{}_{}",
            std::process::id(),
            name
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");
        dir
    }

    fn write_project_json(dir: &Path, file_name: &str, project: &Project) -> PathBuf {
        let path = dir.join(file_name);
        let contents = serde_json::to_string_pretty(project).expect("serialize project");
        std::fs::write(&path, contents).expect("write project JSON");
        path
    }

    #[test]
    fn blank_run_ref_fields_rejected_on_load() {
        let dir = run_ref_test_dir("blank_run_ref_fields_rejected_on_load");
        // Legacy scene_hash values like "abc123" stay accepted (covered by
        // the present/missing-run test); only blank fields are refused.
        let cases = [
            (run_ref("", "abc123", "runs/a.json"), "run_id"),
            (run_ref("   ", "abc123", "runs/a.json"), "run_id"),
            (run_ref("run-1", "", "runs/a.json"), "scene_hash"),
            (run_ref("run-1", "   ", "runs/a.json"), "scene_hash"),
            (run_ref("run-1", "abc123", ""), "path"),
            (run_ref("run-1", "abc123", "   "), "path"),
        ];
        for (index, (run, field)) in cases.into_iter().enumerate() {
            let project = project_with_runs(vec![run]);
            let path = write_project_json(&dir, &format!("blank_{index}.blackbird.json"), &project);
            let err =
                Project::load(&path).expect_err("a blank run ref field must be rejected on load");
            assert!(
                matches!(&err, ProjectError::BlankRunRefField { field: f, .. } if *f == field),
                "error must name the blank field '{field}': {err}"
            );
        }
        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn duplicate_run_id_and_path_rejected_on_load() {
        let dir = run_ref_test_dir("duplicate_run_id_and_path_rejected_on_load");

        let project = project_with_runs(vec![
            run_ref("run-1", "abc123", "runs/a.json"),
            run_ref("run-1", "def456", "runs/b.json"),
        ]);
        let path = write_project_json(&dir, "dup_id.blackbird.json", &project);
        let err = Project::load(&path).expect_err("duplicate run_id must be rejected on load");
        assert!(
            matches!(&err, ProjectError::DuplicateRunId(id) if id == "run-1"),
            "error must name the duplicate run_id: {err}"
        );

        let project = project_with_runs(vec![
            run_ref("run-1", "abc123", "runs/a.json"),
            run_ref("run-2", "def456", "runs/a.json"),
        ]);
        let path = write_project_json(&dir, "dup_path.blackbird.json", &project);
        let err = Project::load(&path).expect_err("duplicate run path must be rejected on load");
        assert!(
            matches!(&err, ProjectError::DuplicateRunPath { path, run_id } if path == "runs/a.json" && run_id == "run-2"),
            "error must name the duplicate path: {err}"
        );

        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn save_refuses_blank_and_duplicate_run_refs_and_writes_nothing() {
        let dir = run_ref_test_dir("save_refuses_blank_and_duplicate_run_refs");
        let cases: Vec<Vec<ProjectRunRef>> = vec![
            vec![run_ref("", "abc123", "runs/a.json")],
            vec![run_ref("run-1", "  ", "runs/a.json")],
            vec![run_ref("run-1", "abc123", "")],
            vec![
                run_ref("run-1", "abc123", "runs/a.json"),
                run_ref("run-1", "def456", "runs/b.json"),
            ],
            vec![
                run_ref("run-1", "abc123", "runs/a.json"),
                run_ref("run-2", "def456", "runs/a.json"),
            ],
        ];
        for (index, runs) in cases.into_iter().enumerate() {
            let case_dir = dir.join(format!("case_{index}"));
            let project = project_with_runs(runs);
            let path = case_dir.join("project.blackbird.json");
            project
                .save(&path)
                .expect_err("save must refuse blank/duplicate run refs");
            assert!(
                !path.exists(),
                "a refused save must not write the project file"
            );
            assert!(
                !case_dir.exists(),
                "a refused save must write nothing at all (no dirs either)"
            );
        }
        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn directory_and_empty_run_file_warn_as_missing() {
        let dir = run_ref_test_dir("directory_and_empty_run_file_warn_as_missing");
        let project = project_with_runs(vec![
            run_ref("run-dir", "abc123", "runs/dir.json"),
            run_ref("run-empty", "abc123", "runs/empty.json"),
            run_ref("run-present", "abc123", "runs/present.json"),
        ]);
        let path = write_project_json(&dir, "project.blackbird.json", &project);
        std::fs::create_dir_all(dir.join("runs").join("dir.json"))
            .expect("create directory at run path");
        std::fs::write(dir.join("runs").join("empty.json"), "").expect("create empty run file");
        std::fs::write(dir.join("runs").join("present.json"), "{}")
            .expect("create present run file");

        let report = Project::load(&path).expect("directory/empty run files should only warn");
        assert_eq!(
            report.missing_runs,
            vec!["runs/dir.json".to_string(), "runs/empty.json".to_string()],
            "a directory and a 0-byte file must count as missing, a real file as present"
        );
        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }

    #[test]
    fn duplicate_json_keys_rejected_on_load() {
        let dir = run_ref_test_dir("duplicate_json_keys_rejected_on_load");
        let project = project_with_runs(vec![]);
        let control = write_project_json(&dir, "control.blackbird.json", &project);
        Project::load(&control).expect("unmodified project loads");

        // Splice a shadow `project_name` before the real one: serde would
        // keep only the last, silently dropping the shadow.
        let text = std::fs::read_to_string(&control).expect("read control");
        let dup = text.replacen(
            "\"project_name\": \"first-flight\"",
            "\"project_name\": \"shadow\",\n  \"project_name\": \"first-flight\"",
            1,
        );
        assert_ne!(dup, text, "splice must apply");
        let path = dir.join("dup_key.blackbird.json");
        std::fs::write(&path, dup).expect("write duplicate-key project");
        let err = Project::load(&path).expect_err("duplicate JSON key must be rejected on load");
        assert!(
            matches!(&err, ProjectError::DuplicateJsonKey { key, .. } if key == "project_name"),
            "error must name the duplicate key: {err}"
        );
        std::fs::remove_dir_all(&dir).expect("cleanup temp dir");
    }
}
