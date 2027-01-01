// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use thiserror::Error;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Units {
    #[default]
    Si,
    Imperial,
}

fn default_units() -> Units {
    Units::Si
}

fn default_colormap() -> String {
    "viridis".to_owned()
}

fn default_live_mode() -> String {
    "poiseuille".to_owned()
}

fn default_project_dir() -> Option<String> {
    None
}

fn default_log_verbosity() -> String {
    "info".to_owned()
}

fn default_theme() -> String {
    "dark".to_owned()
}

fn default_ui_scale() -> f32 {
    1.0
}

fn default_density() -> String {
    "compact".to_owned()
}

fn default_viewport_backdrop() -> String {
    "match_theme".to_owned()
}

fn default_left_panel_width() -> f32 {
    264.0
}

fn default_right_panel_width() -> f32 {
    296.0
}

fn default_bottom_panel_height() -> f32 {
    220.0
}

fn default_true() -> bool {
    true
}

fn default_false() -> bool {
    false
}

fn nonempty_env_var(name: &str) -> Option<String> {
    match std::env::var(name) {
        Ok(value) if !value.is_empty() => Some(value),
        _ => None,
    }
}

#[derive(Debug, Error)]
pub enum PreferencesError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("JSON parse error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("unknown preference key '{0}'")]
    UnknownKey(String),
    #[error("invalid value '{value}' for preference key '{key}'")]
    InvalidValue { key: String, value: String },
}

// Preferences never change solver results: `units` is display-only and `log_verbosity` is logging-only. SI is canonical in files.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct Preferences {
    #[serde(default = "default_units")]
    pub units: Units,
    #[serde(default = "default_colormap")]
    pub default_colormap: String,
    #[serde(default = "default_live_mode")]
    pub default_live_mode: String,
    #[serde(default = "default_project_dir")]
    pub default_project_dir: Option<String>,
    #[serde(default = "default_log_verbosity")]
    pub log_verbosity: String,
    #[serde(default = "default_theme")]
    pub theme: String,
    #[serde(default = "default_ui_scale")]
    pub ui_scale: f32,
    #[serde(default = "default_density")]
    pub density: String,
    #[serde(default = "default_viewport_backdrop")]
    pub viewport_backdrop: String,
    #[serde(default = "default_left_panel_width")]
    pub left_panel_width: f32,
    #[serde(default = "default_right_panel_width")]
    pub right_panel_width: f32,
    #[serde(default = "default_bottom_panel_height")]
    pub bottom_panel_height: f32,
    #[serde(default = "default_true")]
    pub show_left_panel: bool,
    #[serde(default = "default_true")]
    pub show_right_panel: bool,
    #[serde(default = "default_false")]
    pub show_bottom_panel: bool,
}

impl Preferences {
    #[allow(clippy::should_implement_trait)]
    pub fn default() -> Self {
        Self {
            units: default_units(),
            default_colormap: default_colormap(),
            default_live_mode: default_live_mode(),
            default_project_dir: default_project_dir(),
            log_verbosity: default_log_verbosity(),
            theme: default_theme(),
            ui_scale: default_ui_scale(),
            density: default_density(),
            viewport_backdrop: default_viewport_backdrop(),
            left_panel_width: default_left_panel_width(),
            right_panel_width: default_right_panel_width(),
            bottom_panel_height: default_bottom_panel_height(),
            show_left_panel: default_true(),
            show_right_panel: default_true(),
            show_bottom_panel: default_false(),
        }
    }

    pub fn path() -> PathBuf {
        let configured = if cfg!(target_os = "windows") {
            nonempty_env_var("APPDATA").map(|appdata| {
                PathBuf::from(appdata)
                    .join("blackbird")
                    .join("preferences.json")
            })
        } else {
            nonempty_env_var("HOME").map(|home| {
                if cfg!(target_os = "linux") {
                    PathBuf::from(home)
                        .join(".config")
                        .join("blackbird")
                        .join("preferences.json")
                } else {
                    PathBuf::from(home)
                        .join(".blackbird")
                        .join("preferences.json")
                }
            })
        };

        configured.unwrap_or_else(|| {
            std::env::current_dir()
                .unwrap_or_else(|_| PathBuf::from("."))
                .join(".blackbird")
                .join("preferences.json")
        })
    }

    pub fn load() -> (Self, Option<String>) {
        Self::load_from(&Self::path())
    }

    pub fn load_from(path: &Path) -> (Self, Option<String>) {
        match std::fs::read_to_string(path) {
            Ok(contents) => match serde_json::from_str(&contents) {
                Ok(preferences) => (preferences, None),
                Err(error) => (
                    Self::default(),
                    Some(format!(
                        "warning: could not parse preferences file '{}': {error}; defaults are used",
                        path.display()
                    )),
                ),
            },
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
                (Self::default(), None)
            }
            Err(error) => (
                Self::default(),
                Some(format!(
                    "warning: could not read preferences file '{}': {error}; defaults are used",
                    path.display()
                )),
            ),
        }
    }

    pub fn save(&self) -> Result<(), PreferencesError> {
        self.save_to(&Self::path())
    }

    pub fn save_to(&self, path: &Path) -> Result<(), PreferencesError> {
        if let Some(parent) = path
            .parent()
            .filter(|parent| !parent.as_os_str().is_empty())
        {
            std::fs::create_dir_all(parent)?;
        }

        let mut json = serde_json::to_string_pretty(self)?;
        json.push('\n');
        // Atomic replace with the previous file kept as `.bak`: a crash or
        // a corrupt original is never destroyed by the next save.
        crate::io::atomic_write_bytes_with_backup(path, json.as_bytes())?;
        Ok(())
    }

    pub fn set(&mut self, key: &str, value: &str) -> Result<(), PreferencesError> {
        match key {
            "units" => {
                self.units = match value {
                    "si" => Units::Si,
                    "imperial" => Units::Imperial,
                    _ => {
                        return Err(PreferencesError::InvalidValue {
                            key: key.to_owned(),
                            value: value.to_owned(),
                        });
                    }
                };
                Ok(())
            }
            "default_colormap" => {
                if !matches!(value, "viridis" | "turbo" | "blue_white_red") {
                    return Err(PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    });
                }
                self.default_colormap = value.to_owned();
                Ok(())
            }
            "default_live_mode" => {
                if !matches!(
                    value,
                    "poiseuille" | "cylinder" | "uvlm" | "newmark" | "none"
                ) {
                    return Err(PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    });
                }
                self.default_live_mode = value.to_owned();
                Ok(())
            }
            "default_project_dir" => {
                self.default_project_dir = if value.is_empty() {
                    None
                } else {
                    Some(value.to_owned())
                };
                Ok(())
            }
            "log_verbosity" => {
                if !matches!(value, "error" | "warn" | "info" | "debug" | "trace") {
                    return Err(PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    });
                }
                self.log_verbosity = value.to_owned();
                Ok(())
            }
            "theme" => {
                if !matches!(value, "dark" | "light" | "system") {
                    return Err(PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    });
                }
                self.theme = value.to_owned();
                Ok(())
            }
            "ui_scale" => {
                let parsed: f32 =
                    value.parse().map_err(|_| PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    })?;
                if !parsed.is_finite() || !(0.85..=2.0).contains(&parsed) {
                    return Err(PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    });
                }
                self.ui_scale = parsed;
                Ok(())
            }
            "density" => {
                if !matches!(value, "compact" | "comfortable") {
                    return Err(PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    });
                }
                self.density = value.to_owned();
                Ok(())
            }
            "viewport_backdrop" => {
                if !matches!(
                    value,
                    "match_theme" | "studio_dark" | "studio_light" | "outdoor_sky"
                ) {
                    return Err(PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    });
                }
                self.viewport_backdrop = value.to_owned();
                Ok(())
            }
            "left_panel_width" => {
                let parsed: f32 =
                    value.parse().map_err(|_| PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    })?;
                if !parsed.is_finite() || !(180.0..=520.0).contains(&parsed) {
                    return Err(PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    });
                }
                self.left_panel_width = parsed;
                Ok(())
            }
            "right_panel_width" => {
                let parsed: f32 =
                    value.parse().map_err(|_| PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    })?;
                if !parsed.is_finite() || !(220.0..=540.0).contains(&parsed) {
                    return Err(PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    });
                }
                self.right_panel_width = parsed;
                Ok(())
            }
            "bottom_panel_height" => {
                let parsed: f32 =
                    value.parse().map_err(|_| PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    })?;
                if !parsed.is_finite() || !(120.0..=520.0).contains(&parsed) {
                    return Err(PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    });
                }
                self.bottom_panel_height = parsed;
                Ok(())
            }
            "show_left_panel" => {
                self.show_left_panel =
                    value.parse().map_err(|_| PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    })?;
                Ok(())
            }
            "show_right_panel" => {
                self.show_right_panel =
                    value.parse().map_err(|_| PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    })?;
                Ok(())
            }
            "show_bottom_panel" => {
                self.show_bottom_panel =
                    value.parse().map_err(|_| PreferencesError::InvalidValue {
                        key: key.to_owned(),
                        value: value.to_owned(),
                    })?;
                Ok(())
            }
            _ => Err(PreferencesError::UnknownKey(key.to_owned())),
        }
    }
}

impl Default for Preferences {
    fn default() -> Self {
        Self::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    fn test_dir(test_name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_preferences_test_{}_{}",
            std::process::id(),
            test_name
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temporary preferences test directory");
        dir
    }

    #[test]
    fn defaults_are_documented() {
        let prefs = Preferences::default();

        assert_eq!(prefs.units, Units::Si);
        assert_eq!(prefs.default_colormap, "viridis");
        assert_eq!(prefs.default_live_mode, "poiseuille");
        assert_eq!(prefs.default_project_dir, None);
        assert_eq!(prefs.log_verbosity, "info");
    }

    #[test]
    fn round_trip_all_fields() {
        let dir = test_dir("round_trip_all_fields");
        let path = dir.join("nested").join("preferences.json");

        let mut prefs = Preferences::default();
        prefs.set("units", "imperial").expect("set units");
        prefs
            .set("default_colormap", "turbo")
            .expect("set default_colormap");
        prefs
            .set("default_live_mode", "cylinder")
            .expect("set default_live_mode");
        prefs
            .set("default_project_dir", "/tmp/blackbird_project")
            .expect("set default_project_dir");
        prefs
            .set("log_verbosity", "debug")
            .expect("set log_verbosity");

        prefs.save_to(&path).expect("save preferences");

        let (loaded, warning) = Preferences::load_from(&path);
        assert_eq!(warning, None);
        assert_eq!(loaded, prefs);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn missing_file_returns_defaults() {
        let dir = test_dir("missing_file_returns_defaults");
        let path = dir.join("preferences.json");

        let (loaded, warning) = Preferences::load_from(&path);
        assert_eq!(loaded, Preferences::default());
        assert_eq!(warning, None);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn unknown_key_and_invalid_value_rejected() {
        let mut prefs = Preferences::default();

        match prefs.set("nope", "x") {
            Err(PreferencesError::UnknownKey(key)) => assert_eq!(key, "nope"),
            Err(error) => panic!("expected UnknownKey for 'nope', got {error:?}"),
            Ok(()) => panic!("expected UnknownKey for 'nope', but set succeeded"),
        }

        match prefs.set("default_colormap", "rainbow") {
            Err(PreferencesError::InvalidValue { key, value }) => {
                assert_eq!(key, "default_colormap");
                assert_eq!(value, "rainbow");
            }
            Err(error) => {
                panic!("expected InvalidValue for 'default_colormap', got {error:?}")
            }
            Ok(()) => {
                panic!("expected InvalidValue for 'default_colormap', but set succeeded")
            }
        }

        match prefs.set("units", "furlongs") {
            Err(PreferencesError::InvalidValue { key, value }) => {
                assert_eq!(key, "units");
                assert_eq!(value, "furlongs");
            }
            Err(error) => panic!("expected InvalidValue for 'units', got {error:?}"),
            Ok(()) => panic!("expected InvalidValue for 'units', but set succeeded"),
        }
    }

    #[test]
    fn missing_field_parses_with_default() {
        let dir = test_dir("missing_field_parses_with_default");
        let path = dir.join("preferences.json");
        fs::write(&path, r#"{"default_colormap": "turbo"}"#)
            .expect("write partial preferences");

        let (loaded, warning) = Preferences::load_from(&path);

        assert_eq!(warning, None);
        assert_eq!(loaded.units, Units::Si);
        assert_eq!(loaded.default_colormap, "turbo");
        assert_eq!(loaded.default_live_mode, "poiseuille");
        assert_eq!(loaded.default_project_dir, None);
        assert_eq!(loaded.log_verbosity, "info");

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn unparsable_file_returns_defaults_with_warning() {
        let dir = test_dir("unparsable_file_returns_defaults_with_warning");
        let path = dir.join("preferences.json");
        fs::write(&path, "{not json").expect("write unparsable preferences");

        let (loaded, warning) = Preferences::load_from(&path);

        assert_eq!(loaded, Preferences::default());
        let warning = warning.expect("unparsable preferences should produce a warning");
        assert!(warning.contains(&path.display().to_string()));
        assert!(warning.contains("defaults are used"));

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn ui_preferences_round_trip_and_validate() {
        let dir = test_dir("ui_preferences_round_trip_and_validate");
        let path = dir.join("prefs.json");
        let mut prefs = Preferences::default();
        prefs.set("theme", "light").unwrap();
        prefs.set("ui_scale", "1.25").unwrap();
        prefs.set("density", "comfortable").unwrap();
        prefs.set("viewport_backdrop", "outdoor_sky").unwrap();
        prefs.set("left_panel_width", "310").unwrap();
        prefs.set("right_panel_width", "340").unwrap();
        prefs.set("bottom_panel_height", "280").unwrap();
        prefs.set("show_bottom_panel", "true").unwrap();
        prefs.save_to(&path).unwrap();

        let (loaded, warn) = Preferences::load_from(&path);
        assert!(warn.is_none());
        assert_eq!(loaded.theme, "light");
        assert_eq!(loaded.ui_scale, 1.25);
        assert_eq!(loaded.density, "comfortable");
        assert_eq!(loaded.viewport_backdrop, "outdoor_sky");
        assert_eq!(loaded.left_panel_width, 310.0);
        assert_eq!(loaded.right_panel_width, 340.0);
        assert_eq!(loaded.bottom_panel_height, 280.0);
        assert!(loaded.show_bottom_panel);

        assert!(prefs.set("ui_scale", "3.0").is_err());
        assert!(prefs.set("ui_scale", "NaN").is_err());
        assert!(prefs.set("ui_scale", "0.5").is_err());
        assert!(prefs.set("theme", "neon").is_err());
        assert!(prefs.set("density", "tiny").is_err());
        assert!(prefs.set("viewport_backdrop", "space").is_err());

        // Legacy 5-field JSON loads with new UI defaults intact.
        let legacy = dir.join("legacy.json");
        fs::write(
            &legacy,
            r#"{"units":"si","default_colormap":"viridis","default_live_mode":"poiseuille","default_project_dir":null,"log_verbosity":"info"}"#,
        )
        .unwrap();
        let (leg, warn) = Preferences::load_from(&legacy);
        assert!(warn.is_none());
        assert_eq!(leg.theme, "dark");
        assert_eq!(leg.ui_scale, 1.0);
        assert_eq!(leg.density, "compact");
        assert_eq!(leg.viewport_backdrop, "match_theme");
        assert!(leg.show_left_panel);
        assert!(leg.show_right_panel);
        assert!(!leg.show_bottom_panel);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn save_is_atomic_and_keeps_previous_as_backup() {
        let dir = test_dir("save_is_atomic_and_keeps_previous_as_backup");
        let path = dir.join("preferences.json");
        fs::write(&path, "{corrupt original").unwrap();
        let mut prefs = Preferences::default();
        prefs.set("theme", "light").unwrap();
        prefs.save_to(&path).unwrap();
        let (loaded, warn) = Preferences::load_from(&path);
        assert!(warn.is_none());
        assert_eq!(loaded.theme, "light");
        // The corrupt original survives as .bak instead of being destroyed.
        let bak = dir.join("preferences.json.bak");
        assert_eq!(fs::read_to_string(&bak).unwrap(), "{corrupt original");
        let _ = fs::remove_dir_all(&dir);
    }
}
