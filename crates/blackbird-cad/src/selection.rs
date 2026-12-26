// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Picking/selection state with persistent topological names (M2).
//!
//! The viewport picks kernel topology ids; selections must survive a rebuild.
//! A [`SelectionSet`] stores picked items and optional persistent names and
//! resolves those names through a [`NameResolution`] list so a selection
//! follows geometry rather than an opaque kernel id.

use serde::{Deserialize, Serialize};

use crate::document::NameResolution;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SelectionKind {
    Face,
    Edge,
    Vertex,
    Body,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SelectionItem {
    pub kind: SelectionKind,
    pub kernel_id: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub persistent_name: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "outcome", rename_all = "snake_case")]
pub enum SelectionResolution {
    Resolved { kernel_id: String },
    Ambiguous { candidates: Vec<String> },
    Lost { reason: String },
    Unnamed,
}

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SelectionSet {
    #[serde(default)]
    pub items: Vec<SelectionItem>,
}

impl SelectionSet {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    pub fn len(&self) -> usize {
        self.items.len()
    }

    /// `multi = false` replaces the selection; `multi = true` adds an item or
    /// toggles off an already selected kernel entity.
    pub fn select(&mut self, kind: SelectionKind, kernel_id: impl Into<String>, multi: bool) {
        let kernel_id = kernel_id.into();
        if !multi {
            self.items.clear();
            self.items.push(SelectionItem {
                kind,
                kernel_id,
                persistent_name: None,
            });
            return;
        }
        let exists = self
            .items
            .iter()
            .any(|item| item.kind == kind && item.kernel_id == kernel_id);
        if exists {
            self.items
                .retain(|item| !(item.kind == kind && item.kernel_id == kernel_id));
        } else {
            self.items.push(SelectionItem {
                kind,
                kernel_id,
                persistent_name: None,
            });
        }
    }

    pub fn pick_face(&mut self, kernel_id: impl Into<String>, multi: bool) {
        self.select(SelectionKind::Face, kernel_id, multi);
    }

    pub fn clear(&mut self) {
        self.items.clear();
    }

    pub fn deselect_kernel_id(&mut self, kernel_id: &str) -> bool {
        let before = self.items.len();
        self.items.retain(|item| item.kernel_id != kernel_id);
        self.items.len() != before
    }

    /// Assigns a persistent name to the current face selection. Refuses an
    /// empty name, an empty selection or a non-face item by name.
    pub fn assign_name(&mut self, name: &str) -> Result<usize, String> {
        let name = name.trim();
        if name.is_empty() {
            return Err("selection: persistent name must not be empty".into());
        }
        if self.items.is_empty() {
            return Err("selection: nothing is selected to name".into());
        }
        if self
            .items
            .iter()
            .any(|item| item.kind != SelectionKind::Face)
        {
            return Err(
                "selection: only face selections can carry a persistent topological name".into(),
            );
        }
        let count = self.items.len();
        for item in &mut self.items {
            item.persistent_name = Some(name.to_string());
        }
        Ok(count)
    }

    pub fn names(&self) -> Vec<&str> {
        self.items
            .iter()
            .filter_map(|item| item.persistent_name.as_deref())
            .collect()
    }

    /// Resolves every selected item against a rebuild. Named faces follow
    /// their persistent name: `Resolved` updates `kernel_id`; `Ambiguous` and
    /// `Lost` keep the item (and its name) so the caller can show it as stale
    /// rather than silently dropping or rebinding the selection.
    pub fn resolve_after_rebuild(
        &mut self,
        resolutions: &[NameResolution],
    ) -> Vec<SelectionResolution> {
        let mut out = Vec::with_capacity(self.items.len());
        for item in &mut self.items {
            let Some(name) = item.persistent_name.clone() else {
                out.push(SelectionResolution::Unnamed);
                continue;
            };
            let found = resolutions.iter().find(|resolution| match resolution {
                NameResolution::Resolved { name: n, .. }
                | NameResolution::Ambiguous { name: n, .. }
                | NameResolution::Lost { name: n, .. } => *n == name,
            });
            match found {
                Some(NameResolution::Resolved { rebuild_id, .. }) => {
                    item.kernel_id = rebuild_id.clone();
                    out.push(SelectionResolution::Resolved {
                        kernel_id: rebuild_id.clone(),
                    });
                }
                Some(NameResolution::Ambiguous { candidates, .. }) => {
                    out.push(SelectionResolution::Ambiguous {
                        candidates: candidates.clone(),
                    });
                }
                Some(NameResolution::Lost { reason, .. }) => {
                    out.push(SelectionResolution::Lost {
                        reason: reason.clone(),
                    });
                }
                None => out.push(SelectionResolution::Lost {
                    reason: format!(
                        "no rebuild resolution was recorded for persistent name '{name}'"
                    ),
                }),
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn single_and_multi_selection_behavior() {
        let mut set = SelectionSet::new();
        assert!(set.is_empty());
        set.pick_face("Face1", false);
        set.pick_face("Face2", false);
        assert_eq!(set.len(), 1);
        assert_eq!(set.items[0].kernel_id, "Face2");

        set.pick_face("Face3", true);
        assert_eq!(set.len(), 2);
        set.pick_face("Face3", true);
        assert_eq!(set.len(), 1);
        assert_eq!(set.items[0].kernel_id, "Face2");

        assert!(set.deselect_kernel_id("Face2"));
        assert!(set.is_empty());
        assert!(!set.deselect_kernel_id("Face2"));
    }

    #[test]
    fn naming_requires_face_selection_and_non_empty_name() {
        let mut set = SelectionSet::new();
        assert!(set.assign_name("top").is_err());
        set.select(SelectionKind::Edge, "Edge1", false);
        let err = set.assign_name("edge_a").unwrap_err();
        assert!(err.contains("face selections"));
        set.pick_face("Face1", false);
        assert!(set.assign_name("  ").is_err());
        assert_eq!(set.assign_name("top").unwrap(), 1);
        assert_eq!(set.names(), vec!["top"]);
    }

    #[test]
    fn named_selection_follows_the_name_across_a_rebuild() {
        let mut set = SelectionSet::new();
        set.pick_face("Face1", false);
        set.assign_name("top").unwrap();
        let resolutions = vec![NameResolution::Resolved {
            name: "top".into(),
            rebuild_id: "Face99".into(),
            score: 0.0,
        }];
        let report = set.resolve_after_rebuild(&resolutions);
        assert_eq!(
            report,
            vec![SelectionResolution::Resolved {
                kernel_id: "Face99".into()
            }]
        );
        assert_eq!(set.items[0].kernel_id, "Face99");
        assert_eq!(set.items[0].persistent_name.as_deref(), Some("top"));
    }

    #[test]
    fn lost_and_ambiguous_selections_are_reported_and_kept() {
        let mut set = SelectionSet::new();
        set.pick_face("Face1", false);
        set.assign_name("top").unwrap();
        set.select(SelectionKind::Body, "Body1", true);
        assert_eq!(set.len(), 2);

        let lost = vec![NameResolution::Lost {
            name: "top".into(),
            reason: "removed".into(),
        }];
        let report = set.resolve_after_rebuild(&lost);
        assert_eq!(
            report[0],
            SelectionResolution::Lost {
                reason: "removed".into()
            }
        );
        assert_eq!(report[1], SelectionResolution::Unnamed);
        assert_eq!(set.len(), 2);
        assert_eq!(set.items[0].kernel_id, "Face1");

        let ambiguous = vec![NameResolution::Ambiguous {
            name: "top".into(),
            candidates: vec!["A".into(), "B".into()],
        }];
        let report = set.resolve_after_rebuild(&ambiguous);
        assert!(matches!(
            &report[0],
            SelectionResolution::Ambiguous { candidates }
                if candidates == &vec!["A".to_string(), "B".to_string()]
        ));
    }

    #[test]
    fn selection_set_round_trips_through_json() {
        let mut set = SelectionSet::new();
        set.pick_face("Face1", false);
        set.assign_name("top").unwrap();
        let json = serde_json::to_string(&set).unwrap();
        let back: SelectionSet = serde_json::from_str(&json).unwrap();
        assert_eq!(back, set);
    }
}
