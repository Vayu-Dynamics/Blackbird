// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Undo/redo and dirty-state model for inspector edits (Phase 2).
//!
//! Pure, headless-testable: holds bounded snapshots of the scene before
//! each edit, a redo stack cleared by any new edit, and the last saved
//! scene used to answer `is_dirty`. The app records `before` on every
//! accepted edit and restores snapshots on undo/redo; no egui here.

use blackbird_core::CaseScene;

/// Default maximum number of undo steps kept.
pub const DEFAULT_EDIT_HISTORY_LIMIT: usize = 64;

/// Bounded undo/redo stack over whole-scene snapshots.
#[derive(Debug, Clone)]
pub struct EditHistory {
    undo_stack: Vec<CaseScene>,
    redo_stack: Vec<CaseScene>,
    saved: CaseScene,
    limit: usize,
}

impl EditHistory {
    /// New history with the default step limit, remembered as clean.
    pub fn new(initial: CaseScene) -> Self {
        Self::with_limit(initial, DEFAULT_EDIT_HISTORY_LIMIT)
    }

    /// New history with an explicit step limit (at least 1).
    pub fn with_limit(initial: CaseScene, limit: usize) -> Self {
        Self {
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            saved: initial,
            limit: limit.max(1),
        }
    }

    /// Record the scene state *before* an edit that is about to be applied.
    /// Any redo history is discarded because the edit creates a new branch.
    pub fn record_before(&mut self, before: CaseScene) {
        if self.undo_stack.len() == self.limit {
            self.undo_stack.remove(0);
        }
        self.undo_stack.push(before);
        self.redo_stack.clear();
    }

    /// Restore the previous snapshot into `current`. Returns `false` when
    /// there is nothing to undo (leaving `current` untouched).
    pub fn undo(&mut self, current: &mut CaseScene) -> bool {
        let Some(prev) = self.undo_stack.pop() else {
            return false;
        };
        let after = std::mem::replace(current, prev);
        self.redo_stack.push(after);
        true
    }

    /// Re-apply the next redo snapshot into `current`. Returns `false` when
    /// there is nothing to redo (leaving `current` untouched).
    pub fn redo(&mut self, current: &mut CaseScene) -> bool {
        let Some(next) = self.redo_stack.pop() else {
            return false;
        };
        let before = std::mem::replace(current, next);
        if self.undo_stack.len() == self.limit {
            self.undo_stack.remove(0);
        }
        self.undo_stack.push(before);
        true
    }

    /// True when at least one undo step is available.
    pub fn can_undo(&self) -> bool {
        !self.undo_stack.is_empty()
    }

    /// True when at least one redo step is available.
    pub fn can_redo(&self) -> bool {
        !self.redo_stack.is_empty()
    }

    /// Number of available undo steps.
    pub fn undo_len(&self) -> usize {
        self.undo_stack.len()
    }

    /// Number of available redo steps.
    pub fn redo_len(&self) -> usize {
        self.redo_stack.len()
    }

    /// True when `current` differs from the last saved/loaded scene.
    pub fn is_dirty(&self, current: &CaseScene) -> bool {
        &self.saved != current
    }

    /// Remember `current` as the clean (saved/loaded) baseline.
    pub fn mark_saved(&mut self, current: &CaseScene) {
        self.saved = current.clone();
    }

    /// Forget all undo/redo history and treat `current` as clean (used when
    /// a different scene is opened or loaded).
    pub fn reset(&mut self, current: &CaseScene) {
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.saved = current.clone();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scene(alpha: f64) -> CaseScene {
        let mut s: CaseScene = serde_json::from_str(
            &std::fs::read_to_string(
                concat!(
                    env!("CARGO_MANIFEST_DIR"),
                    "/../blackbird-core/templates/first_flight_naca0012.json"
                ),
            )
            .expect("first flight template"),
        )
        .expect("template parses");
        s.operating_point.angle_of_attack_deg = alpha;
        s
    }

    #[test]
    fn undo_and_redo_round_trip_and_dirty_state() {
        let s0 = scene(2.0);
        let mut current = s0.clone();
        let mut h = EditHistory::new(s0.clone());
        assert!(!h.can_undo() && !h.can_redo());
        assert!(!h.is_dirty(&current));

        let before = current.clone();
        current.operating_point.angle_of_attack_deg = 4.0;
        h.record_before(before);
        assert!(h.can_undo() && !h.can_redo());
        assert!(h.is_dirty(&current));

        assert!(h.undo(&mut current));
        assert_eq!(current, s0);
        assert!(!h.is_dirty(&current));
        assert!(h.can_redo());

        assert!(h.redo(&mut current));
        assert_eq!(current.operating_point.angle_of_attack_deg, 4.0);
        assert!(h.is_dirty(&current));
        assert!(!h.can_redo());

        // Nothing further to do.
        assert!(!h.redo(&mut current));
        assert!(h.undo(&mut current));
        assert!(!h.undo(&mut current));
        assert_eq!(current, s0);
    }

    #[test]
    fn a_new_edit_clears_redo_and_mark_saved_clears_dirty() {
        let s0 = scene(2.0);
        let mut current = s0.clone();
        let mut h = EditHistory::new(s0.clone());

        h.record_before(current.clone());
        current.operating_point.angle_of_attack_deg = 4.0;
        assert!(h.undo(&mut current));
        assert!(h.can_redo());

        // New edit from the undone state discards redo.
        h.record_before(current.clone());
        current.operating_point.angle_of_attack_deg = 6.0;
        assert!(!h.can_redo());

        h.mark_saved(&current);
        assert!(!h.is_dirty(&current));
        assert!(h.can_undo());
        h.reset(&current);
        assert!(!h.can_undo() && !h.can_redo());
        assert!(!h.is_dirty(&current));
    }

    #[test]
    fn the_undo_stack_is_bounded() {
        let s0 = scene(0.0);
        let mut current = s0.clone();
        let mut h = EditHistory::with_limit(s0.clone(), 3);
        for a in 1..=5 {
            h.record_before(current.clone());
            current.operating_point.angle_of_attack_deg = a as f64;
        }
        assert_eq!(h.undo_len(), 3);
        // Undo 3 steps lands on alpha 2.0 (the oldest of the 3 kept states).
        assert!(h.undo(&mut current));
        assert!(h.undo(&mut current));
        assert!(h.undo(&mut current));
        assert!(!h.undo(&mut current));
        assert_eq!(current.operating_point.angle_of_attack_deg, 2.0);
    }
}
