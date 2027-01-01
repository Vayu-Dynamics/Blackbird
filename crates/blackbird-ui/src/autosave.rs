// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Autosave journal for the scene/project document (critique P1-2 slice).
//!
//! While the scene is dirty the app periodically writes the current
//! project to a journal file in the app-data directory (beside
//! `preferences.json`), using the same atomic `Project::save` as a
//! manual save. A crash or accidental close therefore loses at most
//! one interval of edits, and the next launch can offer recovery.
//! The journal is cleared on manual save, on opening another project,
//! and when the user discards recovery. CAD/sketch documents are not
//! journaled yet; the close prompt labels that honestly.

use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use blackbird_core::{Preferences, Project};

/// Minimum spacing between journal writes after the first dirty write.
pub const AUTOSAVE_INTERVAL: Duration = Duration::from_secs(30);

/// What one journal tick did.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AutosaveOutcome {
    /// Scene is clean; nothing to protect (own journal cleared if any).
    Clean,
    /// Dirty, but the debounce interval has not elapsed.
    NotDue,
    /// Dirty and due, but the scene hash matches the last journal write.
    Unchanged,
    /// Journal written.
    Written,
}

/// Debounced, hash-deduped autosave journal for one project document.
#[derive(Debug, Clone)]
pub struct AutosaveJournal {
    path: PathBuf,
    interval: Duration,
    last_write: Option<Instant>,
    last_hash: Option<String>,
    wrote_this_session: bool,
}

impl AutosaveJournal {
    pub fn new(path: PathBuf) -> Self {
        Self::with_interval(path, AUTOSAVE_INTERVAL)
    }

    pub fn with_interval(path: PathBuf, interval: Duration) -> Self {
        Self {
            path,
            interval,
            last_write: None,
            last_hash: None,
            wrote_this_session: false,
        }
    }

    /// Journal path in the app-data directory, beside preferences.
    pub fn default_path() -> PathBuf {
        Preferences::path()
            .parent()
            .map(|dir| dir.join("autosave-project.json"))
            .unwrap_or_else(|| PathBuf::from("autosave-project.json"))
    }

    /// True after this session wrote a journal (clean-revert cleanup
    /// is only needed then; avoids per-frame work when clean).
    pub fn wrote_this_session(&self) -> bool {
        self.wrote_this_session
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    /// True when a journal from a previous (crashed/closed) session
    /// exists and parses as a valid project. A corrupt journal is
    /// reported by name so the caller can offer discard, not silently
    /// ignored or silently trusted.
    pub fn pending_recovery(&self) -> Option<Result<PathBuf, String>> {
        if !self.path.exists() {
            return None;
        }
        Some(
            Project::load_with_recovery(&self.path)
                .map(|_| self.path.clone())
                .map_err(|e| {
                    format!(
                        "autosave journal '{}' is unreadable: {e}",
                        self.path.display()
                    )
                }),
        )
    }

    /// One tick from the UI loop. Writes only when dirty, due, and the
    /// scene actually changed since the last journal write. The first
    /// dirty write is immediate so a crash right after an edit still
    /// recovers it; later writes are debounced by the interval.
    pub fn tick(
        &mut self,
        project: &Project,
        dirty: bool,
        now: Instant,
    ) -> Result<AutosaveOutcome, String> {
        if !dirty {
            // Reverted to the saved state: our own journal is stale.
            // Never delete a previous session's journal here — recovery
            // must be decided by the user first.
            if self.wrote_this_session {
                self.clear()?;
            }
            return Ok(AutosaveOutcome::Clean);
        }
        if let Some(last) = self.last_write {
            if now.duration_since(last) < self.interval {
                return Ok(AutosaveOutcome::NotDue);
            }
        }
        let hash = project
            .scene_hash()
            .map_err(|e| format!("autosave scene hash failed: {e}"))?;
        if self.last_hash.as_deref() == Some(hash.as_str()) {
            return Ok(AutosaveOutcome::Unchanged);
        }
        project
            .save(&self.path)
            .map_err(|e| format!("autosave to '{}' failed: {e}", self.path.display()))?;
        self.last_write = Some(now);
        self.last_hash = Some(hash);
        self.wrote_this_session = true;
        Ok(AutosaveOutcome::Written)
    }

    /// Remove the journal (and its rolling backup). Missing files are
    /// fine; other failures are named.
    pub fn clear(&mut self) -> Result<(), String> {
        for path in [self.path.clone(), Project::backup_path(&self.path)] {
            match std::fs::remove_file(&path) {
                Ok(()) => {}
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                Err(e) => {
                    return Err(format!(
                        "could not remove autosave journal '{}': {e}",
                        path.display()
                    ));
                }
            }
        }
        self.last_write = None;
        self.last_hash = None;
        self.wrote_this_session = false;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use blackbird_core::CaseScene;

    fn project(alpha: f64) -> Project {
        let mut scene: CaseScene = serde_json::from_str(
            &std::fs::read_to_string(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../blackbird-core/templates/first_flight_naca0012.json"
            ))
            .expect("first flight template"),
        )
        .expect("template parses");
        scene.operating_point.angle_of_attack_deg = alpha;
        Project::new(&scene.case_name.clone(), scene)
    }

    fn temp_journal(name: &str) -> AutosaveJournal {
        let dir = std::env::temp_dir().join(format!(
            "blackbird-autosave-test-{}-{name}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        AutosaveJournal::with_interval(
            dir.join("autosave-project.json"),
            Duration::from_secs(30),
        )
    }

    #[test]
    fn dirty_write_is_immediate_debounced_and_deduped() {
        let mut journal = temp_journal("debounce");
        let t0 = Instant::now();
        assert_eq!(
            journal.tick(&project(4.0), true, t0).unwrap(),
            AutosaveOutcome::Written
        );
        assert!(journal.path().exists());
        // Inside the interval: no rewrite even though the scene changed.
        assert_eq!(
            journal
                .tick(&project(5.0), true, t0 + Duration::from_secs(5))
                .unwrap(),
            AutosaveOutcome::NotDue
        );
        // After the interval, an unchanged scene is not rewritten.
        assert_eq!(
            journal
                .tick(&project(4.0), true, t0 + Duration::from_secs(31))
                .unwrap(),
            AutosaveOutcome::Unchanged
        );
        // After the interval, a changed scene is journaled.
        assert_eq!(
            journal
                .tick(&project(5.0), true, t0 + Duration::from_secs(31))
                .unwrap(),
            AutosaveOutcome::Written
        );
        let recovered = Project::load(journal.path()).unwrap().project;
        assert_eq!(recovered.scene.operating_point.angle_of_attack_deg, 5.0);
    }

    #[test]
    fn clean_revert_clears_own_journal_but_not_previous_sessions() {
        let mut journal = temp_journal("clean");
        let t0 = Instant::now();
        journal.tick(&project(4.0), true, t0).unwrap();
        assert_eq!(
            journal.tick(&project(4.0), false, t0).unwrap(),
            AutosaveOutcome::Clean
        );
        assert!(!journal.path().exists(), "own journal cleared on revert");

        // A journal this session did not write survives a clean tick:
        // recovery is the user's decision, not the tick's.
        project(6.0).save(journal.path()).unwrap();
        let mut fresh = AutosaveJournal::with_interval(
            journal.path().to_path_buf(),
            Duration::from_secs(30),
        );
        assert_eq!(
            fresh.tick(&project(4.0), false, t0).unwrap(),
            AutosaveOutcome::Clean
        );
        assert!(journal.path().exists());
        assert!(matches!(
            fresh.pending_recovery(),
            Some(Ok(path)) if path == journal.path()
        ));
        fresh.clear().unwrap();
        assert!(fresh.pending_recovery().is_none());
    }

    #[test]
    fn corrupt_journal_is_named_not_trusted() {
        let mut journal = temp_journal("corrupt");
        std::fs::create_dir_all(journal.path().parent().unwrap()).unwrap();
        std::fs::write(journal.path(), "{ not json").unwrap();
        match journal.pending_recovery() {
            Some(Err(message)) => assert!(message.contains("unreadable"), "{message}"),
            other => panic!("expected named corrupt-journal error, got {other:?}"),
        }
        journal.clear().unwrap();
        assert!(journal.pending_recovery().is_none());
    }
}
