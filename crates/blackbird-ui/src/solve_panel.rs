// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Solve-current-scene + agent-panel state (UI loop slice F).
//!
//! The UI still holds no solver logic: [`solve_current_scene`] is a thin
//! call into the one run path every adapter shares
//! (`blackbird_solvers::run_scene` — preflight first, receipt out), and
//! shapes the output for the results panels. A refused scene comes back
//! as a named refusal string for the UI to show verbatim; no coefficient
//! is invented, floored, or carried over from an earlier run.
//!
//! [`ActionLog`] is the agent panel's real record: every registry action
//! the shell dispatches (menu, toolbar, palette, shortcut, agent-panel
//! button) is appended here, so the panel shows what actually happened
//! in this session instead of a placeholder session description.

use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::time::Instant;

use blackbird_core::{CaseScene, LauncherProposal, LauncherSelection};

use crate::run_file::{saved_run_from_value, SavedRun};

/// One finished solve of the current scene, shaped for display.
#[derive(Debug, Clone)]
pub struct SolveOutcome {
    /// Receipt + Cp surface, in the same shape a saved run file gives
    /// the results/Cp panels (`run_file::saved_run_from_value`).
    pub run: SavedRun,
    /// The scene that was solved (the receipt's hash is its hash).
    pub scene: CaseScene,
    /// Folder relative paths in the scene resolved against.
    pub base_dir: PathBuf,
    /// Solver residual where the solver tracks one; `0.0` = not tracked
    /// (the `run_scene` contract — never presented as a measurement).
    pub residual: f64,
    /// Measured wall time of the `run_scene` call.
    pub wall_ms: f64,
    /// Honesty notes the results carried (`*_note` string values), so a
    /// wing-only VLM over a full assembly says so beside its numbers.
    pub notes: Vec<String>,
}

impl SolveOutcome {
    /// Headline lines for the Residuals tab / status bar. Coefficients
    /// are the receipt's own; a solver that computes no aero headline
    /// (rigid, LBM channel, structures) is named as such instead of
    /// printing its zeroed headline as a measurement.
    pub fn headline_lines(&self) -> Vec<String> {
        let r = &self.run.receipt;
        let h = &r.headline_coefficients;
        let mut lines = vec![format!(
            "Solved '{}' with {} in {:.1} ms (run {}, scene {}…)",
            self.scene.case_name,
            r.solver,
            self.wall_ms,
            r.run_id,
            &r.scene_hash[..r.scene_hash.len().min(12)],
        )];
        if h.cl == 0.0 && h.cd == 0.0 && h.cm == 0.0 && !h.attached_flow {
            lines.push(format!(
                "{} computes no aero headline coefficients; cl/cd/cm stay 0.0 by contract, \
                 not by measurement. See its results notes below.",
                r.solver
            ));
        } else {
            lines.push(format!(
                "Cl={:.4}  Cd={:.5}  Cm={:.4}  attached_flow={}",
                h.cl, h.cd, h.cm, h.attached_flow
            ));
        }
        if self.residual != 0.0 {
            lines.push(format!("Residual: {:.3e}", self.residual));
        }
        lines.extend(self.notes.iter().cloned());
        lines
    }
}

/// Run the current scene through `blackbird_solvers::run_scene`.
///
/// `base_dir` resolves relative paths in the scene (UIUC `.dat`,
/// materials) exactly as the CLI resolves them from the case folder.
/// Errors are returned as one named refusal line — the solver name plus
/// the run path's own diagnostic (preflight blocker code, bad field,
/// Mach limit, …) — for the UI to show instead of numbers.
pub fn solve_current_scene(scene: &CaseScene, base_dir: &Path) -> Result<SolveOutcome, String> {
    let t0 = Instant::now();
    let out = blackbird_solvers::run_scene(scene, base_dir).map_err(|e| {
        format!(
            "Solve refused for '{}' ({}): {e}",
            scene.case_name,
            scene.solver.name()
        )
    })?;
    let wall_ms = t0.elapsed().as_secs_f64() * 1000.0;
    // run_scene already refuses a non-finite headline; this guard keeps
    // the UI honest if that contract ever changes under it.
    let h = &out.receipt.headline_coefficients;
    if !h.cl.is_finite() || !h.cd.is_finite() || !h.cm.is_finite() {
        return Err(format!(
            "Solve refused for '{}' ({}): non_finite_headline cl={} cd={} cm={}",
            scene.case_name,
            scene.solver.name(),
            h.cl,
            h.cd,
            h.cm
        ));
    }
    let mut notes: Vec<String> = out
        .results
        .as_object()
        .map(|obj| {
            let mut rows: Vec<(&String, &str)> = obj
                .iter()
                .filter(|(k, _)| k.contains("note"))
                .filter_map(|(k, v)| v.as_str().map(|s| (k, s)))
                .collect();
            rows.sort_by(|a, b| a.0.cmp(b.0));
            rows.into_iter().map(|(k, s)| format!("{k}: {s}")).collect()
        })
        .unwrap_or_default();
    notes.dedup();
    let value = serde_json::json!({
        "receipt": serde_json::to_value(&out.receipt)
            .map_err(|e| format!("Solve of '{}' produced an unserializable receipt: {e}", scene.case_name))?,
        "results": out.results,
    });
    let run = saved_run_from_value(
        format!("UI solve of '{}' ({})", scene.case_name, out.receipt.solver),
        &value,
    )
    .map_err(|e| {
        format!(
            "Solve of '{}' produced an unusable run record: {e}",
            scene.case_name
        )
    })?;
    Ok(SolveOutcome {
        run,
        scene: scene.clone(),
        base_dir: base_dir.to_path_buf(),
        residual: out.residual,
        wall_ms,
        notes,
    })
}

/// One dispatched action, as the agent panel lists it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ActionEntry {
    /// Monotonic sequence number within the session (1-based).
    pub seq: u64,
    /// Registry label (or the panel button's own name).
    pub label: String,
    /// What it did / why it refused, when the dispatcher knows.
    pub detail: String,
}

impl ActionEntry {
    pub fn line(&self) -> String {
        if self.detail.is_empty() {
            format!("#{} {}", self.seq, self.label)
        } else {
            format!("#{} {} — {}", self.seq, self.label, self.detail)
        }
    }
}

/// Bounded in-session action log. Oldest entries drop past the cap;
/// sequence numbers keep rising so a dropped prefix is visible as a
/// gap, never silently renumbered.
#[derive(Debug, Clone)]
pub struct ActionLog {
    entries: VecDeque<ActionEntry>,
    next_seq: u64,
    cap: usize,
}

/// Entries kept in the agent panel's log.
pub const ACTION_LOG_CAP: usize = 200;

impl Default for ActionLog {
    fn default() -> Self {
        Self::new()
    }
}

impl ActionLog {
    pub fn new() -> Self {
        Self {
            entries: VecDeque::new(),
            next_seq: 1,
            cap: ACTION_LOG_CAP,
        }
    }

    pub fn record(&mut self, label: impl Into<String>, detail: impl Into<String>) {
        let entry = ActionEntry {
            seq: self.next_seq,
            label: label.into(),
            detail: detail.into(),
        };
        self.next_seq += 1;
        self.entries.push_back(entry);
        while self.entries.len() > self.cap {
            self.entries.pop_front();
        }
    }

    pub fn clear(&mut self) {
        self.entries.clear();
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Entries newest-first, the order the panel lists them.
    pub fn newest_first(&self) -> impl Iterator<Item = &ActionEntry> {
        self.entries.iter().rev()
    }
}

/// The agent panel's summary lines: launcher selection actually in
/// force, any pending agent proposal awaiting a human decision, and
/// the last solve. Pure formatting over real state — the panel adds
/// the buttons (approve/reject, solve, open launcher, clear log).
pub fn agent_summary_lines(
    selection: &LauncherSelection,
    proposal: Option<&LauncherProposal>,
    last_solve: Option<&SolveOutcome>,
    solve_status: &str,
) -> Vec<String> {
    let sum = selection.summary();
    let mut lines = vec![
        format!(
            "Launcher: {} profile, {} / {} modules on ({} DONE, {} PARTIAL), selection {}…",
            selection.profile.label(),
            sum.modules_on,
            sum.modules_total,
            sum.done_on,
            sum.partial_on,
            &selection.selection_hash()[..12],
        ),
        format!("Enabled: {}", selection.enabled_modules.join(", ")),
        format!(
            "Estimated idle RAM {:.2} MB — {}",
            sum.est_idle_ram_mb, sum.honest_note
        ),
    ];
    if !sum.red_gates_on.is_empty() {
        lines.push(format!(
            "Red gates on (still red): {}",
            sum.red_gates_on.join(", ")
        ));
    }
    match proposal {
        Some(p) => lines.push(format!(
            "Agent proposal PENDING: profile {} — {} (approve or reject below; \
             nothing is applied until a human decides)",
            p.proposed.profile.label(),
            p.rationale
        )),
        None => lines.push(
            "Agent proposal: none pending. An agent proposes via launcher.json / MCP; \
             it is applied only on human approval here or in the Launcher."
                .to_string(),
        ),
    }
    if !solve_status.is_empty() {
        lines.push(format!("Solve: {solve_status}"));
    } else if let Some(outcome) = last_solve {
        lines.extend(outcome.headline_lines());
    } else {
        lines.push(
            "Solve: nothing solved this session yet — Solve Current Scene runs the \
             scene's own solver through run_scene."
                .to_string(),
        );
    }
    lines
}

#[cfg(test)]
mod tests {
    use super::*;
    use blackbird_core::{LauncherProfile, ProposalState};

    fn vlm_wing_scene() -> CaseScene {
        CaseScene::from_json_str(
            r#"{"schema_version":"0.1.0","case_name":"ui_solve_wing",
                "operating_point":{"angle_of_attack_deg":4.0,"reynolds_number":1000000.0},
                "solver":{"kind":"vlm","wing":{"span_m":10.0,"root_chord_m":1.5,
                  "tip_chord_m":1.0,"n_span":16,"n_chord":4}}}"#,
        )
        .expect("valid VLM scene")
    }

    #[test]
    fn solve_dispatch_on_a_sample_wing_returns_finite_plausible_coefficients() {
        let outcome =
            solve_current_scene(&vlm_wing_scene(), Path::new(".")).expect("sample wing solves");
        let h = &outcome.run.receipt.headline_coefficients;
        assert_eq!(outcome.run.receipt.solver, "vlm");
        assert!(h.cl.is_finite() && h.cd.is_finite() && h.cm.is_finite());
        // AR = b^2/S = 100/12.5 = 8; alpha 4 deg => Cl ~ 0.35-0.45,
        // induced Cd ~ Cl^2/(pi*AR*e) ~ 0.006. Wide, physical bounds.
        assert!((0.2..0.7).contains(&h.cl), "Cl {} implausible", h.cl);
        assert!((0.0..0.05).contains(&h.cd), "Cd {} implausible", h.cd);
        assert!(outcome.wall_ms >= 0.0);
        let lines = outcome.headline_lines();
        assert!(lines[0].contains("ui_solve_wing"), "{lines:?}");
        assert!(lines.iter().any(|l| l.contains("Cl=")), "{lines:?}");
        // The receipt is bound to the scene that was solved.
        assert_eq!(
            outcome.run.receipt.scene_hash,
            vlm_wing_scene().canonical_hash().unwrap()
        );
    }

    #[test]
    fn solve_dispatch_on_the_panel_scene_carries_cp_for_the_results_panel() {
        let scene = CaseScene::from_json_str(
            r#"{"schema_version":"0.1.0","case_name":"ui_solve_panel",
                "airfoil":{"kind":"naca4","code":"0012"},
                "solver":{"kind":"panel2d"},
                "operating_point":{"angle_of_attack_deg":4.0,"reynolds_number":1000000.0}}"#,
        )
        .expect("valid panel scene");
        let outcome = solve_current_scene(&scene, Path::new(".")).expect("panel solves");
        let h = &outcome.run.receipt.headline_coefficients;
        assert!((0.3..0.6).contains(&h.cl), "Cl {} implausible", h.cl);
        assert!(
            !outcome.run.cp_surface.is_empty(),
            "panel solve must feed the Cp plot"
        );
        assert_eq!(outcome.run.alpha_deg, Some(4.0));
    }

    #[test]
    fn solve_error_path_refuses_by_name_with_no_numbers() {
        // Mach past the VLM formulation limit: refused, named, no outcome.
        let mut scene = vlm_wing_scene();
        scene.operating_point.mach = 0.95;
        let err =
            solve_current_scene(&scene, Path::new(".")).expect_err("Mach 0.95 VLM must refuse");
        assert!(err.contains("Solve refused"), "{err}");
        assert!(err.contains("ui_solve_wing"), "{err}");
        assert!(err.contains("vlm"), "{err}");
        assert!(
            !err.contains("Cl="),
            "refusal carries no coefficients: {err}"
        );
    }

    #[test]
    fn action_log_is_bounded_ordered_and_clearable() {
        let mut log = ActionLog::new();
        assert!(log.is_empty());
        for i in 0..(ACTION_LOG_CAP + 5) {
            log.record(format!("Action {i}"), "");
        }
        assert_eq!(log.len(), ACTION_LOG_CAP);
        let newest: Vec<&ActionEntry> = log.newest_first().collect();
        assert_eq!(newest[0].seq, (ACTION_LOG_CAP + 5) as u64);
        // The dropped prefix shows as a sequence gap, not renumbering.
        assert_eq!(newest[newest.len() - 1].seq, 6);
        log.record("Solve Current Scene", "Cl=0.4000");
        assert_eq!(
            log.newest_first().next().unwrap().line(),
            format!("#{} Solve Current Scene — Cl=0.4000", ACTION_LOG_CAP + 6)
        );
        log.clear();
        assert!(log.is_empty());
    }

    #[test]
    fn agent_summary_names_selection_proposal_and_solve_state() {
        let selection = LauncherSelection::from_profile(LauncherProfile::FixedWing).unwrap();
        let log = ActionLog::new();
        let _ = &log;
        let lines = agent_summary_lines(&selection, None, None, "");
        assert!(lines[0].contains("Fixed-wing"), "{lines:?}");
        assert!(lines.iter().any(|l| l.starts_with("Enabled:")), "{lines:?}");
        assert!(
            lines.iter().any(|l| l.contains("none pending")),
            "{lines:?}"
        );
        assert!(
            lines.iter().any(|l| l.contains("nothing solved")),
            "{lines:?}"
        );

        let proposal = LauncherProposal::new(
            LauncherSelection::from_profile(LauncherProfile::Rocketry).unwrap(),
            "rocket case opened",
        );
        assert_eq!(proposal.state, ProposalState::Pending);
        let lines = agent_summary_lines(&selection, Some(&proposal), None, "Solving…");
        assert!(
            lines
                .iter()
                .any(|l| l.contains("PENDING") && l.contains("rocket case opened")),
            "{lines:?}"
        );
        assert!(lines.iter().any(|l| l.contains("Solving…")), "{lines:?}");
    }
}
