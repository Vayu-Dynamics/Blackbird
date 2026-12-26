// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Personalised launcher screen (Kalpajit 2026-12-24 UI loop, priority 1).
//!
//! Profile cards + module tree (MODULE_MAP domains A–G, status chips, red
//! gates stay red) + live summary, over the shared
//! `blackbird_core::LauncherSelection` model — the same `launcher.json`
//! the CLI/MCP/daemon boot from (`--launcher` / `$BLACKBIRD_LAUNCHER`).
//! Toggling a module auto-enables dependencies with the reason shown;
//! MISSING modules are disabled-with-reason, never dead buttons. An agent
//! proposal is shown for human approval and never applied silently.

use blackbird_core::{
    dependencies, LauncherProfile, LauncherProposal, LauncherSelection, ModuleStatus,
    MODULE_REGISTRY,
};

/// Launcher window state.
pub struct LauncherPanel {
    pub selection: LauncherSelection,
    /// Pending agent proposal awaiting human approval, if any.
    pub proposal: Option<LauncherProposal>,
    /// Path the Save button writes `launcher.json` to.
    pub save_path: String,
    /// Last action result / refusal, shown in the footer.
    pub notice: String,
}

impl Default for LauncherPanel {
    fn default() -> Self {
        Self::new()
    }
}

impl LauncherPanel {
    pub fn new() -> Self {
        // Boot from $BLACKBIRD_LAUNCHER when set and valid; a bad file is
        // surfaced in the notice instead of silently ignored.
        let mut notice = String::new();
        let selection = std::env::var_os(blackbird_core::LAUNCHER_ENV_VAR)
            .and_then(|p| {
                let path = std::path::PathBuf::from(p);
                match std::fs::read_to_string(&path)
                    .map_err(|e| e.to_string())
                    .and_then(|t| LauncherSelection::from_json(&t).map_err(|e| e.to_string()))
                {
                    Ok(sel) => Some(sel),
                    Err(e) => {
                        notice = format!("{}: {e}", path.display());
                        None
                    }
                }
            })
            .unwrap_or_else(|| {
                LauncherSelection::from_profile(LauncherProfile::FixedWing)
                    .expect("built-in profile is valid")
            });
        Self {
            selection,
            proposal: None,
            save_path: "launcher.json".to_string(),
            notice,
        }
    }

    fn apply_profile(&mut self, profile: LauncherProfile) {
        match LauncherSelection::from_profile(profile) {
            Ok(sel) => {
                self.selection = sel;
                self.notice = format!("Profile: {}", profile.label());
            }
            Err(e) => self.notice = e.to_string(),
        }
    }

    fn toggle(&mut self, id: &str, on: bool) {
        match self.selection.set_module(id, on) {
            Ok(auto) if !auto.is_empty() => {
                let parts: Vec<String> = auto
                    .iter()
                    .map(|a| format!("{} auto-enabled ({})", a.module_id, a.reason))
                    .collect();
                self.notice = parts.join("; ");
            }
            Ok(_) => self.notice.clear(),
            Err(e) => self.notice = e.to_string(),
        }
    }

    /// Approve the pending agent proposal, if any. Returns the notice
    /// to show/log; `None` when nothing is pending (the caller then
    /// explains the refusal instead of pretending a decision happened).
    /// Shared by the launcher window and the Agent tab so both surfaces
    /// apply a proposal the same way: only on this human decision.
    pub fn approve_proposal(&mut self) -> Option<String> {
        let mut proposal = self.proposal.take()?;
        match proposal.approve() {
            Some(sel) => {
                let notice = format!(
                    "Agent proposal approved: {} profile ({} modules) — {}",
                    sel.profile.label(),
                    sel.enabled_modules.len(),
                    proposal.rationale
                );
                self.selection = sel;
                self.notice = notice.clone();
                Some(notice)
            }
            None => {
                self.notice = "Agent proposal was already decided; nothing applied".into();
                Some(self.notice.clone())
            }
        }
    }

    /// Reject the pending agent proposal, if any (see
    /// [`Self::approve_proposal`]). The selection is untouched.
    pub fn reject_proposal(&mut self) -> Option<String> {
        let mut proposal = self.proposal.take()?;
        proposal.reject();
        let notice = format!(
            "Agent proposal rejected: {} profile — {}",
            proposal.proposed.profile.label(),
            proposal.rationale
        );
        self.notice = notice.clone();
        Some(notice)
    }

    fn save(&mut self) {
        match std::fs::write(&self.save_path, self.selection.to_json()) {
            Ok(()) => {
                self.notice = format!(
                    "Saved {} (selection {}) — boot with --launcher {} or ${}",
                    self.save_path,
                    &self.selection.selection_hash()[..12],
                    self.save_path,
                    blackbird_core::LAUNCHER_ENV_VAR
                );
            }
            Err(e) => self.notice = format!("Saving {} failed: {e}", self.save_path),
        }
    }

    /// Render the launcher window. Returns `Some(notice)` when the user
    /// clicks Launch (selection saved + window closes), for the status bar.
    pub fn show(&mut self, ctx: &egui::Context, open: &mut bool) -> Option<String> {
        let mut launched = None;
        egui::Window::new("Launcher — choose your modules")
            .open(open)
            .default_size([980.0, 640.0])
            .show(ctx, |ui| {
                // Agent proposal: human approves, never silent. The
                // decision goes through approve_proposal/reject_proposal,
                // the same path the Agent tab uses.
                if let Some(proposal) = &self.proposal {
                    let label = format!(
                        "Agent proposes profile {}: {}",
                        proposal.proposed.profile.label(),
                        proposal.rationale
                    );
                    let mut decision = None;
                    ui.group(|ui| {
                        ui.label(label);
                        ui.horizontal(|ui| {
                            if ui.button("Approve").clicked() {
                                decision = Some(true);
                            }
                            if ui.button("Reject").clicked() {
                                decision = Some(false);
                            }
                        });
                    });
                    match decision {
                        Some(true) => {
                            self.approve_proposal();
                        }
                        Some(false) => {
                            self.reject_proposal();
                        }
                        None => {}
                    }
                    ui.separator();
                }

                // Profile cards.
                ui.horizontal_wrapped(|ui| {
                    for profile in LauncherProfile::ALL {
                        let selected = self.selection.profile == profile;
                        let count = LauncherSelection::from_profile(profile)
                            .map(|s| s.enabled_modules.len())
                            .unwrap_or(0);
                        let label = if profile == LauncherProfile::Custom {
                            format!("{}\n{} modules", profile.label(), self.selection.enabled_modules.len())
                        } else {
                            format!("{}\n{} modules", profile.label(), count)
                        };
                        if ui.selectable_label(selected, label).clicked()
                            && profile != LauncherProfile::Custom
                        {
                            self.apply_profile(profile);
                        }
                    }
                });
                if self.selection.profile == LauncherProfile::Rocketry {
                    ui.label(
                        "Rocketry is partial: 2D/3D compressible (C14) is MISSING; \
                         today it is 1D compressible + structures + rigid.",
                    );
                }
                ui.separator();

                ui.columns(2, |cols| {
                    // Module tree grouped by domain.
                    egui::ScrollArea::vertical()
                        .id_salt("launcher-modules")
                        .show(&mut cols[0], |ui| {
                            let mut domain = ' ';
                            for m in MODULE_REGISTRY {
                                if m.domain() != domain {
                                    domain = m.domain();
                                    ui.heading(format!("Domain {domain}"));
                                }
                                ui.horizontal(|ui| {
                                    let mut on = self.selection.is_enabled(m.id);
                                    let missing = m.status == ModuleStatus::Missing;
                                    let resp = ui.add_enabled(
                                        !missing,
                                        egui::Checkbox::new(&mut on, format!("{} {}", m.id, m.name)),
                                    );
                                    if missing {
                                        resp.on_disabled_hover_text(
                                            "MISSING in MODULE_MAP — no code to enable",
                                        );
                                    } else if resp.changed() {
                                        self.toggle(m.id, on);
                                    }
                                    ui.label(m.status.label());
                                    if let Some(gate) = m.red_gate {
                                        ui.colored_label(egui::Color32::RED, gate);
                                    }
                                    ui.label(m.crate_name);
                                });
                                for (dep, reason) in dependencies(m.id) {
                                    if self.selection.is_enabled(m.id) {
                                        ui.indent(m.id, |ui| {
                                            ui.label(format!("needs {dep} — {reason}"));
                                        });
                                    }
                                }
                            }
                        });

                    // Live summary.
                    let sum = self.selection.summary();
                    cols[1].heading("Summary");
                    cols[1].label(format!(
                        "Modules on: {} / {} ({} DONE, {} PARTIAL)",
                        sum.modules_on, sum.modules_total, sum.done_on, sum.partial_on
                    ));
                    if !sum.red_gates_on.is_empty() {
                        cols[1].colored_label(
                            egui::Color32::RED,
                            format!("Red gates on: {}", sum.red_gates_on.join(", ")),
                        );
                    }
                    cols[1].label(format!(
                        "Estimated idle RAM: {:.2} MB (kernel base {:.1} MB measured)",
                        sum.est_idle_ram_mb,
                        blackbird_core::KERNEL_BASE_MB
                    ));
                    cols[1].label(format!("Boot profile: {}", sum.boot_profile));
                    cols[1].label(sum.honest_note);
                    cols[1].separator();
                    cols[1].label("launcher.json path:");
                    cols[1].text_edit_singleline(&mut self.save_path);
                    if cols[1].button("Save selection").clicked() {
                        self.save();
                    }
                    if cols[1].button("Launch Blackbird").clicked() {
                        self.save();
                        launched = Some(format!(
                            "Launcher: {} profile, {} modules, selection {}",
                            self.selection.profile.label(),
                            sum.modules_on,
                            &self.selection.selection_hash()[..12]
                        ));
                    }
                    if cols[1].button("Reset to Fixed-wing").clicked() {
                        self.apply_profile(LauncherProfile::FixedWing);
                    }
                });

                if !self.notice.is_empty() {
                    ui.separator();
                    ui.label(&self.notice);
                }
            });
        if launched.is_some() {
            *open = false;
        }
        launched
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn panel_toggles_close_dependencies_and_refuse_missing() {
        let mut panel = LauncherPanel {
            selection: LauncherSelection::from_profile(LauncherProfile::KernelOnly).unwrap(),
            proposal: None,
            save_path: "launcher.json".into(),
            notice: String::new(),
        };
        panel.toggle("C11", true);
        assert!(panel.selection.is_enabled("B1"));
        assert!(panel.selection.is_enabled("G13"));
        assert!(panel.notice.contains("auto-enabled"), "{}", panel.notice);
        assert!(panel.selection.summary().red_gates_on.iter().any(|g| g.contains("S4")));
        panel.toggle("A13", true);
        assert!(!panel.selection.is_enabled("A13"));
        assert!(panel.notice.contains("MISSING"), "{}", panel.notice);
    }

    fn panel_with_proposal() -> LauncherPanel {
        LauncherPanel {
            selection: LauncherSelection::from_profile(LauncherProfile::KernelOnly).unwrap(),
            proposal: Some(blackbird_core::LauncherProposal::new(
                LauncherSelection::from_profile(LauncherProfile::FixedWing).unwrap(),
                "wing case opened",
            )),
            save_path: "launcher.json".into(),
            notice: String::new(),
        }
    }

    #[test]
    fn proposal_applies_only_on_human_approval() {
        let mut panel = panel_with_proposal();
        // Pending: selection untouched until the decision.
        assert_eq!(panel.selection.profile, LauncherProfile::KernelOnly);
        let notice = panel.approve_proposal().expect("pending proposal");
        assert!(notice.contains("approved"), "{notice}");
        assert_eq!(panel.selection.profile, LauncherProfile::FixedWing);
        assert!(panel.proposal.is_none());
        // Nothing pending: no fake decision.
        assert!(panel.approve_proposal().is_none());
        assert!(panel.reject_proposal().is_none());
    }

    #[test]
    fn rejected_proposal_leaves_the_selection_untouched() {
        let mut panel = panel_with_proposal();
        let before = panel.selection.selection_hash();
        let notice = panel.reject_proposal().expect("pending proposal");
        assert!(notice.contains("rejected"), "{notice}");
        assert_eq!(panel.selection.selection_hash(), before);
        assert!(panel.proposal.is_none());
    }
}
