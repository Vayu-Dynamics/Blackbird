// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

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

/// Returns the default OS-appropriate path for `launcher.json` so users never
/// scatter config files in arbitrary working directories.
pub fn default_launcher_path() -> String {
    #[cfg(windows)]
    if let Ok(appdata) = std::env::var("APPDATA") {
        if !appdata.trim().is_empty() {
            return format!("{appdata}\\Blackbird\\launcher.json");
        }
    }
    #[cfg(not(windows))]
    {
        if let Ok(xdg) = std::env::var("XDG_CONFIG_HOME") {
            if !xdg.trim().is_empty() {
                return format!("{xdg}/blackbird/launcher.json");
            }
        }
        if let Ok(home) = std::env::var("HOME") {
            if !home.trim().is_empty() {
                return format!("{home}/.config/blackbird/launcher.json");
            }
        }
    }
    "launcher.json".to_string()
}

use blackbird_core::doctor::{probe_external_tools_with_kernel, ToolCheck};

/// Runs the cross-platform external tool probe (called off the UI thread).
pub fn probe_external_tools() -> Vec<ToolCheck> {
    let kernel_path = blackbird_cad::kernel::discover_external_kernel()
        .map(|k| k.config().program.clone());
    probe_external_tools_with_kernel(kernel_path)
}

/// Launcher window state.
pub struct LauncherPanel {
    pub selection: LauncherSelection,
    /// Pending agent proposal awaiting human approval, if any.
    pub proposal: Option<LauncherProposal>,
    /// Path the Save button writes `launcher.json` to.
    pub save_path: String,
    /// Last action result / refusal, shown in the footer.
    pub notice: String,
    /// Cached external tool probe results populated on a background thread.
    tools: Option<Vec<ToolCheck>>,
    /// In-flight background probe receiver, if running.
    tools_rx: Option<std::sync::mpsc::Receiver<Vec<ToolCheck>>>,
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
            save_path: default_launcher_path(),
            notice,
            tools: None,
            tools_rx: None,
        }
    }

    fn start_tool_probe(&mut self) {
        let (tx, rx) = std::sync::mpsc::channel();
        self.tools_rx = Some(rx);
        std::thread::spawn(move || {
            let _ = tx.send(probe_external_tools());
        });
    }

    fn poll_tool_probe(&mut self) {
        if let Some(rx) = &self.tools_rx {
            if let Ok(results) = rx.try_recv() {
                self.tools = Some(results);
                self.tools_rx = None;
            }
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

    /// Persist the selection atomically (shared temp+sync+rename with a
    /// `.bak` of the previous file). Returns the notice on success and
    /// the refusal on failure; `self.notice` mirrors either, so a caller
    /// that closes the window can never discard a failed save.
    pub fn save(&mut self) -> Result<String, String> {
        let path = self.save_path.trim().to_string();
        let result = if path.is_empty() {
            Err("launcher_save_path_empty: enter a launcher.json path before saving".to_string())
        } else {
            blackbird_core::io::atomic_write_bytes_with_backup(
                std::path::Path::new(&path),
                self.selection.to_json().as_bytes(),
            )
            .map(|()| {
                format!(
                    "Saved {} (selection {}) — applies on next launch with --launcher {} or ${}; this session is unchanged",
                    path,
                    &self.selection.selection_hash()[..12],
                    path,
                    blackbird_core::LAUNCHER_ENV_VAR
                )
            })
            .map_err(|e| format!("Saving {path} failed: {e} — selection not saved"))
        };
        match &result {
            Ok(notice) | Err(notice) => self.notice = notice.clone(),
        }
        result
    }

    /// "Launch" from inside an already-running GUI cannot re-gate this
    /// session, so it is honestly save-for-next-launch: `Ok(notice)`
    /// only when the file actually persisted (the caller may then
    /// close), `Err(notice)` when it did not (the caller must keep the
    /// window open so the failure is seen and can be fixed).
    pub fn save_for_next_launch(&mut self) -> Result<String, String> {
        self.save().map(|_| {
            format!(
                "Launcher: {} profile, {} modules, selection {} saved to {} — applies on next launch; this session is unchanged",
                self.selection.profile.label(),
                self.selection.enabled_modules.len(),
                &self.selection.selection_hash()[..12],
                self.save_path.trim()
            )
        })
    }

    /// Profile-card click. Custom is not a preset, so clicking it must
    /// explain itself in the notice (rendered directly under the cards)
    /// instead of silently doing nothing; the selection is unchanged.
    pub fn click_profile(&mut self, profile: LauncherProfile) {
        if profile == LauncherProfile::Custom {
            self.notice =
                "Custom is not a preset: toggle modules below and the profile becomes Custom"
                    .into();
        } else {
            self.apply_profile(profile);
        }
    }

    /// Render the launcher window. Returns `Some(notice)` only when the
    /// selection was saved for the next launch and the window closes,
    /// for the status bar. A failed save keeps the window open.
    pub fn show(
        &mut self,
        ctx: &egui::Context,
        open: &mut bool,
        tokens: &crate::design::Tokens,
    ) -> Option<String> {
        let mut launched = None;
        egui::Window::new("Launcher — choose your modules")
            .open(open)
            .default_size([980.0, 640.0])
            .order(egui::Order::Foreground)
            .fade_in(false)
            .frame(
                egui::Frame::window(&ctx.global_style())
                    .fill(tokens.bg_elevated)
                    .stroke(egui::Stroke::new(1.0, tokens.border_strong))
                    .shadow(tokens.window_shadow()),
            )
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
                        if ui.selectable_label(selected, label).clicked() {
                            self.click_profile(profile);
                        }
                    }
                });
                // Notice directly under the profile cards, where the user
                // clicked. It used to render after the two columns, below
                // the unbounded module scroll area, so the Custom-profile
                // explanation (and save failures) were off-view live.
                if !self.notice.is_empty() {
                    ui.colored_label(
                        egui::Color32::from_rgb(220, 190, 110),
                        egui::RichText::new(&self.notice).strong(),
                    );
                }
                if self.selection.profile == LauncherProfile::Rocketry {
                    ui.label(
                        "Rocketry is partial: 2D/3D compressible (C14) is PARTIAL; \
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
                    cols[1].label("Selection applies on next launch; this session is unchanged.");
                    if cols[1].button("Save selection").clicked() {
                        let _ = self.save();
                    }
                    if cols[1]
                        .button("Save for next launch & close")
                        .on_hover_text("Writes launcher.json atomically, then closes. On failure the window stays open with the reason.")
                        .clicked()
                    {
                        // Only a persisted selection may close the window;
                        // on failure self.notice carries the reason.
                        if let Ok(notice) = self.save_for_next_launch() {
                            launched = Some(notice);
                        }
                    }
                    if cols[1].button("Reset to Fixed-wing").clicked() {
                        self.apply_profile(LauncherProfile::FixedWing);
                    }
                    cols[1].separator();
                    cols[1].heading("External Tools Doctor");
                    self.poll_tool_probe();
                    if self.tools.is_none() && self.tools_rx.is_none() {
                        self.start_tool_probe();
                    }
                    if let Some(tools) = &self.tools {
                        for t in tools.iter() {
                            cols[1].horizontal(|ui| {
                                if t.available {
                                    ui.colored_label(egui::Color32::from_rgb(76, 175, 80), "OK");
                                    ui.label(t.name);
                                } else {
                                    ui.colored_label(egui::Color32::from_gray(150), "--");
                                    ui.label(format!("{} ({})", t.name, t.install_hint));
                                }
                            });
                        }
                    } else {
                        cols[1].label("Checking external tools in background...");
                    }
                    if cols[1].small_button("Re-check tools").clicked() {
                        self.tools = None;
                        self.start_tool_probe();
                    }
                });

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
            save_path: default_launcher_path(),
            notice: String::new(),
            tools: None,
            tools_rx: None,
        };
        panel.toggle("C11", true);
        assert!(panel.selection.is_enabled("B1"));
        assert!(panel.selection.is_enabled("G13"));
        assert!(panel.notice.contains("auto-enabled"), "{}", panel.notice);
        assert!(panel.selection.summary().red_gates_on.iter().any(|g| g.contains("S4")));
        panel.toggle("B4", true);
        assert!(!panel.selection.is_enabled("B4"));
        assert!(panel.notice.contains("MISSING"), "{}", panel.notice);
    }

    fn panel_with_proposal() -> LauncherPanel {
        LauncherPanel {
            selection: LauncherSelection::from_profile(LauncherProfile::KernelOnly).unwrap(),
            proposal: Some(blackbird_core::LauncherProposal::new(
                LauncherSelection::from_profile(LauncherProfile::FixedWing).unwrap(),
                "wing case opened",
            )),
            save_path: default_launcher_path(),
            notice: String::new(),
            tools: None,
            tools_rx: None,
        }
    }

    #[test]
    fn save_reports_failure_and_success_truthfully() {
        let mut panel = LauncherPanel {
            selection: LauncherSelection::from_profile(LauncherProfile::KernelOnly).unwrap(),
            proposal: None,
            save_path: String::new(),
            notice: String::new(),
            tools: None,
            tools_rx: None,
        };
        // Parent is a regular file: the config dir cannot be created.
        let dir = std::env::temp_dir().join(format!("bb_launcher_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let blocker = dir.join("blocker");
        std::fs::write(&blocker, b"x").unwrap();
        panel.save_path = blocker.join("launcher.json").display().to_string();
        assert!(panel.save().is_err(), "{}", panel.notice);
        assert!(panel.notice.contains("failed"), "{}", panel.notice);
        panel.save_path = dir.join("launcher.json").display().to_string();
        assert!(panel.save().is_ok(), "{}", panel.notice);
        assert!(panel.notice.contains("Saved"), "{}", panel.notice);
        let _ = std::fs::remove_dir_all(&dir);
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

    fn panel_at(save_path: String) -> LauncherPanel {
        LauncherPanel {
            selection: LauncherSelection::from_profile(LauncherProfile::KernelOnly).unwrap(),
            proposal: None,
            save_path,
            notice: String::new(),
            tools: None,
            tools_rx: None,
        }
    }

    fn temp_dir(tag: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "bb-launcher-save-{tag}-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    #[test]
    fn save_persists_atomically_and_round_trips() {
        let dir = temp_dir("roundtrip");
        let path = dir.join("nested").join("launcher.json");
        let mut panel = panel_at(path.to_string_lossy().into_owned());
        let notice = panel.save().expect("save succeeds");
        assert!(notice.contains("next launch"), "{notice}");
        assert!(notice.contains("this session is unchanged"), "{notice}");
        let loaded =
            LauncherSelection::from_json(&std::fs::read_to_string(&path).unwrap()).unwrap();
        assert_eq!(loaded.selection_hash(), panel.selection.selection_hash());
        // Second save keeps the previous file as .bak.
        panel
            .selection
            .set_module("C11", true)
            .expect("toggle on");
        panel.save().expect("second save succeeds");
        let backup = blackbird_core::io::backup_path_for(&path);
        let backed_up =
            LauncherSelection::from_json(&std::fs::read_to_string(&backup).unwrap()).unwrap();
        assert_ne!(backed_up.selection_hash(), panel.selection.selection_hash());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn failed_save_refuses_launch_instead_of_closing_silently() {
        let dir = temp_dir("blocked");
        std::fs::create_dir_all(&dir).unwrap();
        // save_path is an existing directory: the write must fail.
        let mut panel = panel_at(dir.to_string_lossy().into_owned());
        let err = panel.save().expect_err("saving onto a directory fails");
        assert!(err.contains("failed"), "{err}");
        assert!(err.contains("not saved"), "{err}");
        assert_eq!(panel.notice, err);
        // Launch must refuse too, so show() keeps the window open.
        assert!(panel.save_for_next_launch().is_err());
        // Empty path is refused by name, not written to cwd.
        let mut panel = panel_at("   ".into());
        let err = panel.save().expect_err("empty path refused");
        assert!(err.contains("launcher_save_path_empty"), "{err}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Regression (live GUI verify 2027-01-01): clicking the Custom
    /// card set the notice, but it painted after the two columns, below
    /// the module scroll area and off-view. It must paint directly
    /// under the profile cards, above the module tree.
    #[test]
    fn custom_click_notice_paints_under_the_profile_cards() {
        let mut panel = panel_at(default_launcher_path());
        let before = panel.selection.profile;
        panel.click_profile(LauncherProfile::Custom);
        assert_eq!(panel.selection.profile, before, "Custom click changes nothing");
        assert!(panel.notice.contains("Custom is not a preset"), "{}", panel.notice);

        let ctx = egui::Context::default();
        let mut open = true;
        let mut painted: Vec<(String, f32)> = Vec::new();
        for _ in 0..2 {
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1280.0, 900.0),
                )),
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| {
                let ctx = ui.ctx().clone();
                let _ = panel.show(&ctx, &mut open, &crate::design::Tokens::DARK);
            });
            fn walk(shape: &egui::epaint::Shape, out: &mut Vec<(String, f32)>) {
                match shape {
                    egui::epaint::Shape::Text(text) => {
                        out.push((text.galley.text().to_string(), text.pos.y));
                    }
                    egui::epaint::Shape::Vec(shapes) => {
                        for shape in shapes {
                            walk(shape, out);
                        }
                    }
                    _ => {}
                }
            }
            painted.clear();
            for clipped in &out.shapes {
                walk(&clipped.shape, &mut painted);
            }
            out.textures_delta.clear();
        }
        let notice_y = painted
            .iter()
            .find(|(t, _)| t.contains("Custom is not a preset"))
            .map(|(_, y)| *y)
            .expect("custom notice is painted");
        let domain_y = painted
            .iter()
            .find(|(t, _)| t.starts_with("Domain "))
            .map(|(_, y)| *y)
            .expect("module tree is painted");
        assert!(
            notice_y < domain_y,
            "notice y={notice_y} must be above module tree y={domain_y}"
        );
    }

    #[test]
    fn save_for_next_launch_only_succeeds_when_persisted() {
        let dir = temp_dir("launch");
        let path = dir.join("launcher.json");
        let mut panel = panel_at(path.to_string_lossy().into_owned());
        let notice = panel.save_for_next_launch().expect("persisted");
        assert!(notice.contains("applies on next launch"), "{notice}");
        assert!(notice.contains("this session is unchanged"), "{notice}");
        assert!(path.exists());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
