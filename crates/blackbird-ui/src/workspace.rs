// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Workspaces + action registry + command palette model (Slice 2/3,
//! `docs/UI_DESIGN.md`).
//!
//! Role boundary: [`Workspace`] selects the **top-level 6 application tabs**
//! (`Model`, `Mesh`, `Setup`, `Solve`, `Results`, `Agent`). Inside the `Model`
//! tab, the CAD/CAE sub-mode selector (`PartDesign`, `SurfaceDesign`,
//! `Assembly`, `Materials`, etc.) lives in `crate::cad_workspace::WorkspaceId`.
//!
//! Pure data, no egui: the shell (`main.rs`) renders from these tables and
//! dispatches the returned [`ActionId`]s. One table drives menu, toolbar,
//! the Ctrl+K palette and shortcuts — no orphan buttons. The palette's
//! fuzzy search and the workspace tab state are unit-tested here; the
//! wiring in `main.rs` is exercised by the screenshot evidence.

use crate::design::ThemeKind;
use crate::viewport::BackdropKind;

/// Blender-style workspace tabs. Each curates which docked panels are
/// visible; capabilities stay reachable from every workspace via the
/// action registry.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Workspace {
    #[default]
    Model,
    Mesh,
    Setup,
    Solve,
    Results,
    Agent,
}

impl Workspace {
    /// All workspaces in tab order.
    pub const ALL: [Workspace; 6] = [
        Workspace::Model,
        Workspace::Mesh,
        Workspace::Setup,
        Workspace::Solve,
        Workspace::Results,
        Workspace::Agent,
    ];

    pub fn label(&self) -> &'static str {
        match self {
            Workspace::Model => "Model",
            Workspace::Mesh => "Mesh",
            Workspace::Setup => "Setup",
            Workspace::Solve => "Solve",
            Workspace::Results => "Results",
            Workspace::Agent => "Agent",
        }
    }

    /// Short hint shown under the tab (tooltip).
    pub fn hint(&self) -> &'static str {
        match self {
            Workspace::Model => "Geometry, outliner and inspector",
            Workspace::Mesh => "Display mesh, wireframe and named selections",
            Workspace::Setup => "Solver and operating point for the current scene",
            Workspace::Solve => "Run control, residuals and governor meters",
            Workspace::Results => "Contours, probes and saved-run receipts",
            Workspace::Agent => "Agent session, tool calls and script console",
        }
    }

    /// Whether the docked left (outliner) panel shows in this workspace.
    pub fn show_outliner(&self) -> bool {
        true
    }

    /// Whether the docked right (inspector) panel shows.
    pub fn show_inspector(&self) -> bool {
        matches!(self, Workspace::Model | Workspace::Mesh | Workspace::Setup | Workspace::Results)
    }

    /// Whether the docked bottom (console) panel shows.
    pub fn show_console(&self) -> bool {
        matches!(self, Workspace::Solve | Workspace::Results | Workspace::Agent)
    }

    /// Whether the bottom panel shows residuals (Solve) vs plots (Results).
    pub fn bottom_is_residuals(&self) -> bool {
        matches!(self, Workspace::Solve)
    }

    /// Title of the workspace focus card at the top of the inspector.
    /// Model/Mesh/Setup share panel visibility, so this card is what
    /// makes switching between them visibly change the shell: each
    /// workspace leads with its own real content and actions (rendered
    /// in `main.rs`), not the same cards in the same order.
    pub fn focus_card_title(&self) -> &'static str {
        match self {
            Workspace::Model => "Model — geometry",
            Workspace::Mesh => "Mesh — display mesh & selections",
            Workspace::Setup => "Setup — solver & operating point",
            Workspace::Solve => "Solve — run control",
            Workspace::Results => "Results — receipt & plots",
            Workspace::Agent => "Agent — session",
        }
    }

    /// Parse a workspace by name (CLI `--workspace <name>`). Case-insensitive,
    /// extra whitespace ignored. `None` when the name is not one of the six.
    pub fn from_name(name: &str) -> Option<Workspace> {
        let n = name.trim().to_ascii_lowercase();
        Workspace::ALL.into_iter().find(|w| w.label().to_ascii_lowercase() == n)
    }
}

/// Top-level cascading menu category for actions.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ActionCategory {
    File,
    Edit,
    View,
    Model,
    Mesh,
    Solve,
    Results,
    Tools,
    Help,
}

impl ActionCategory {
    pub const ALL: [ActionCategory; 9] = [
        Self::File,
        Self::Edit,
        Self::View,
        Self::Model,
        Self::Mesh,
        Self::Solve,
        Self::Results,
        Self::Tools,
        Self::Help,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::File => "File",
            Self::Edit => "Edit",
            Self::View => "View",
            Self::Model => "Model",
            Self::Mesh => "Mesh",
            Self::Solve => "Solve",
            Self::Results => "Results",
            Self::Tools => "Tools",
            Self::Help => "Help",
        }
    }
}

/// Active tab inside the resizable bottom dock.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum BottomTab {
    #[default]
    Residuals,
    CpPlot,
    Console,
    Agent,
}

impl BottomTab {
    pub const ALL: [BottomTab; 4] = [
        Self::Residuals,
        Self::CpPlot,
        Self::Console,
        Self::Agent,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Residuals => "Residuals",
            Self::CpPlot => "Cp Plot",
            Self::Console => "Console",
            Self::Agent => "Agent",
        }
    }
}

/// Stable action identifiers — the registry's keys. Renaming one is a
/// breaking change for saved layouts/shortcut maps.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ActionId {
    StartHere,
    NewAirfoilScene,
    OpenProject,
    SaveProject,
    Preferences,
    MaterialsLibrary,
    CadBracketWorkbench,
    NamedSelections,
    TestSelection,
    WorkbenchStudio,
    RigidBodies,
    ExtensionsManager,
    Launcher,
    Versioning,
    RemoteJobs,
    FrameModel,
    ResetLayout,
    CommandPalette,
    /// Switch to a workspace.
    SwitchWorkspace(Workspace),
    /// Run the demo suite.
    RunDemoSuite,
    /// Solve the current scene through `run_scene` (slice F).
    SolveCurrentScene,
    /// Cancel the running shell solve (outcome discarded).
    CancelSolve,
    /// Theme & scale actions.
    ToggleTheme,
    SetTheme(ThemeKind),
    ZoomIn,
    ZoomOut,
    ZoomReset,
    SetScale(u16),
    ToggleDensity,
    /// Dock panel toggles.
    ToggleOutliner,
    ToggleInspector,
    ToggleConsole,
    SelectBottomTab(BottomTab),
    /// Viewport display toggles.
    SetBackdrop(BackdropKind),
    ToggleGrid,
    ToggleWireframe,
    ToggleFlatShading,
    ToggleContour,
    ToggleClip,
    ToggleStreamlines,
    /// Help / diagnostics.
    CopyDiagnostics,
    OpenAbout,
}

/// One registry row: what an action is called, what category it belongs to,
/// its icon glyph, shortcut text, and owning workspace (if any).
#[derive(Clone, Copy, Debug)]
pub struct ActionDef {
    pub id: ActionId,
    pub label: &'static str,
    pub category: ActionCategory,
    /// Icon glyph from [`crate::design::icons`].
    pub icon: &'static str,
    /// Shortcut display text ("" when unbound).
    pub shortcut: &'static str,
    /// Owning workspace for tab-scoped actions; `None` = global.
    pub workspace: Option<Workspace>,
}

impl ActionDef {
    pub fn matches(&self, query: &str) -> bool {
        fuzzy_match(query, self.label) || fuzzy_match(query, self.category.label())
    }
}

/// The action registry seed: drives cascading menus, toolbar, shortcuts,
/// and the `Ctrl+K` Command Palette from one table.
pub fn default_actions() -> Vec<ActionDef> {
    use crate::design::icons;
    vec![
        // File
        ActionDef { id: ActionId::StartHere, label: "Start Here…", category: ActionCategory::File, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::NewAirfoilScene, label: "New Model — Airfoil Scene", category: ActionCategory::File, icon: "", shortcut: "Ctrl+N", workspace: None },
        ActionDef { id: ActionId::OpenProject, label: "Open Project…", category: ActionCategory::File, icon: icons::OPEN, shortcut: "Ctrl+O", workspace: None },
        ActionDef { id: ActionId::SaveProject, label: "Save Project…", category: ActionCategory::File, icon: icons::SAVE, shortcut: "Ctrl+S", workspace: None },
        ActionDef { id: ActionId::Versioning, label: "Versioning…", category: ActionCategory::File, icon: "", shortcut: "", workspace: None },
        // Edit
        ActionDef { id: ActionId::Preferences, label: "Preferences…", category: ActionCategory::Edit, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::CopyDiagnostics, label: "Copy Diagnostics", category: ActionCategory::Edit, icon: "", shortcut: "", workspace: None },
        // View
        ActionDef { id: ActionId::FrameModel, label: "Frame Model", category: ActionCategory::View, icon: icons::FRAME, shortcut: "F", workspace: None },
        ActionDef { id: ActionId::ToggleTheme, label: "Toggle Dark / Light Theme", category: ActionCategory::View, icon: icons::SUN, shortcut: "Ctrl+Shift+T", workspace: None },
        ActionDef { id: ActionId::SetTheme(ThemeKind::Dark), label: "Theme: Dark (Obsidian Pro)", category: ActionCategory::View, icon: icons::MOON, shortcut: "", workspace: None },
        ActionDef { id: ActionId::SetTheme(ThemeKind::Light), label: "Theme: Light (Daylight Studio)", category: ActionCategory::View, icon: icons::SUN, shortcut: "", workspace: None },
        ActionDef { id: ActionId::ZoomIn, label: "Zoom UI In", category: ActionCategory::View, icon: icons::PLUS, shortcut: "Ctrl+=", workspace: None },
        ActionDef { id: ActionId::ZoomOut, label: "Zoom UI Out", category: ActionCategory::View, icon: icons::MINUS, shortcut: "Ctrl+-", workspace: None },
        ActionDef { id: ActionId::ZoomReset, label: "Reset UI Scale (100%)", category: ActionCategory::View, icon: "", shortcut: "Ctrl+0", workspace: None },
        ActionDef { id: ActionId::SetScale(85), label: "UI Scale: 85%", category: ActionCategory::View, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::SetScale(100), label: "UI Scale: 100%", category: ActionCategory::View, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::SetScale(110), label: "UI Scale: 110%", category: ActionCategory::View, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::SetScale(125), label: "UI Scale: 125%", category: ActionCategory::View, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::SetScale(150), label: "UI Scale: 150%", category: ActionCategory::View, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::SetScale(175), label: "UI Scale: 175%", category: ActionCategory::View, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::SetScale(200), label: "UI Scale: 200%", category: ActionCategory::View, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::ToggleDensity, label: "Toggle Compact / Comfortable Density", category: ActionCategory::View, icon: icons::DENSITY, shortcut: "", workspace: None },
        ActionDef { id: ActionId::ToggleOutliner, label: "Toggle Outliner Panel", category: ActionCategory::View, icon: icons::PANEL_LEFT, shortcut: "Ctrl+B", workspace: None },
        ActionDef { id: ActionId::ToggleInspector, label: "Toggle Inspector Panel", category: ActionCategory::View, icon: icons::PANEL_RIGHT, shortcut: "Ctrl+I", workspace: None },
        ActionDef { id: ActionId::ToggleConsole, label: "Toggle Bottom Dock", category: ActionCategory::View, icon: icons::PANEL_BOTTOM, shortcut: "Ctrl+J", workspace: None },
        ActionDef { id: ActionId::ResetLayout, label: "Reset Layout", category: ActionCategory::View, icon: icons::RESET, shortcut: "", workspace: None },
        ActionDef { id: ActionId::SetBackdrop(BackdropKind::MatchTheme), label: "Backdrop: Match UI Theme", category: ActionCategory::View, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::SetBackdrop(BackdropKind::StudioDark), label: "Backdrop: Studio Dark", category: ActionCategory::View, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::SetBackdrop(BackdropKind::StudioLight), label: "Backdrop: Studio Light", category: ActionCategory::View, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::SetBackdrop(BackdropKind::OutdoorSky), label: "Backdrop: Outdoor Sky", category: ActionCategory::View, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::ToggleGrid, label: "Toggle Grid & Axes", category: ActionCategory::View, icon: "", shortcut: "G", workspace: None },
        ActionDef { id: ActionId::ToggleWireframe, label: "Toggle Wireframe", category: ActionCategory::View, icon: icons::WIREFRAME, shortcut: "W", workspace: None },
        ActionDef { id: ActionId::ToggleFlatShading, label: "Toggle Flat Shading", category: ActionCategory::View, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::ToggleContour, label: "Toggle Contour / PBR Shading", category: ActionCategory::View, icon: icons::CONTOUR, shortcut: "", workspace: None },
        ActionDef { id: ActionId::ToggleClip, label: "Toggle Clip Plane", category: ActionCategory::View, icon: icons::SECTION, shortcut: "", workspace: None },
        ActionDef { id: ActionId::ToggleStreamlines, label: "Toggle Streamlines", category: ActionCategory::View, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::CommandPalette, label: "Command Palette", category: ActionCategory::View, icon: icons::PALETTE, shortcut: "Ctrl+K", workspace: None },
        // Model
        ActionDef { id: ActionId::MaterialsLibrary, label: "Materials Library…", category: ActionCategory::Model, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::CadBracketWorkbench, label: "CAD/CAE Bracket Workbench…", category: ActionCategory::Model, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::WorkbenchStudio, label: "Workbench Studio…", category: ActionCategory::Model, icon: "", shortcut: "", workspace: None },
        // Mesh
        ActionDef { id: ActionId::NamedSelections, label: "Named Selections…", category: ActionCategory::Mesh, icon: "", shortcut: "", workspace: Some(Workspace::Mesh) },
        ActionDef { id: ActionId::TestSelection, label: "Test Selection…", category: ActionCategory::Mesh, icon: "", shortcut: "", workspace: None },
        // Solve
        ActionDef { id: ActionId::SolveCurrentScene, label: "Solve Current Scene", category: ActionCategory::Solve, icon: icons::RUN, shortcut: "Ctrl+Enter", workspace: Some(Workspace::Solve) },
        ActionDef { id: ActionId::CancelSolve, label: "Cancel Solve", category: ActionCategory::Solve, icon: icons::RUN, shortcut: "", workspace: Some(Workspace::Solve) },
        ActionDef { id: ActionId::RunDemoSuite, label: "Run Demo Suite", category: ActionCategory::Solve, icon: icons::RUN, shortcut: "", workspace: Some(Workspace::Solve) },
        ActionDef { id: ActionId::RigidBodies, label: "Rigid Bodies (Live)…", category: ActionCategory::Solve, icon: "", shortcut: "", workspace: Some(Workspace::Solve) },
        ActionDef { id: ActionId::RemoteJobs, label: "Remote Jobs…", category: ActionCategory::Solve, icon: "", shortcut: "", workspace: None },
        // Results
        ActionDef { id: ActionId::SelectBottomTab(BottomTab::Residuals), label: "Show Residuals Tab", category: ActionCategory::Results, icon: "", shortcut: "", workspace: Some(Workspace::Solve) },
        ActionDef { id: ActionId::SelectBottomTab(BottomTab::CpPlot), label: "Show Cp Plot Tab", category: ActionCategory::Results, icon: "", shortcut: "", workspace: Some(Workspace::Results) },
        ActionDef { id: ActionId::SelectBottomTab(BottomTab::Console), label: "Show Console Tab", category: ActionCategory::Results, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::SelectBottomTab(BottomTab::Agent), label: "Show Agent Tab", category: ActionCategory::Results, icon: "", shortcut: "", workspace: Some(Workspace::Agent) },
        // Tools
        ActionDef { id: ActionId::ExtensionsManager, label: "Extensions Manager…", category: ActionCategory::Tools, icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::Launcher, label: "Launcher — Choose Modules…", category: ActionCategory::Tools, icon: "", shortcut: "", workspace: None },
        // Help
        ActionDef { id: ActionId::OpenAbout, label: "About Blackbird", category: ActionCategory::Help, icon: "", shortcut: "", workspace: None },
    ]
    .into_iter()
    .chain(Workspace::ALL.iter().map(|w| ActionDef {
        id: ActionId::SwitchWorkspace(*w),
        label: match w {
            Workspace::Model => "Switch to Model workspace",
            Workspace::Mesh => "Switch to Mesh workspace",
            Workspace::Setup => "Switch to Setup workspace",
            Workspace::Solve => "Switch to Solve workspace",
            Workspace::Results => "Switch to Results workspace",
            Workspace::Agent => "Switch to Agent workspace",
        },
        category: ActionCategory::View,
        icon: "",
        shortcut: "",
        workspace: Some(*w),
    }))
    .collect()
}

/// Subsequence fuzzy match (case-insensitive): every char of `query`
/// appears in `target` in order. Empty query matches everything.
pub fn fuzzy_match(query: &str, target: &str) -> bool {
    if query.is_empty() {
        return true;
    }
    let mut it = target.chars();
    for qc in query.chars() {
        let ql = qc.to_ascii_lowercase();
        let mut found = false;
        for tc in it.by_ref() {
            if tc.to_ascii_lowercase() == ql {
                found = true;
                break;
            }
        }
        if !found {
            return false;
        }
    }
    true
}

/// Palette search: filter by fuzzy match, prefix matches first, then
/// shorter labels (closer to the query). Stable for equal scores.
pub fn palette_search<'a>(actions: &'a [ActionDef], query: &str) -> Vec<&'a ActionDef> {
    let q = query.trim();
    let ql = q.to_ascii_lowercase();
    let mut hits: Vec<&ActionDef> = actions.iter().filter(|a| a.matches(q)).collect();
    hits.sort_by(|a, b| {
        let pa = a.label.to_ascii_lowercase().starts_with(&ql);
        let pb = b.label.to_ascii_lowercase().starts_with(&ql);
        pb.cmp(&pa).then(a.label.len().cmp(&b.label.len()))
    });
    hits
}

/// Palette UI state (data half; rendering lives in `main.rs`).
#[derive(Clone, Debug, Default)]
pub struct PaletteState {
    pub open: bool,
    pub query: String,
    pub selected: usize,
}

impl PaletteState {
    pub fn open(&mut self) {
        self.open = true;
        self.query.clear();
        self.selected = 0;
    }

    pub fn close(&mut self) {
        self.open = false;
        self.query.clear();
        self.selected = 0;
    }

    /// Move the selection by `delta`, clamped to `count`.
    pub fn move_selection(&mut self, delta: i32, count: usize) {
        if count == 0 {
            self.selected = 0;
            return;
        }
        let n = self.selected as i32 + delta;
        self.selected = n.clamp(0, count as i32 - 1) as usize;
    }

    /// The highlighted action in `hits`, if any.
    pub fn highlighted<'a>(&self, hits: &[&'a ActionDef]) -> Option<&'a ActionDef> {
        hits.get(self.selected).copied()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn workspace_tabs_are_the_six_documented() {
        assert_eq!(Workspace::ALL.len(), 6);
        assert_eq!(Workspace::ALL[0], Workspace::Model);
        assert_eq!(Workspace::ALL[5], Workspace::Agent);
        assert_eq!(Workspace::default(), Workspace::Model);
    }

    #[test]
    fn workspace_from_name_round_trips_and_refuses_unknown() {
        for w in Workspace::ALL {
            assert_eq!(Workspace::from_name(w.label()), Some(w));
            assert_eq!(Workspace::from_name(&format!("  {} ", w.label().to_ascii_uppercase())), Some(w));
        }
        assert_eq!(Workspace::from_name("nope"), None);
        assert_eq!(Workspace::from_name(""), None);
    }

    #[test]
    fn workspace_panel_visibility_is_curated_not_hidden_capabilities() {
        for w in Workspace::ALL {
            assert!(w.show_outliner(), "{w:?} outliner");
        }
        assert!(Workspace::Model.show_inspector());
        assert!(!Workspace::Solve.show_inspector());
        assert!(Workspace::Solve.show_console());
        assert!(Workspace::Agent.show_console());
        assert!(!Workspace::Model.show_console());
        assert!(Workspace::Solve.bottom_is_residuals());
        assert!(!Workspace::Results.bottom_is_residuals());
        // Results reveals the bottom dock (Cp plot), unlike Model.
        assert!(Workspace::Results.show_console());
    }

    #[test]
    fn workspace_layout_tuples_are_distinct_where_intended() {
        // (outliner, inspector, console, bottom_is_residuals) per workspace.
        let layout = |w: Workspace| {
            (
                w.show_outliner(),
                w.show_inspector(),
                w.show_console(),
                w.bottom_is_residuals(),
            )
        };
        // Model/Mesh/Setup share panel visibility, so the focus card
        // is the visible difference: layout + focus title must differ
        // for every pair of workspaces, or a tab click does nothing
        // the user can see.
        let visible = |w: Workspace| (layout(w), w.focus_card_title());
        for (i, a) in Workspace::ALL.iter().enumerate() {
            for b in &Workspace::ALL[i + 1..] {
                assert_ne!(visible(*a), visible(*b), "{a:?} vs {b:?} look identical");
                assert_ne!(a.hint(), b.hint(), "{a:?} vs {b:?} hint");
            }
        }
    }

    #[test]
    fn registry_covers_every_menu_item_plus_frame_and_palette() {
        let a = default_actions();
        for id in [
            ActionId::StartHere, ActionId::NewAirfoilScene, ActionId::OpenProject, ActionId::SaveProject, ActionId::Preferences,
            ActionId::MaterialsLibrary, ActionId::NamedSelections, ActionId::TestSelection,
            ActionId::WorkbenchStudio, ActionId::RigidBodies, ActionId::ExtensionsManager,
            ActionId::Versioning, ActionId::RemoteJobs, ActionId::FrameModel,
            ActionId::ResetLayout, ActionId::CommandPalette, ActionId::RunDemoSuite,
            ActionId::ToggleTheme, ActionId::ZoomIn, ActionId::ZoomOut, ActionId::ZoomReset,
            ActionId::ToggleDensity, ActionId::ToggleOutliner, ActionId::ToggleInspector,
            ActionId::ToggleConsole, ActionId::CopyDiagnostics, ActionId::OpenAbout,
            ActionId::SolveCurrentScene,
        ] {
            assert!(a.iter().any(|d| d.id == id), "{id:?} missing from registry");
        }
        for w in Workspace::ALL {
            assert!(a.iter().any(|d| d.id == ActionId::SwitchWorkspace(w)));
        }
    }

    #[test]
    fn every_action_has_a_label() {
        for d in default_actions() {
            assert!(!d.label.is_empty(), "{:?}", d.id);
        }
    }

    #[test]
    fn fuzzy_match_is_subsequence_case_insensitive() {
        assert!(fuzzy_match("fm", "Frame Model"));
        assert!(fuzzy_match("FRAME", "frame model"));
        assert!(fuzzy_match("", "anything"));
        assert!(!fuzzy_match("xyz", "Frame Model"));
        assert!(!fuzzy_match("mf", "Frame Model"));
    }

    #[test]
    fn palette_search_ranks_prefix_first() {
        let a = default_actions();
        let hits = palette_search(&a, "frame");
        assert_eq!(hits[0].id, ActionId::FrameModel);
        let hits = palette_search(&a, "ext");
        assert!(hits.iter().any(|d| d.id == ActionId::ExtensionsManager));
        assert!(palette_search(&a, "").len() == a.len());
        let theme_hits = palette_search(&a, "theme");
        assert!(theme_hits.iter().any(|d| d.id == ActionId::ToggleTheme));
    }

    #[test]
    fn palette_state_navigation_clamps() {
        let mut p = PaletteState::default();
        p.open();
        assert!(p.open);
        p.move_selection(5, 3);
        assert_eq!(p.selected, 2);
        p.move_selection(-10, 3);
        assert_eq!(p.selected, 0);
        p.move_selection(1, 0);
        assert_eq!(p.selected, 0);
        p.close();
        assert!(!p.open);
    }

    #[test]
    fn launcher_action_is_registered_for_palette_and_menu() {
        // No orphan buttons: the launcher is reachable from the same
        // registry that drives menu, toolbar and Ctrl+K palette.
        let a = default_actions();
        assert!(a.iter().any(|d| d.id == ActionId::Launcher));
        assert!(palette_search(&a, "launcher")
            .iter()
            .any(|d| d.id == ActionId::Launcher));
        assert!(palette_search(&a, "modules")
            .iter()
            .any(|d| d.id == ActionId::Launcher));
    }

    #[test]
    fn solve_current_scene_is_registered_for_palette_and_menu() {
        let a = default_actions();
        let def = a
            .iter()
            .find(|d| d.id == ActionId::SolveCurrentScene)
            .expect("solve action registered");
        assert_eq!(def.category, ActionCategory::Solve);
        assert!(palette_search(&a, "solve current")
            .iter()
            .any(|d| d.id == ActionId::SolveCurrentScene));
    }

    #[test]
    fn start_here_and_new_model_are_registered_with_shortcuts() {
        let a = default_actions();
        let start = a.iter().find(|d| d.id == ActionId::StartHere).unwrap();
        assert_eq!(start.category, ActionCategory::File);
        assert!(palette_search(&a, "start here").iter().any(|d| d.id == ActionId::StartHere));
        for (id, shortcut) in [
            (ActionId::NewAirfoilScene, "Ctrl+N"),
            (ActionId::OpenProject, "Ctrl+O"),
            (ActionId::SaveProject, "Ctrl+S"),
            (ActionId::SolveCurrentScene, "Ctrl+Enter"),
        ] {
            assert_eq!(a.iter().find(|d| d.id == id).unwrap().shortcut, shortcut);
        }
    }

    #[test]
    fn duplicate_ids_are_refused_by_construction() {
        let a = default_actions();
        let mut seen = std::collections::HashSet::new();
        for d in &a {
            let key = format!("{:?}", d.id);
            assert!(seen.insert(key), "duplicate action id {:?}", d.id);
        }
    }
}

