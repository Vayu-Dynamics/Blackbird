//! Workspaces + action registry + command palette model (Slice 2,
//! `docs/UI_DESIGN.md`).
//!
//! Pure data, no egui: the shell (`main.rs`) renders from these tables and
//! dispatches the returned [`ActionId`]s. One table drives menu, toolbar,
//! the Ctrl+K palette and shortcuts — no orphan buttons. The palette's
//! fuzzy search and the workspace tab state are unit-tested here; the
//! wiring in `main.rs` is exercised by the screenshot evidence.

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
            Workspace::Mesh => "Sizing, quality and named selections",
            Workspace::Setup => "Physics, solver settings, accuracy tier",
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
        matches!(self, Workspace::Solve | Workspace::Agent)
    }

    /// Whether the bottom panel shows residuals (Solve) vs plots (Results).
    pub fn bottom_is_residuals(&self) -> bool {
        matches!(self, Workspace::Solve)
    }

    /// Parse a workspace by name (CLI `--workspace <name>`). Case-insensitive,
    /// extra whitespace ignored. `None` when the name is not one of the six.
    pub fn from_name(name: &str) -> Option<Workspace> {
        let n = name.trim().to_ascii_lowercase();
        Workspace::ALL.into_iter().find(|w| w.label().to_ascii_lowercase() == n)
    }
}

/// Stable action identifiers — the registry's keys. Renaming one is a
/// breaking change for saved layouts/shortcut maps.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ActionId {
    OpenProject,
    SaveProject,
    Preferences,
    MaterialsLibrary,
    NamedSelections,
    TestSelection,
    WorkbenchStudio,
    RigidBodies,
    ExtensionsManager,
    Versioning,
    RemoteJobs,
    FrameModel,
    ResetLayout,
    CommandPalette,
    /// Switch to a workspace (payload carried separately by the caller).
    SwitchWorkspace(Workspace),
    /// Run the demo suite (existing left-panel button, Slice 2 registry).
    RunDemoSuite,
}

/// One registry row: what an action is called, what it does (icon glyph +
/// tooltip), its shortcut text, and the workspace it belongs to (if any).
#[derive(Clone, Copy, Debug)]
pub struct ActionDef {
    pub id: ActionId,
    pub label: &'static str,
    /// Icon glyph from [`crate::design::icons`].
    pub icon: &'static str,
    /// Shortcut display text ("" when unbound).
    pub shortcut: &'static str,
    /// Owning workspace for tab-scoped actions; `None` = global.
    pub workspace: Option<Workspace>,
}

impl ActionDef {
    pub fn matches(&self, query: &str) -> bool {
        fuzzy_match(query, self.label)
    }
}

/// The action registry seed: every current menu item plus Frame, Reset
/// Layout and the palette itself. Slice 3 adds outliner/inspector actions.
pub fn default_actions() -> Vec<ActionDef> {
    vec![
        ActionDef { id: ActionId::OpenProject, label: "Open Project…", icon: crate::design::icons::OPEN, shortcut: "", workspace: None },
        ActionDef { id: ActionId::SaveProject, label: "Save Project…", icon: crate::design::icons::SAVE, shortcut: "", workspace: None },
        ActionDef { id: ActionId::Preferences, label: "Preferences…", icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::MaterialsLibrary, label: "Materials Library…", icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::NamedSelections, label: "Named Selections…", icon: "", shortcut: "", workspace: Some(Workspace::Mesh) },
        ActionDef { id: ActionId::TestSelection, label: "Test Selection…", icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::WorkbenchStudio, label: "Workbench Studio…", icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::RigidBodies, label: "Rigid Bodies (Live)…", icon: "", shortcut: "", workspace: Some(Workspace::Solve) },
        ActionDef { id: ActionId::ExtensionsManager, label: "Extensions Manager…", icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::Versioning, label: "Versioning…", icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::RemoteJobs, label: "Remote Jobs…", icon: "", shortcut: "", workspace: None },
        ActionDef { id: ActionId::FrameModel, label: "Frame Model", icon: crate::design::icons::FRAME, shortcut: "F", workspace: None },
        ActionDef { id: ActionId::ResetLayout, label: "Reset Layout", icon: crate::design::icons::RESET, shortcut: "", workspace: None },
        ActionDef { id: ActionId::RunDemoSuite, label: "Run Demo Suite", icon: crate::design::icons::RUN, shortcut: "", workspace: Some(Workspace::Solve) },
        ActionDef { id: ActionId::CommandPalette, label: "Command Palette", icon: crate::design::icons::PALETTE, shortcut: "Ctrl+K", workspace: None },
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
    let mut hits: Vec<&ActionDef> = actions.iter().filter(|a| a.matches(q)).collect();
    hits.sort_by(|a, b| {
        let pa = a.label.to_ascii_lowercase().starts_with(&q.to_ascii_lowercase());
        let pb = b.label.to_ascii_lowercase().starts_with(&q.to_ascii_lowercase());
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
        // Outliner everywhere; inspector off in Solve/Agent; console on in
        // Solve/Agent. Every workspace still reaches the registry.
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
    }

    #[test]
    fn registry_covers_every_menu_item_plus_frame_and_palette() {
        let a = default_actions();
        for id in [
            ActionId::OpenProject, ActionId::SaveProject, ActionId::Preferences,
            ActionId::MaterialsLibrary, ActionId::NamedSelections, ActionId::TestSelection,
            ActionId::WorkbenchStudio, ActionId::RigidBodies, ActionId::ExtensionsManager,
            ActionId::Versioning, ActionId::RemoteJobs, ActionId::FrameModel,
            ActionId::ResetLayout, ActionId::CommandPalette, ActionId::RunDemoSuite,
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
    fn duplicate_ids_are_refused_by_construction() {
        // A registry with a duplicated id would dispatch ambiguously; the
        // seed must be unique (the palette test above would pass either way).
        let a = default_actions();
        let mut seen = std::collections::HashSet::new();
        for d in &a {
            // ActionId is not Hash for the workspace variant payload in eq
            // terms — compare by discriminant + payload via Debug string.
            let key = format!("{:?}", d.id);
            assert!(seen.insert(key), "duplicate action id {:?}", d.id);
        }
    }
}
