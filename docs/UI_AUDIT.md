# UI audit — `blackbird-ui` (2026-12-22)

Audit of the GUI as it stands, against `UI_UX_DESIGN_PROMPT_2026-12-22.md`
(Blender/IDA model: workspace tabs, outliner, inspector, action registry,
command palette, agent panel, design system). Method: code inventory of all
17 files in `crates/blackbird-ui/src/` (`main.rs` 6,887 lines, `mesh_field.rs`
6,748, `workbench.rs`, `viewport.rs`, …) plus the one checked-in screenshot
(`docs/screenshots/viewport_naca0012.png`). No code changed for this audit.

## What exists and is worth keeping

| Area | Evidence |
|---|---|
| wgpu viewport (2,272-line `viewport.rs`, MSAA + depth, sky/terrain/cloud shaders) | Real PBR renderer, not a debug sketch; selection/pick raycast `pick_mesh` (`main.rs:4963`) |
| Camera: orbit/pan/dolly + gizmo view-cube with 6 snap views (`camera.rs`, `gizmo.rs:46`) | Blender-style navigation already; `F` frames the model (`main.rs:4971`) |
| Display assembly WS1: every body via `append_body` with identity + `pick_body` (`mesh_field.rs`) | The outliner can be built from real data, not invented |
| Render modes: wireframe, streamlines (disabled-with-reason when no `cl`), clip plane, deflection, lighting, colormaps incl. mod LUTs | Honesty discipline (disabled + reason) is exactly the prompt's "errors explain" rule |
| MODDED badge from the same registry call the receipt uses (`main.rs:4422`) | HUD/receipt cannot disagree — keep |
| Panels: Extensions Manager, Versioning, Remote, Rigid (Live), Workbench (8 tabs), Materials, Tests, Named Selections | Functionally rich; the gap is shell/structure, not features |
| Probes: `--screenshot-out`, `--mode-probe`, `--extensions-probe`, `--phase3-probe` with PNG evidence gates | Screenshot-evidence machinery exists and is tested |

## Gaps (the redesign work)

| Target (prompt) | State | Evidence |
|---|---|---|
| Design system (tokens, theme, typography) | ❌ absent | Zero `Style`/`Visuals`/`FontDefinitions` in the crate; egui defaults + bundled default fonts; colours are duplicated literals (MODDED amber ×3, note yellow ×3, `LIGHT_BLUE` tier…) |
| Workspace tabs (Model/Mesh/Setup/Solve/Results/Agent) | ❌ | One fixed layout: top menu (10 menus, 11 items), left 285px panel, bottom 260px panel, central viewport (`main.rs:3947`). Tabs exist only inside floating windows |
| Left outliner (tree, selection, visibility) | ⚠️ partial | Left panel is a flat mixed stack (tier, demo, live sliders, scene lines, view toggles); no tree, no per-body visibility, no selection set — hover pick only |
| Right inspector | ❌ | No right panel; lighting/clip/deflection controls buried at the bottom of the left panel (`main.rs:4759`) |
| Status bar (units, selection, solver state, RAM, mod) | ❌ | None. Frame time and tier banner are labels inside the left panel (`main.rs:4417,4833`); MODDED badge lives in the menu + left panel only |
| Bottom console | ⚠️ partial | Bottom panel = Cp plot + receipt + last 12 log lines (`main.rs:4919` truncates display); no input, no filter/search |
| Action registry + shortcuts + palette | ❌ | No registry; actions are inline `if ui.button(...).clicked()` (~82 sites); exactly one shortcut (`F`); zero `KeyboardShortcut`; rigid window uses stringly `action: Option<&'static str>` |
| Undo/redo history | ❌ (domain only) | No UI undo stack for scene/view edits; rigid snapshot ring + VCS checkout are domain mechanisms |
| Agent panel | ❌ | No MCP/CLI/script surface in the GUI; agent state is invisible from the GUI (only mod `UiSpec` panels in Extensions Manager) |
| Density / layout persistence | ❌ | No `eframe` storage hooks; panel sizes, window positions and open-dialog bools reset every launch. `Preferences` has 5 fields (units, colormap, live mode, project dir, log verbosity), no theme/density/layout |
| File dialogs | ❌ | All paths are text fields ("no file-picker dependency", `main.rs:3967`) |
| Selection model | ❌ | Hover-only readout; no click-select, multi-select, box select, filters, measure tool (`measures.rs` is value formatting, not measurement) |
| Screenshot evidence per workspace | ⚠️ partial | One viewport shot in `docs/screenshots/`; probes write PNGs but no per-workspace set exists |

## Generic-look verdict

As-is, a screenshot reads as "egui demo with a good viewport": default grey
visuals, default fonts, text-only buttons, no toolbar, every capability one
menu deep inside a floating window. The viewport itself is the strongest
asset and stays untouched by the shell redesign.

## Slice plan (from the prompt)

1. **Design system** — tokens + dark/light `Visuals`, one accent, bundled
   fonts (Inter/IBM Plex + mono), icon glyphs, density. Applied in one place.
2. **Shell** — workspace tabs (Model/Mesh/Setup/Solve/Results/Agent) driving
   panel visibility; action registry seeding menu+toolbar+palette+shortcut
   from one table; Ctrl+K palette.
3. **Outliner/inspector/status** — split the left stack: bodies tree from
   `DisplaySnapshot::bodies`, right inspector for lighting/clip/deflection,
   bottom status bar (tier, frame ms, MODDED, who-is-driving, solver state).
4. **Solve/results/agent surfaces** — residuals/log in Solve; contour/probe
   already in Results; agent panel showing MCP/script activity.
5. **Evidence** — screenshot every workspace into `docs/ui-screenshots/`,
   measure cold start + frame time + RAM delta vs headless, CI green.
