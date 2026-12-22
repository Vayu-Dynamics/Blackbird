# UI design system — Blackbird (2026-12-22)

The contract `blackbird-ui` is built to. Companion: `docs/UI_AUDIT.md`
(what exists), `UI_UX_DESIGN_PROMPT_2026-12-22.md` (the brief).
Implementation: `crates/blackbird-ui/src/design.rs` (tokens) applied from
`BlackbirdApp::new`; tests in the same module.

## Principles

1. **Viewport-first** (Blender): the 3D view is the centre; chrome surrounds
   it and never competes with it.
2. **One accent, used sparingly.** Selection, focus and primary actions only.
   Status colours mean status, nothing else.
3. **Honest state colours.** Success/warning/error/modded always mean the
   same thing in HUD, panels and receipts. A red gate stays red (S2/S4).
4. **No emoji, no missing glyphs.** Icons are vector-drawn or from the
   bundled font's geometric range; every toolbar action has icon + tooltip.
5. **Light on weak laptops.** No web stack; fonts bundled (no downloads);
   density compact by default at 1366×768.

## Palette tokens (dark, shipped; light defined, shipped later)

| Token | Dark | Light | Use |
|---|---|---|---|
| `bg_canvas` | `#101216` | `#F4F5F7` | window background |
| `bg_panel` | `#181B20` | `#FFFFFF` | panel surface |
| `bg_raised` | `#20242C` | `#ECEFF3` | raised controls, headers |
| `border` | `#2C313A` | `#D4D9E0` | 1px separators |
| `text_primary` | `#E8EAED` | `#16181D` | body text |
| `text_secondary` | `#9AA3AF` | `#5A6472` | captions, disabled |
| `accent` | `#4EA1FF` | `#0B6FE0` | selection/focus/primary only |
| `success` | `#4CC38A` | `#127A4A` | pass, running-ok |
| `warning` | `#FFB020` | `#9A6A00` | caution |
| `error` | `#FF6369` | `#C62F3B` | failure, refusal |
| `modded` | `#FFB020` | `#9A6A00` | override/wrap active (same amber as receipts) |
| solver-running | `#4EA1FF` | `#0B6FE0` | Solve workspace live state |

Contour maps: viridis/turbo/blue-white-red only (colourblind-safe), never
rainbow. The viewport shader's existing ramps are the authority.

## Typography

Bundled (embedded at compile time, no downloads, works offline):
- **Inter** (proportional) — UI text.
- **IBM Plex Mono** (monospace) — numbers, console, residuals. Tabular
  figures so columns of Cl/Cd/residuals align.

Scale: caption 10, body 12.5, heading 15 (points, before UI scaling).
Fallback chain ends at egui's bundled defaults so a missing font can never
break layout.

## Density & spacing

4px grid. Two densities: **Compact** (default; item spacing 4, window
margins 10) and **Comfortable** (spacing 8, margins 14). Density is a
preference, persisted with the other preferences. UI scale 100–200% via
egui zoom remains available.

## Motion

120–180ms, only where it explains a state change (panel open, workspace
switch). No ambient animation; no camera motion without user/agent intent.
Viewport weather repaint already rates-limits itself (`WEATHER_FRAME_MS`).

## Workspaces (tabs across the top, Blender-style)

| Workspace | Left | Right | Bottom | Centre |
|---|---|---|---|---|
| Model | Outliner (bodies tree) | Inspector (selection props) | Console | Viewport |
| Mesh | Outliner | Inspector (sizing/quality) | Console | Viewport |
| Setup | Physics tree | Inspector (solver settings, accuracy tier) | Console | Viewport |
| Solve | Outliner | Inspector (governor meters) | Residuals + log | Viewport |
| Results | Outliner | Inspector (contour legend) | Plots | Viewport |
| Agent | Session tree | Inspector (latest tool call) | Script console | Viewport |

Existing floating windows (Extensions, Versioning, Remote, Rigid, Materials,
Tests, Workbench, Named Selections) stay available from every workspace via
the action registry; workspaces curate the docked panels, they don't hide
capabilities.

## Action registry

One table drives menu, toolbar, command palette (Ctrl+K / F3), shortcuts and
agent tools. Each action: id, label, icon glyph, shortcut, workspace scope,
enabled predicate. Seeded from the 11 current menu items + Frame (`F`) +
Open/Save Project. No orphan buttons: a button that isn't in the registry
doesn't ship.

## Status bar (always visible)

Units · selection readout · solver state · frame ms · tier · active mod
(`MODDED` amber when an override/wrap is live) · who is driving
(human/agent/both). Crash-log path + one-click diagnostics copy live here
(alpha requirement).

## Layout persistence

Panel visibility/sizes per workspace + window states persist via
`Preferences` (additive fields; old files load unchanged). Reset-layout
action restores defaults.
