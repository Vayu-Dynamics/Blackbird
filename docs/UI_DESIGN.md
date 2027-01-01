# UI design system — Blackbird (updated 2026-12-24)

The contract `blackbird-ui` is built to. Companion: `docs/UI_AUDIT.md`
(what exists), `UI_UX_DESIGN_PROMPT_2026-12-22.md` (the brief).
Implementation:
- `crates/blackbird-core/src/preferences.rs` (persisted theme/scale/density/backdrop/panel sizes)
- `crates/blackbird-ui/src/design.rs` (tokens, visuals, fonts, icons, UI scale presets, WCAG AA contrast tests)
- `crates/blackbird-ui/src/ui_kit.rs` (reusable cards, buttons, badges, keycaps, sliders, tabs, menu rows)
- `crates/blackbird-ui/src/workspace.rs` (workspaces, `ActionCategory`, `ActionId`, `BottomTab`, palette fuzzy search)
- `crates/blackbird-ui/src/viewport.rs` + `crates/blackbird-ui/src/shaders.wgsl` (`BackdropKind`, `ColorGrade`, `TonemapMode`)
- `crates/blackbird-ui/src/styled_plot.rs` (`PlotPalette::from_tokens`)

## Principles

1. **Viewport-first**: the 3D view is the centre; chrome surrounds it and never competes with it.
2. **One aerospace-blue accent, used sparingly.** Selection, focus, active tab bars, and primary CTAs only.
3. **Honest state colours.** Success/warning/error/modded always mean the same thing in HUD, panels, and receipts. A red gate stays red.
4. **Opaque elevated surfaces.** The Command Palette, menus, and floating dialogs use opaque `bg_elevated` + `border_strong` + drop shadows so background text never bleeds through.
5. **Dual first-class themes & scale.** Both **Dark (`Obsidian Pro`)** and **Light (`Daylight Studio`)** are registered simultaneously and switch live (`Ctrl+Shift+T`). UI zoom scales smoothly across `85%`, `100%`, `110%`, `125%`, `150%`, `175%`, `200%` (`Ctrl+=` / `Ctrl+-` / `Ctrl+0`).
6. **No emoji, no missing glyphs.** Bundled **Inter** + **IBM Plex Mono** + geometric symbol subset (no downloads, works offline).

## Palette tokens (`Obsidian Pro` & `Daylight Studio`)

| Token | Dark (`Obsidian Pro`) | Light (`Daylight Studio`) | Use |
|---|---|---|---|
| `bg_canvas` | `#0E1014` | `#EEF1F5` | window background / viewport gutter |
| `bg_chrome` | `#13161B` | `#E6E9EF` | menu bar, status bar chrome |
| `bg_panel` | `#181C23` | `#FFFFFF` | docked panel surface (outliner, inspector, bottom dock) |
| `bg_card` | `#1E232C` | `#F6F8FA` | grouped card surface inside panels |
| `bg_raised` | `#252B36` | `#EBEEF2` | raised controls, inputs, keycaps |
| `bg_hover` | `#2E3644` | `#DFE4EC` | hovered control fill |
| `bg_elevated` | `#1C2029` | `#FFFFFF` | opaque elevated palette/menus/windows |
| `border` | `#2A303C` | `#D0D7DE` | 1px hairline separators |
| `border_strong` | `#3A4354` | `#B1BBC8` | elevated rims & focused outlines |
| `text_primary` | `#E6EAF0` | `#171A21` | body text (WCAG AA >= 4.5:1) |
| `text_secondary` | `#9CA6B5` | `#525D6B` | captions, secondary labels |
| `text_muted` | `#6D7787` | `#7A8594` | section headers, timestamps |
| `accent` | `#4EA1FF` | `#0B66D6` | selection, focus, active bar, primary CTA |
| `success` | `#3DD68C` | `#127A4A` | pass, live-ok |
| `warning` | `#F5A623` | `#9A6700` | caution |
| `error` | `#F25C66` | `#C62839` | failure, refusal |
| `modded` | `#FFB020` | `#9A6700` | override/wrap active (same amber as receipts) |

Corner radii (4px grid): control `4 px`, card `6 px`, elevated window/modal `8 px`.

## Typography & Density

- **Inter** (proportional): Small `10.5 pt`, Body `12.5 pt`, Button `12.0 pt`, Heading `14.5 pt`.
- **IBM Plex Mono** (monospace): `11.5 pt` for aligned Cl/Cd/residual columns, keycaps, diagnostics.
- **Compact** (default): spacing `4 px`, window margin `10 px`, button height `22 px`.
- **Comfortable**: spacing `8 px`, window margin `14 px`, button height `28 px`.

## Viewport Color Grading & Backdrops

Controlled per frame via `ViewportCallback` uniforms (`grade`, `backdrop`):
- **Backdrops**: `Match Theme` (auto-selects `Studio Dark` in Dark, `Studio Light` in Light), `Studio Dark`, `Studio Light`, `Outdoor Sky` (physical Rayleigh + Mie + raymarched cloud deck).
- **Tone Mapping**: `ACES Filmic` (default), `Reinhard`, `Linear`.
- **Grading**: `Exposure` (`-2.5..=2.5 EV`), `Contrast` (`0.7..=1.4`), `Saturation` (`0.0..=1.6`).
- Data-surface contours (`Cp`, von Mises, temperature) bypass color grading and PBR wear so displayed hues stay faithful to the color bar.

## Shell & Resizable Docks

- **Menu Bar**: cascading dropdowns — `File`, `Edit`, `View`, `Model`, `Mesh`, `Solve`, `Results`, `Tools`, `Help`.
- **Workspace & Quick-Action Toolbar**: segmented tabs (`Model | Mesh | Setup | Solve | Results | Agent`), viewport quick tools (`Frame`, `Wireframe`, `Contour`, `Clip`), right-aligned UI Scale stepper (`−` / `%` dropdown / `+`), Dark/Light toggle, Density toggle, Outliner/Bottom/Inspector dock toggles, and `Ctrl+K` Search pill.
- **Outliner (Left Dock)**: resizable `180–460 px` (`Ctrl+B`), real `DisplaySnapshot::bodies` tree + Live Simulation + Case & Saved Run cards.
- **Inspector (Right Dock)**: resizable `220–480 px` (`Ctrl+I`), collapsible cards — Results & Gates, Selection/Probe, Display & Rendering, Color Map & Legend, Lighting & Color Grading.
- **Bottom Dock**: resizable `120–480 px` (`Ctrl+J`), tabbed — `Residuals`, `Cp Plot`, `Console` (with live filter), `Agent`.
- **Status Bar** (fixed `24 px`): Units badge (`SI`/`IMP`), `MODDED` badge (when active), Solver state (`IDLE`/`LIVE`/`SOLVING`), Selection/Bodies count, transient notices, Frame ms/FPS/render scale, UI scale `%`, clickable Theme chip, `Copy Diag`.

## Keyboard Shortcuts

| Shortcut | Action |
|---|---|
| `Ctrl+K` / `F3` | Open Command Palette |
| `Ctrl+Shift+T` | Toggle Dark / Light theme |
| `Ctrl+=` / `Ctrl+-` / `Ctrl+0` | Zoom UI In / Out / Reset (100%) |
| `Ctrl+B` / `Ctrl+I` / `Ctrl+J` | Toggle Outliner / Inspector / Bottom Dock |
| `F` | Frame Model |
| `G` | Toggle Grid & Axes |
| `W` | Toggle Wireframe |

## Screenshot CLI Flags

```text
blackbird-ui [file.json]            positional: saved run / project / scene, routed by content
--scene <scene.json>                open a scene (no solve)
--run <run.json>                    open a saved run
--bracket-doc <document.json>       structural results document
--theme dark|light
--ui-scale 0.85..=2.0
--density compact|comfortable
--backdrop match_theme|studio_dark|studio_light|outdoor_sky
--workspace Model|Mesh|Setup|Solve|Results|Agent
--open-palette
--open-launcher
--open-materials [--select-material <name>]
--probe-state solve-running|invalid-input|stale-results|save-reopen
--camera-azimuth <deg> --camera-elevation <deg>
--screenshot-size WxH
--screenshot-out <path.png>
--version | --help                  headless, no window
```

Arguments are strict: an unknown flag, a value flag without a value, a
second positional file, or a bogus enum/scale value refuses by name
with exit code 2 before any window opens. `--screenshot-out` writes a
verified PNG (non-blank frame, file exists, plausible size; any stale
file at the path is removed first) and prints
`blackbird-ui: screenshot <path> (WxH, N bytes)`; a blank frame or a
failed write exits 3 with a named `screenshot_*` error. A GUI that
cannot start (no display/GPU adapter) exits 1 with guidance. A
headless screenshot therefore needs Xvfb plus a software Vulkan/GL
adapter (Mesa lavapipe/llvmpipe) and `libxkbcommon-x11` on Linux.
