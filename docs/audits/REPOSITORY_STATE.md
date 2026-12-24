# Repository State Audit — Phase 0

Date: 2026-12-24
Audited commit: `5207a31` (`feat(ui,scene): inspector parametric editing, solve-current-scene + agent panel, rocket/drone scene components`)
Branch: `main`

This is a factual snapshot of the workspace before any Phase 1+ change.
It contains observations and findings only; nothing here claims a gate passed
that `blackbird verify` did not measure.

## 1. Workspace shape

- Workspace root: `Cargo.toml` (resolver 2, edition 2021, version `0.1.0`,
  licence `MIT OR Apache-2.0`). Toolchain pinned by `rust-toolchain.toml`
  to Rust `1.98.1` with `clippy` and `rustfmt`.
- 21 workspace crates under `crates/`:

| Crate | `.rs` files | Approx. lines | Binary / role |
|---|---:|---:|---|
| `blackbird-cad` | 11 | 16,181 | CAD intake, repair, parametric bodies, vehicles, glTF, sketch/feature tree/mates |
| `blackbird-circuit` | 2 | 3,569 | SPICE-style MNA circuit solver |
| `blackbird-cli` | 3 | 12,796 | `blackbird` CLI |
| `blackbird-cluster` | 7 | 1,972 | distributed partition, comm, SU2 export |
| `blackbird-core` | 22 | 20,578 | scene contract, atmosphere, airfoil, governor, preflight, flight, ground, wind, launcher, project |
| `blackbird-daemon` | 2 | 2,553 | `blackbird-d` job daemon |
| `blackbird-data` | 2 | 1,114 | Open-Meteo/METAR import |
| `blackbird-emag` | 2 | 2,107 | 2D Maxwell FEM |
| `blackbird-ext-abi` | 6 | 2,542 | mod ABI contract |
| `blackbird-ext-host` | 16 | 11,403 | mod loader and host |
| `blackbird-gpu` | 16 | 9,341 | wgpu adapter ranking, LBM, kernels |
| `blackbird-live` | 9 | 5,400 | live steppers |
| `blackbird-mcp` | 3 | 7,963 | JSON-RPC MCP server (stdio + HTTP) |
| `blackbird-opt` | 2 | 948 | DOE, surrogate, NSGA-II |
| `blackbird-remote` | 7 | 2,789 | remote worker + client |
| `blackbird-rigid` | 16 | 25,298 | rigid-body dynamics, snapshots, live |
| `blackbird-script` | 5 | 3,203 | Rune 0.14.2 sandbox |
| `blackbird-solvers` | 25 | 27,923 | panel, VLM, BEMT, gust, unsteady, LBM, RANS, compressible, structures bridge, scene_run |
| `blackbird-structures` | 22 | 14,863 | FEA, modal, thermal, buckling, fatigue, fracture |
| `blackbird-ui` | 23 | 30,986 | `blackbird-ui` egui/wgpu GUI + library modules |
| `blackbird-vcs` | 13 | 5,685 | local content-addressed versioning |

- No `todo!()` or `unimplemented!()` macros found in any crate.
- 13 `#[ignore]`d tests across 4 crates (detailed in `TEST_COVERAGE.md`).

## 2. Current feature state (from AGENTS.md, cross-checked against the tree)

Honest labels used by the project: `design-only`, `draft`, `built`,
`compiled`, `run-proven`. Solver tiers:

- Tier 0 (2D panel + IBL + surrogate cross-check): built; attached flow only.
- Tier 1 (VLM + BEMT propwash + gust + unsteady): built; sideslip, sweep,
  dihedral, ground effect, gust, planform stations present.
- Tier 2 (D3Q19 LBM): CPU Poiseuille + GPU benchmark/proof; external-flow
  GPU LBM built with mesh voxelisation, Bouzidi walls, LES; S4 drag gate is
  **NOT met**.
- Tier 3 (RANS): structured SIMPLE FVM (laminar/steady, SA, k-omega SST)
  plus unstructured Gmsh `.msh` v2 import; S2/S3 gates are **NOT met**.
- Other solvers: compressible 1D Euler, structures FEA, rigid bodies,
  circuits, emag, acoustics, CHT, opt, live steppers, flight dynamics core.
- Extension system: ABI, host (builtin/declarative/rune/wasm/native/process
  backends), registry with load/unload/reload, slots, provenance.
- Launcher selection model (`blackbird-core::launcher`, `launcher.json`)
  wired to CLI/MCP/daemon/UI boot.
- Persistence: job queue, script task store, LBM task store (atomic temp +
  rename); `Project::save` uses plain `std::fs::write` (finding P6-1 below).

## 3. Build, test, CI state

- Windows build: mandatory wrapper `scripts/cargo-msvc.ps1` (clears global
  MinGW `CC`/`CXX` that otherwise cause `LNK1143`). Linux:
  `scripts/build-linux.sh headless|ui|all|verify`.
- CI `.github/workflows/ci.yml` (212 lines): jobs `tests` (6 crate groups ×
  Ubuntu/Windows), `clippy` (2 OS), `verify` (2 gate halves × 2 OS),
  `package` (alpha CLI bundle both OS), `mod-lifecycle` (gated).
  `cancel-in-progress: true` cancels runs on concurrent pushes.
- Last observed fully green CI run on the current line: run #104 on
  `171a2a40` (success, ~45m 40s, 20 success + 1 skipped by design).
- No `cargo fmt --check` job in CI.
- No GUI package job in CI (alpha bundle ships the CLI only).

## 4. Documentation inventory

`docs/` has 15 top-level markdown files: `AGENT_VEHICLE_WORKFLOW.md`,
`ALPHA_QUICKSTART.md`, `ARCHITECTURE.md`, `COMPRESSIBLE.md`,
`FLIGHT_DYNAMICS.md`, `FLUIDX3D_PARITY.md`, `HARDWARE_BASELINE.md`,
`KERNEL_MODS.md`, `MODULE_MAP.md`, `remote-worker.md`, `SCRIPTING.md`,
`STRUCTURES.md`, `UI_AUDIT.md`, `UI_DESIGN.md`, `VALIDATION_GATES.md`
(340,418 bytes), plus `screenshots/` (1 file) and `ui-screenshots/`
(12 files), and root `README.md`, `AGENTS.md`, `Plan.md`, `v2.md`,
`Mods.md`, `SECURITY.md`, `CONTRIBUTING.md`, `CODE_OF_CONDUCT.md`,
`NOTICE`. `docs/audits/` did not exist before this audit.

## 5. Findings

### RS-1 — `blackbird-ui/src/main.rs` is a monolith
- File / location: `crates/blackbird-ui/src/main.rs` (8,477 lines, 402,447 bytes as of `5207a31`).
- Actual behaviour: the GUI binary carries app state, scene building,
  lighting, inspection helpers, panels, menus, theme/scale bar, probes,
  screenshot capture and six inline test modules all in one file. Library
  modules already extracted: `camera`, `design`, `extensions_manager`,
  `gizmo`, `inspector_panel`, `measures`, `launcher_panel`, `lbm_panel`,
  `mesh_field`, `q_window`, `remote_panel`, `rigid_view`, `run_file`,
  `solve_panel`, `styled_plot`, `ui_kit`, `versioning_panel`, `viewport`,
  `vtu`, `workbench`, `workspace` (23 files, ~30,986 lines total).
- Expected: app/panels/probes/test modules split into library modules so
  the binary is a thin eframe entry point and tests run headless via
  `--lib`.
- Severity: Medium (maintainability, test isolation; no runtime fault).
- Correction: Phase 2 — extract coherent modules from `main.rs`
  (app state, menus, probes/tests) into `blackbird-ui` library files
  re-exported for `main.rs`, keeping every probe flag and screenshot path
  behaviour identical.
- Verification: existing `blackbird-ui --lib` + bin tests + `--mode-probe`,
  `--extensions-probe`, `--screenshot-out` still behave identically; count
  tests before/after.

### RS-2 — No undo/redo in the GUI
- File / location: `crates/blackbird-ui/src/` (no occurrence of
  `undo`/`redo`/`Undo`/`Redo` in any `.rs`).
- Actual behaviour: inspector parameter editing (`inspector_panel.rs`) and
  scene edits mutate the in-memory scene with no history stack and no
  dirty-state model. `docs/UI_AUDIT.md` lists undo/redo and dirty state as
  gaps.
- Expected: reversible edit history around the scene mutation seam and an
  explicit dirty flag so closing/reopening does not silently lose edits.
- Severity: Medium (usability/data loss risk).
- Correction: Phase 2 — add a pure, headless-tested edit-history model
  (snapshot-based, bounded depth) in `blackbird-ui` and route inspector
  edits through it; expose dirty state to the window title/close guard.
- Verification: unit tests for apply/undo/redo/dirty/bounded history and
  that an inspector edit round-trips through the model.

### RS-3 — `Project::save` is not atomic
- File / location: `crates/blackbird-core/src/project.rs:160-173`
  (`std::fs::write(path, contents)?;` at line 171).
- Actual behaviour: saving truncates the destination and writes directly;
  a crash or full disk mid-write leaves a truncated/corrupt project file
  with no backup. Daemon/MCP stores already use temp-file + rename.
- Expected: write to a sibling temp file, fsync/rename over the target
  atomically, and keep a recoverable backup; validate on load and report
  corruption by name.
- Severity: High (data loss on interrupted save).
- Correction: Phase 6 — atomic temp+rename save, optional backup rotation,
  load-time corruption diagnostics with schema/version checks; tests for
  interrupted-write simulation and corrupt input refusal.
- Verification: new unit tests in `blackbird-core` (temp cleanup, atomic
  replace, corrupt JSON naming a field, backup restore), workspace tests.

### RS-4 — GUI is not part of distribution packaging
- File / location: `scripts/package-alpha.ps1`, `scripts/package-alpha.sh`,
  `.github/workflows/ci.yml` (`package` job).
- Actual behaviour: packaging stages the `blackbird` CLI binary, example
  scenes and quickstart; `blackbird-ui` is built/checked in tests but no
  GUI bundle, desktop entry, icon or run script is produced, and CI has no
  GUI package job.
- Expected: a runnable GUI bundle for Windows and Linux with the binary,
  scene examples, desktop entry/icon (Linux), and a start script, built in
  CI as its own artifact.
- Severity: Medium (distribution completeness).
- Correction: Phase 4 — extend package scripts or add dedicated GUI package
  scripts with a shared manifest; add a CI job; document launch and
  software-rendering fallback.
- Verification: staged bundle smoke run on Windows (headless probe flag)
  and CI artifact presence; scripts syntax-checked.

### RS-5 — RANS/LBM validation gaps remain red-labelled
- File / location: `docs/VALIDATION_GATES.md`, `AGENTS.md` §10, ignored
  tests `crates/blackbird-solvers/src/unstructured_rans.rs`
  (`ladson_naca0012_re6e6_validation_study`), `crates/blackbird-gpu/tests/cylinder_drag_grid_study.rs`.
- Actual behaviour: S2 Ladson drag is +45.6 counts vs ≤5 target; S3 grid
  change 14.86%→10.80% vs <3%; S4 cylinder Cd 1.0954 (−8.7% vs 1.2,
  drift 7.3%). Long runs (~17 h) are out of scope for this plan.
- Expected: gates stay honestly red; diagnostics and reporting improve
  without claiming validation.
- Severity: High (scientific validity, known and labelled).
- Correction: Phase 3 — common `BenchmarkReport` structure, grid/iteration
  diagnostics surfaced in receipts and docs; no tolerance changes and no
  optimism.
- Verification: unit tests for the report structure; `blackbird verify`
  output unchanged in verdict; docs updated with accurate labels.

### RS-6 — No formatting check and no summary/release-gate job in CI
- File / location: `.github/workflows/ci.yml`.
- Actual behaviour: CI runs tests, clippy, verify halves and package;
  nothing enforces `cargo fmt --check`, and there is no aggregate summary
  job that fails the workflow when any leg fails or reports the release
  gate.
- Expected: formatting check where the tree is formatted, and an aggregate
  summary job giving one clear release-gate verdict.
- Severity: Low–Medium (consistency, release signal).
- Correction: Phase 1 — measure `cargo fmt --check` state first; add the
  fmt job only if the tree is clean or make a formatting pass as its own
  commit; add a `summary` job that depends on all legs and fails on any
  failure; add regression tests for the fixed defects.
- Verification: action YAML validated by running CI or a local lint;
  summary job logic unit-reviewed; regression tests pass locally.

### RS-7 — Extension host has no in-flight reference guard on unload
- File / location: `crates/blackbird-ext-host/src/registry.rs`
  (`pub fn unload` at line 1054, `reload` at line 1098, `generation` at
  line 329).
- Actual behaviour: `unload`/`reload` mutate the registry under the
  caller's lock and bump `generation`; there is no lease/borrow count that
  refuses an unload while a capability call is in flight, and `memory_bytes`
  is reported per backend (native/process = 0) without tracking mapped
  shadow files as a named figure.
- Expected: an unload while a call is in flight returns a named `Busy`
  refusal instead of freeing under the caller; memory accounting names
  what is held (source text, pack text, shadow copies).
- Severity: Medium (lifecycle safety / observability).
- Correction: Phase 5 — add a call-lease counter (RAII guard) consulted by
  `unload`/`reload`, with a named error; extend memory accounting and
  tests.
- Verification: concurrency-style unit test with a lease held during
  unload; existing registry/mod tests remain green.

### RS-8 — No performance report with measured profiling evidence
- File / location: `scripts/measure-ram.ps1` exists; no
  `docs/PERFORMANCE_REPORT.md`, no profiling script.
- Actual behaviour: RAM baseline was measured and reported in
  `docs/KERNEL_MODS.md`; no repeatable profiling harness captures timings
  (solver runs, startup, verify subsets, packaging) into a report.
- Expected: a repeatable script that measures and writes
  `docs/PERFORMANCE_REPORT.md` metrics using real measured numbers only.
- Severity: Low–Medium (observability).
- Correction: Phase 8 — add a measurement script and report with actual
  measurements on this host; label everything "measured on Dell G15 5530"
  with date, never estimate disguised as measured.
- Verification: script run reproduces the numbers in the report.

### RS-9 — Security posture is policy-only, no audit document
- File / location: `SECURITY.md`; `crates/blackbird-ext-host`,
  `blackbird-mcp` (`src/http.rs`, path scoping), `blackbird-script`,
  `blackbird-cad` parsers, `blackbird-remote` bundle handling.
- Actual behaviour: `SECURITY.md` defines reporting and scope; individual
  guards exist (token env, path scoping, size caps, budget checks) but
  there is no consolidated `docs/SECURITY_AUDIT.md` mapping threats to
  code locations, tests and gaps.
- Expected: an audit doc listing attack surfaces, existing mitigations,
  tests, residual risks, and any fixes needed.
- Severity: Medium (assurance).
- Correction: Phase 9 — write `docs/SECURITY_AUDIT.md`, add tests for
  path escape, token handling, temp-file/symlink safety where missing.
- Verification: new tests pass; doc references real file/line locations.

## 6. Deliverables present after Phase 0

- `docs/audits/REPOSITORY_STATE.md` (this file)
- `docs/audits/DEPENDENCY_AUDIT.md`
- `docs/audits/FEATURE_COMPLETENESS.md`
- `docs/audits/TEST_COVERAGE.md`
- `docs/audits/RELEASE_READINESS.md`
