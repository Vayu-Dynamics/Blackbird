# Feature Completeness Audit — Phase 0

Date: 2026-12-24
Audited commit: `5207a31`

This audit compares the features promised by the project's own documents
(`Plan.md`, `AGENTS.md`, `docs/MODULE_MAP.md`, `docs/UI_AUDIT.md`) against
what exists in the code. Status labels follow project convention:
`design-only` / `draft` / `built` / `compiled` / `run-proven`. A "built"
label here means code + tests exist at the audited commit; it does not mean
a validation gate passed.

## 1. Summary table

| Area | State at audit | Notes |
|---|---|---|
| 2D panel + IBL + surrogate cross-check | built | attached flow only; stall out of scope |
| VLM (sweep, dihedral, sideslip, gust, ground, planform) | built | sweep/dihedral/sideslip bands named; not validated vs AVL numbers |
| BEMT propulsion / propwash | built | jet engine refused by name |
| Gust / unsteady | built | unsteady has its own gust path |
| Compressible 1D Euler | built | shock tube scene + CLI; quasi-1D nozzle library-only; GPU/2D design-only |
| RANS structured | built | coarse demo mesh; drag-only headline |
| RANS unstructured Gmsh import | built (S1 letter met) | S2/S3 gates **NOT met** |
| GPU LBM external flow (S4) | built code | S4 gate **NOT met** |
| Structures FEA/modal/thermal/buckling/fatigue/fracture/composite | built | materials DB; explicit dynamics |
| Rigid bodies + live + snapshot | built | many cycle-10 limits labelled |
| Circuit / emag / acoustics / CHT / opt | built | library + CLI/MCP surfaces |
| Flight dynamics 6-DoF | built core; linearisation/autopilot/JSBSim **design-only** | `docs/FLIGHT_DYNAMICS.md` |
| Scripting (Rune) | built | 8 modules, budgets, path scoping |
| Extension system | built | no in-flight unload guard (finding RS-7) |
| Live tier | built | 10 gates |
| Local VCS | built | 20 acceptance tests |
| Remote worker + Colab generator | built; Colab execution **not run here** | notebook generation only |
| MCP server | built | stdio + HTTP; no SSE/session id |
| Daemon | built | JSON store + REST |
| CAD intake/repair/bodies/vehicles/STEP/glTF/mates/sketch | built | glTF P2 partial per AGENTS §19 |
| GUI | built | large monolith; no undo/redo; packaging missing |
| Launcher selection model | built | profiles, dependency closure, CLI/MCP/daemon/UI boot |
| Persistence | built | project save non-atomic (finding RS-3) |
| Packaging | CLI alpha only | GUI bundle missing (finding RS-4) |
| Performance report | missing | finding RS-8 |
| Security audit doc | missing | finding RS-9 |

## 2. Findings

### FC-1 — GUI undo/redo and dirty-state editing absent
- File / location: `crates/blackbird-ui/src/inspector_panel.rs`,
  `crates/blackbird-ui/src/main.rs`; `docs/UI_AUDIT.md` gap list.
- Actual behaviour: parametric inspector edits mutate the scene in place;
  no undo/redo history, no dirty flag, no close-time warning.
- Expected: edit history + dirty state; Ctrl+Z/Ctrl+Shift+Z/Y; dirty marker
  in window title; unsaved changes guard.
- Severity: Medium.
- Correction: Phase 2 — add a pure `EditHistory` model in `blackbird-ui`
  (bounded snapshot stack, `apply`, `undo`, `redo`, `is_dirty`,
  `mark_saved`), route scene mutations through it, bind shortcuts, test
  headlessly.
- Verification: unit tests for push/undo/redo/dirty/reset/limit; existing
  UI tests green.

### FC-2 — GUI is a single 8,477-line `main.rs`
- File / location: `crates/blackbird-ui/src/main.rs`.
- Actual behaviour: app state, menus, panels glue, probes, screenshot
  handling and tests in one file; library split started (21 modules) but
  `main.rs` still dominates.
- Expected: panels/probes/tests in library modules; `main.rs` thin entry.
- Severity: Medium (maintainability).
- Correction: Phase 2 — extract cohesive pieces (e.g. probe runner, test
  modules that can be headless, scene helpers) into `blackbird-ui/src/`
  modules; keep binary behaviour identical.
- Verification: same test count green (`--lib` + bin); manual flags
  `--help` unchanged; no behaviour change.

### FC-3 — GUI not packaged or documented for users
- File / location: `scripts/package-alpha.ps1`, `scripts/package-alpha.sh`,
  `docs/ALPHA_QUICKSTART.md`, CI `package` job.
- Actual behaviour: alpha bundle contains CLI + examples only. Users who
  want the GUI must build from source (Rust 1.98.1 toolchain).
- Expected: GUI bundle (Windows zip, Linux tarball) with binary, examples,
  launcher script, Linux `.desktop` + icon; quickstart section; CI job.
- Severity: Medium.
- Correction: Phase 4.
- Verification: bundle build on Windows, CI artifact, quickstart commands
  verified; software-rendering fallback noted.

### FC-4 — `Project::save` non-atomic; no backup/recovery
- File / location: `crates/blackbird-core/src/project.rs:160-173`.
- Actual behaviour: direct `std::fs::write`.
- Expected: atomic replace + `.bak` backup + corruption-aware load.
- Severity: High.
- Correction: Phase 6.
- Verification: tests described in RS-3.

### FC-5 — Extension unload lacks in-flight guard and full memory accounting
- File / location: `crates/blackbird-ext-host/src/registry.rs`.
- Actual behaviour: unload/reload remove the capability table entry and
  increment generation; in-flight calls are not tracked. Native/process
  backends report 0 resident bytes.
- Expected: named `Busy` refusal while a call is in flight; documented
  memory accounting.
- Severity: Medium.
- Correction: Phase 5.
- Verification: lease-guard tests + existing 38 `mods_gates`.

### FC-6 — No common solver benchmark/diagnostic report structure
- File / location: `crates/blackbird-solvers/src/verify.rs`,
  `docs/VALIDATION_GATES.md`.
- Actual behaviour: validation results appear in free-form JSON per solver;
  S2/S3/S4 evidence lives mostly in ignored tests and the gates doc.
- Expected: a reusable `BenchmarkReport` structure (mesh/size, grid levels,
  iterations, reference, errors, verdict) in `blackbird-solvers` documented
  and testable; validation docs aligned; no gate verdict changes.
- Severity: Medium.
- Correction: Phase 3 — add the structure + constructors + unit tests and
  update docs honestly; do not alter S2/S3/S4 status.
- Verification: unit tests; `blackbird verify` verdict unchanged; docs
  consistent.

### FC-7 — Launcher/profile documentation drift risk
- File / location: `AGENTS.md` §7 launcher selection paragraph,
  `crates/blackbird-core/src/launcher.rs` (present at `5207a31`).
- Actual behaviour: launcher selection model exists and is wired to
  CLI/MCP/daemon/UI boot. No dedicated `docs/` page describes
  `launcher.json` schema, profiles and module ids for users.
- Expected: a concise user/developer doc section (earned in Phase 7 docs
  sync) referencing `blackbird launcher profiles|show|write|validate`.
- Severity: Low.
- Correction: Phase 7 — add launcher section to `docs/ARCHITECTURE.md` /
  README and verify against CLI `--help`.
- Verification: commands run locally match doc text.

### FC-8 — Validation gates doc is 340 KB and hard to navigate
- File / location: `docs/VALIDATION_GATES.md` (340,418 bytes).
- Actual behaviour: grows append-only with every cycle; status summary of
  open gates is buried among historical sections.
- Expected: a top-of-file current-status summary table (green/red per gate,
  measured numbers, date) kept in sync, rest left as history.
- Severity: Low (docs usability).
- Correction: Phase 7 — add/refresh a "Current gate status" summary near
  the top with honest statuses (S2/S3/S4 red); do not rewrite history.
- Verification: summary numbers match `AGENTS.md` and the latest recorded
  measurements.

### FC-9 — GUI visual verification remains manual
- File / location: `docs/UI_AUDIT.md`, `docs/UI_DESIGN.md`,
  `crates/blackbird-ui` probes.
- Actual behaviour: headless probes + screenshots exist; no pixel oracle.
- Expected for this plan: keep honest; no pixel gate claim; rely on
  headless tests and probes.
- Severity: Info.
- Correction: none (documented limitation); Phase 10 release readiness
  states it.
- Verification: n/a.

### FC-10 — Remote Colab notebook execution unverified
- File / location: `crates/blackbird-remote`, `docs/remote-worker.md`.
- Actual behaviour: notebook generator tested structurally; not executed on
  Colab here (no credentials/network).
- Expected: keep labelled "experimental / not executed here".
- Severity: Info.
- Correction: Phase 10 readiness doc repeats the label.
- Verification: doc text present.

## 3. Cross-phase target list

- Phase 2: FC-1, FC-2.
- Phase 3: FC-6.
- Phase 4: FC-3.
- Phase 5: FC-5.
- Phase 6: FC-4.
- Phase 7: FC-7, FC-8.
- Phase 8: performance report (see `REPOSITORY_STATE.md` RS-8).
- Phase 9: security audit (RS-9).
- Unchanged red gates: S2, S3, S4.
