# Release Readiness Audit — Phase 0

Date: 2026-12-24
Audited commit: `5207a31`

This audit assesses what stands between the current tree and a credible
`0.1.0` alpha release for engineers who will run the CLI and GUI, and what
can honestly be claimed today.

## 1. What works today

- `blackbird` CLI covers all documented subcommands; JSON on stdout,
  tracing on stderr; deterministic receipts with SHA-256 hashes.
- `blackbird verify` gate harness with ten groups; canonical/airfoil/scene/
  structures/live/tier/demo/reference_library/rigid run in CI, GPU bench
  skips cleanly when no adapter.
- Alpha CLI bundle built locally and in CI for Windows and Linux
  (`blackbird-alpha-0.1.0-win-x64.zip` 13.6 MB; CI artifacts ~14–15 MB),
  smoke-run on both example scenes in CI.
- GUI builds and has headless probes plus screenshots; library modules
  for major panels.
- Extension system, daemon, MCP server (stdio + HTTP), remote worker, VCS,
  launcher selection model implemented with tests.
- Honest red gates documented: S2 (Ladson drag), S3 (RANS grid study),
  S4 (GPU-LBM cylinder drag); not claimed as validated.

## 2. Release-blocking or release-quality findings

### RR-1 — No GUI distribution artifact
- File / location: `scripts/package-alpha.ps1`, `scripts/package-alpha.sh`,
  `.github/workflows/ci.yml` `package` job, `docs/ALPHA_QUICKSTART.md`.
- Actual behaviour: only the CLI is packaged; GUI users must build from
  source with Rust 1.98.1 (heavy MSVC toolchain on Windows).
- Expected: GUI bundle per OS (binary + example scenes + quickstart/readme
  + launch script; Linux `.desktop` + icon), CI artifact, documented
  software-rendering fallback (`WGPU_BACKEND` / no GPU adapter).
- Severity: High for GUI release readiness.
- Correction: Phase 4 — add GUI package scripts and CI job; verify staged
  binary runs headlessly (e.g. `--screenshot-out` under a windowing session
  or `--help`/probe smoke where a display exists; honest note if headless
  runner cannot open a window).
- Verification: local Windows zip staged and inspected; CI artifact exists;
  quickstart updated and commands checked.

### RR-2 — Project save can lose data
- File / location: `crates/blackbird-core/src/project.rs:171`.
- Actual behaviour: non-atomic direct write.
- Expected: atomic save + backup + corruption diagnostics.
- Severity: High (data loss).
- Correction: Phase 6.
- Verification: new tests; existing project tests green.

### RR-3 — No consolidated security audit
- File / location: `SECURITY.md`, `docs/` (no `SECURITY_AUDIT.md`).
- Actual behaviour: policy only; guards scattered and untested in places.
- Expected: `docs/SECURITY_AUDIT.md` with threat surface → code → test →
  residual risk mapping.
- Severity: Medium.
- Correction: Phase 9.
- Verification: doc present; new tests pass.

### RR-4 — No performance report
- File / location: `docs/` (no `PERFORMANCE_REPORT.md`), `scripts/`.
- Actual behaviour: RAM baseline in `KERNEL_MODS.md` only.
- Expected: repeatable profiling script + `docs/PERFORMANCE_REPORT.md` with
  real measured numbers (startup, RAM, solve timings, binary sizes, package
  sizes, CI leg durations) labelled with host and date.
- Severity: Medium.
- Correction: Phase 8.
- Verification: script output matches report numbers.

### RR-5 — Validation gates red and must not be overclaimed
- File / location: `AGENTS.md` §10, `docs/VALIDATION_GATES.md`, ignored
  grid-study/Ladson tests.
- Actual behaviour: S2/S3/S4 red; AVL numbers comparison deferred; Colab
  notebook unexecuted; pixel oracle absent.
- Expected: release notes and `RELEASE_READINESS.md` state these plainly;
  no tolerance weakening.
- Severity: High (honesty/validity).
- Correction: Phase 3 diagnostics + Phase 7 summary table + Phase 10
  readiness report.
- Verification: final docs match measured evidence.

### RR-6 — CI has no summary gate and no fmt job
- File / location: `.github/workflows/ci.yml`.
- Actual behaviour: no aggregate verdict job; formatting unenforced;
  `cancel-in-progress` can cancel long legs on frequent pushes.
- Expected: summary job; fmt decision recorded; final release commit has a
  completed green run.
- Severity: Medium.
- Correction: Phase 1; Phase 10 confirms final run.
- Verification: CI run on final commit.

### RR-7 — Extension unload lifecycle safety
- File / location: `crates/blackbird-ext-host/src/registry.rs:1054,1098`.
- Actual behaviour: no in-flight guard; memory accounting incomplete.
- Expected: `Busy` refusal + named memory accounting + tests.
- Severity: Medium.
- Correction: Phase 5.
- Verification: new tests + `mods_gates` green.

### RR-8 — Documentation drift
- File / location: `docs/ARCHITECTURE.md` (5,225 bytes; predates many
  crates/features), `README.md`, `AGENTS.md`, `docs/VALIDATION_GATES.md`.
- Actual behaviour: `AGENTS.md` is current and detailed; `ARCHITECTURE.md`
  is short relative to the 21-crate system; launcher and recent UI modules
  are absent from user docs; gates doc lacks a top summary.
- Expected: `docs/ARCHITECTURE.md` updated to the real crate graph, data
  flow, launcher, persistence, extension model; README/quickstart mention
  GUI; gates summary at top; `IMPLEMENTATION_STATUS.md` and
  `RELEASE_READINESS.md` at the end.
- Severity: Medium.
- Correction: Phase 7 + Phase 10.
- Verification: doc cross-check against `Cargo.toml` files and `--help`.

### RR-9 — Packages not teammate-verified
- File / location: `dist/blackbird-alpha-0.1.0-win-x64.zip` (gitignored),
  CI artifacts.
- Actual behaviour: locally smoke-tested; no teammate has run it.
- Expected: keep label honest until someone does; document what was tested
  here (extracted zip commands and outputs).
- Severity: Info (process).
- Correction: Phase 4/10 note in readiness report; no claim of teammate
  verification.
- Verification: recorded command outputs.

### RR-10 — GUI visual state not assessed in this environment
- File / location: `crates/blackbird-ui`, `docs/ui-screenshots/`.
- Actual behaviour: screenshots exist from teammates; headless probes
  assert state transitions; no pixel oracle.
- Expected: keep honest in release notes; no visual claim beyond what
  probes/screenshots show.
- Severity: Info.
- Correction: Phase 10 readiness doc states the limitation.
- Verification: doc text.

## 3. Toolchain and platform requirements

- Rust 1.98.1 stable pinned (`rust-toolchain.toml`), `clippy`, `rustfmt`.
- Windows: MSVC (`x86_64-pc-windows-msvc`); MinGW `CC`/`CXX` must be
  cleared (wrapper `scripts/cargo-msvc.ps1`). GUI needs a windowing desktop
  session for interactive use; software rendering via wgpu fallback.
- Linux: `scripts/build-linux.sh`; GUI needs Vulkan/GL or llvmpipe.
- Optional external tools (never linked): Gmsh 4.12.1, FreeCAD/`freecadcmd`
  for STEP/B-rep; not required for core runs.

## 4. Current honest release labels (pre-Phase 1)

- **CLI alpha bundle**: built, locally smoke-tested, CI-built for both OSes;
  not teammate-verified.
- **GUI**: built in source, not packaged, not externally verified.
- **Physics validation**: Phase 0 gates green in `verify`; S2/S3/S4 red.
- **Persistence**: works for normal saves; not crash-safe (RR-2).
- **Extensions**: broad system built; unload lifecycle hardening pending.
- **Security**: policy present; consolidated audit pending.
- **Performance**: RAM baseline measured; full report pending.

## 5. Target exit state for Phase 10

- All Phase 0–10 deliverables exist and are linked from
  `docs/IMPLEMENTATION_STATUS.md`.
- Every fixed defect has a passing test; workspace clippy clean; tests
  green on the final commit.
- CLI and GUI packages produced (Windows + CI Linux) and smoke-checked to
  the extent the host allows, with honest verification status.
- S2/S3/S4 remain explicitly red; no tolerance or gate weakened.
- Final CI run on the release commit either completed green or its
  cancellation/failure is reported with the exact status.
