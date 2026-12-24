# Test Coverage Audit — Phase 0

Date: 2026-12-24
Audited commit: `5207a31`

This audit records how the workspace is tested, what CI runs, what is
intentionally ignored, and where the gaps are. Test counts below are from
existing documentation and CI evidence where not re-run in this phase; a
Phase 1 run records fresh counts.

## 1. Test suites in the workspace

- Inline `#[cfg(test)]` modules per file across all 21 crates.
- Integration test files under `crates/*/tests/`:
  - `blackbird-cli/tests/cli_integration.rs`, `scene_hashes.rs`
  - `blackbird-ext-host/tests/mods_gates.rs` (38 tests; two cargo-backed
    lifecycle gates env-gated with `BLACKBIRD_RUN_CARGO_MOD_GATES=1`)
  - `blackbird-gpu/tests/cylinder_drag_grid_study.rs`, `wing_grid_study.rs`
  - `blackbird-live/tests/` (verification gates)
  - `blackbird-mcp` HTTP tests (in `src/http.rs`)
  - `blackbird-rigid` snapshot/live tests
  - `blackbird-script/tests/scripting_suite.rs`
  - `blackbird-structures` material/solver tests
- UI: library tests (`blackbird-ui --lib`, ~165 at last count) plus binary
  tests (probes, screenshots, live mod tests); probe binaries exercise
  `--mode-probe`, `--extensions-probe`, `--phase3-probe`.

## 2. CI coverage (`.github/workflows/ci.yml`)

| Job | Matrix | What it runs |
|---|---|---|
| `tests` | 2 OS × 6 groups (core, solvers, runtime, extensions, cli, ui) | `cargo test` per crate group, `--locked`; failed-test log artifacts |
| `clippy` | 2 OS | `cargo clippy --workspace --all-targets --locked -- -D warnings` |
| `verify` | 2 OS × 2 groups | `blackbird verify --group …` half 1 (canonical, airfoil, scene, tier, gpu_lbm_bench, script example) and half 2 (structures, live, demo, reference_library, rigid) |
| `package` | 2 OS | release CLI build + alpha bundle staging + smoke run on example scenes + artifact upload |
| `mod-lifecycle` | 2 OS, gated | user-built native `.dll` and `.wasm` lifecycle gates + `wasmtime-jit` lib leg; runs on schedule, manual dispatch, `mods` label, or `[mods]` push message |

Not in CI: `cargo fmt --check`; GUI package; a summary/release-gate job.

Last fully green run observed: run #104 on `171a2a40` (20 success + 1
skipped), 45m 40s total. Heavy legs: `tests (ubuntu, solvers)` 45.2m,
`verify (windows, systems)` 36.3m, `tests (windows, solvers)` 34.2m.

## 3. Intentionally ignored tests (13)

| File | Test | Reason |
|---|---|---|
| `blackbird-data/src/lib.rs` | `refresh_committed_weather_hashes` | rewrites `data/weather_*.json`; run by hand after a format change |
| `blackbird-ext-host/src/wasm_tests.rs` | `the_engine_cost_is_measured_not_gated` | cost measurement, not a gate |
| `blackbird-ext-host/tests/mods_gates.rs` | cargo-backed lifecycle gates | env-gated skip unless `BLACKBIRD_RUN_CARGO_MOD_GATES=1` (run in CI `mod-lifecycle`) |
| `blackbird-ext-host/tests/mods_gates.rs` | wasm lifecycle gate | env-gated skip unless `BLACKBIRD_RUN_CARGO_MOD_GATES=1` |
| `blackbird-gpu/tests/cylinder_drag_grid_study.rs` | `cylinder_re25000_drag_grid_study` | needs GPU adapter, minutes; S4 |
| `blackbird-gpu/tests/cylinder_drag_grid_study.rs` | `cylinder_re25000_blockage_study` | needs GPU adapter, minutes |
| `blackbird-gpu/tests/wing_grid_study.rs` | `gpu_wing_naca0012_grid_study` | needs GPU adapter, minutes; S3 |
| `blackbird-solvers/src/scene_run.rs` | `airfoil_rans_drag_converges_before_the_iteration_budget` | ~25 min debug iteration study |
| `blackbird-solvers/src/scene_run.rs` | `airfoil_rans_drag_grid_study` | ~2 min grid study |
| `blackbird-solvers/src/unstructured_rans.rs` | `ladson_naca0012_re6e6_validation_study` | long Ladson validation run; S2 |

(Counts by crate from the grep: data 2, ext-host 4, gpu 4, solvers 3 —
some matches are doc comments referencing `#[ignore]`.)

## 4. Findings

### TC-1 — `cargo fmt --check` not enforced
- File / location: `.github/workflows/ci.yml`; workspace.
- Actual behaviour: no fmt job or step; formatting is convention-only.
- Expected: formatted tree with an enforced check, or an explicit statement
  that formatting is not enforced.
- Severity: Low.
- Correction: Phase 1 — run `cargo fmt --check` locally; if clean, add a
  fmt job; if not, decide whether to format (large diff risk while
  teammates are active) — if formatting would churn teammate files heavily,
  add the job only after a dedicated formatting pass or document the
  decision instead of adding a failing gate.
- Verification: local `cargo fmt --check` exit code; CI job list.

### TC-2 — No CI aggregate summary / release-gate job
- File / location: `.github/workflows/ci.yml`.
- Actual behaviour: each job reports independently; there is no single
  job that consumes all results and emits a release-gate verdict.
- Expected: a final `summary` job (`needs:` all others, `if: always()`)
  that fails when any needed job failed/cancelled (excluding intentional
  skips), prints a per-job result table and group verify status.
- Severity: Low–Medium.
- Correction: Phase 1 — add the job with a small script step (jq-free
  shell) and keep `mod-lifecycle` optional.
- Verification: YAML parses; check with next CI run.

### TC-3 — Regression tests for recently fixed defects are thin in places
- File / location: `crates/blackbird-mcp/src/lib.rs` /
  `crates/blackbird-ui/src/main.rs` (fixes `85db177`, `ab85e56`).
- Actual behaviour: both fixes added/strengthened tests; but there are no
  dedicated regression tests yet for the defects this plan will fix
  (undo/redo, atomic save, unload guard, HTTP token/path escapes beyond
  existing ones).
- Expected: every defect fixed in Phases 2–9 has a test that fails before
  and passes after.
- Severity: Medium (process gap).
- Correction: Phases 2–9 add tests with each fix; Phase 1 adds regression
  tests where a defect is already reproducible (e.g. `Project::save`
  truncation simulation test can be deferred to Phase 6 with its fix).
- Verification: test files/names listed in each phase report.

### TC-4 — `verify` gate coverage depends on `cancel-in-progress`
- File / location: `.github/workflows/ci.yml:12-15`.
- Actual behaviour: `cancel-in-progress: true` on branch concurrency means
  frequent pushes by multiple agents cancel long-running verify/solvers
  legs; the last run on a commit may never complete.
- Expected: at least one fully green run on the final release commit; for
  active development the cancellation is desirable to save minutes.
- Severity: Low (process; decided to keep cancellation and require a final
  green run on the release commit).
- Correction: no workflow change in Phase 1; in Phase 10 verify the final
  commit's CI run completes green (or document cancellation honestly).
- Verification: run status on final commit.

### TC-5 — Long solver validation tests not runnable in routine CI
- File / location: ignored tests listed in §3.
- Actual behaviour: S2/S3/S4 grid studies and the Ladson run need GPU or
  ~17 h; out of routine CI by design.
- Expected: remain manual/ignored, documented with exact commands and
  current measured numbers.
- Severity: Info (accepted limitation).
- Correction: Phase 3 documents the common benchmark report + exact
  commands; Phase 7 status table keeps them red.
- Verification: docs cite the test names and commands.

### TC-6 — UI binary tests are embedded in `main.rs`
- File / location: `crates/blackbird-ui/src/main.rs` (test modules from
  ~line 514 through end: `display_wing_tests`, `aircraft_geometry_tests`,
  `png_tests`, `screenshot_size_tests`, `extensions_probe_tests`,
  `live_mod_tests`).
- Actual behaviour: headless-testable modules live in the binary crate and
  cannot be imported by library tests; `cargo test -p blackbird-ui --lib`
  skips them.
- Expected: pure logic tests in library modules; binary keeps only tests
  that genuinely need the binary (probes).
- Severity: Low–Medium.
- Correction: Phase 2 — move logic-only test modules with the helpers they
  test into library modules; keep probe tests in bin.
- Verification: test counts before/after (`--lib` rises, bin keeps probe
  tests) and all pass.

### TC-7 — Coverage of new Phase 0-10 features must keep `--locked`
- File / location: CI all jobs use `--locked`.
- Actual behaviour: good — any manifest change must update `Cargo.lock`.
- Expected: keep.
- Severity: Info.
- Correction: none; this plan adds no new third-party crates.
- Verification: CI passes with `--locked`.

## 5. Baseline commands for later phases

Local (Windows, wrapper clears MinGW env):

```
cmd /c "C:\Users\DELL\AppData\Local\Temp\opencode\ct-e.cmd test -p <crate> --offline --locked -j 2"
cmd /c "C:\Users\DELL\AppData\Local\Temp\opencode\ct-e.cmd clippy -p <crate> --all-targets -- -D warnings --offline --locked"
cmd /c "C:\Users\DELL\AppData\Local\Temp\opencode\ct-e.cmd run --release --bin blackbird -- verify --group <g> --offline --locked"
```

Before each phase commit: narrowest tests → crate tests → clippy → commit.
