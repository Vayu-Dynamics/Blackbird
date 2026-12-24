# CI Pipeline

Date: 2026-12-24
Workflow: `.github/workflows/ci.yml`

This document describes the CI jobs, what each one guards, and the explicit
formatting decision. It is kept in sync with the workflow file.

## Jobs

| Job | Matrix | Purpose |
|---|---|---|
| `tests` | 2 OS × 6 crate groups (`core`, `solvers`, `runtime`, `extensions`, `cli`, `ui`) | `cargo test --locked --no-fail-fast` per group; failed-test lines are emitted as check-run annotations and `test.log` is uploaded on failure. |
| `clippy` | 2 OS | `cargo clippy --workspace --all-targets --locked -- -D warnings`. Warnings are errors. |
| `verify` | 2 OS × 2 halves (`gates`, `systems`) | `blackbird verify` gate harness in release mode plus the Rune polar-sweep script check/run. |
| `package` | 2 OS | Builds the release CLI **and** `blackbird-ui` GUI, stages the alpha bundle (`scripts/package-alpha.ps1` / `.sh`) including the GUI binary and launcher/desktop files, checks `blackbird-ui --version` headlessly, smoke-runs the staged CLI on both example scenes, uploads `blackbird-alpha-<OS>-x64`. |
| `summary` | Ubuntu | Release gate: `needs: [tests, clippy, verify, package]`, `if: always()`; fails unless every required leg is `success`. Runs the policy checks below. Prints a per-leg table to the job summary. |
| `mod-lifecycle` | 2 OS, gated | User-built native `.dll` and `.wasm` lifecycle gates plus the `wasmtime-jit` library test leg. Runs only on schedule, manual dispatch, a `mods` PR label, or a push message containing `[mods]`. Not a dependency of `summary` because it is intentionally skipped on ordinary pushes. |

## Policy checks (in `summary`)

1. **Do-not-take crates**: grep `Cargo.lock` for the AGENTS.md §4 banned
   crate names (`pravash`, `oxiphysics`, `lbm-rs`, `bevy-sph`, `fvx`,
   `deep_causality_cfd`, `nsbu-solver`, `occt-sys`, `opencascade-rs`,
   `fornjot`, `voxelize-rs`, `hdf5`, `ocl`, `vulkano`, `rust-gpu`, `gpgpu`,
   `rust-cuda`, `cust`). Any exact `name = "<crate>"` line fails the job.
2. **No unfinished macros**: grep `crates/**/*.rs` for `todo!(` or
   `unimplemented!(`. Any hit fails the job.

Both checks are cheap (a few seconds) and run only in `summary`, so they
add no time to the test legs.

## Formatting decision

`cargo fmt --check` is **not** a CI gate at this time.

- Measured 2026-12-24 on `3aa93ff`: `cargo fmt --all -- --check` reports
  diffs in **180 files** (3137 diff hunks). The workspace has never been
  rustfmt-clean; formatting is convention-only per `.editorconfig`.
- Adding the gate without reformatting would fail every run; running
  `cargo fmt --all` as a mass commit would touch most of the tree and
  collide with the concurrent teammate work on `main`.
- Revisit once active parallel edits settle: run `cargo fmt --all` as a
  standalone commit with no logic changes, then add a `fmt` job. Until
  then this is recorded debt (see `docs/audits/TEST_COVERAGE.md`, TC-1).

## Concurrency and cancellation

- `concurrency.group` is per workflow and ref with `cancel-in-progress:
  true`, so a new push cancels an older in-progress run. With several
  agents pushing, long legs (solvers, verify systems) can be cancelled
  mid-flight; their conclusion is `cancelled`, not `failure`.
- Release rule: the final release commit must have a completed green run;
  cancelled intermediate runs are not evidence either way.

## Local equivalents

```powershell
# Windows (clears MinGW CC/CXX and loads MSVC env)
.\scripts\cargo-msvc.ps1 test --workspace --locked
.\scripts\cargo-msvc.ps1 clippy --workspace --all-targets -- -D warnings
.\scripts\cargo-msvc.ps1 run --release --bin blackbird -- verify
```

```bash
# Linux
./scripts/build-linux.sh verify
```
