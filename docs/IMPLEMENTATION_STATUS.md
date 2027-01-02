# Implementation Status — Master Engineering Plan

Date: 2026-12-24 (historical phase record; current status: `README.md` gate table + `docs/MODULE_MAP.md`, reconciled 2027-01-01)
Branch: `main` (tip at time of writing: `c8e8710`, built on `b1e49cc`)

This file records what the master implementation plan delivered, phase by
phase, with honest status labels. It complements `docs/audits/*` (Phase 0
findings) and `docs/RELEASE_READINESS.md` (final readiness verdict).

Status vocabulary: **done-built** (code + tests merged), **done-verified**
(checks run on the Dell host or observed in CI), **partial**, **blocked**,
**not implemented** (out of scope or deferred), **RED** (gate measured and
not met).

## Phase summary

| Phase | Deliverable | Status | Evidence |
|---|---|---|---|
| 0 | Audits: `docs/audits/{REPOSITORY_STATE,DEPENDENCY_AUDIT,FEATURE_COMPLETENESS,TEST_COVERAGE,RELEASE_READINESS}.md` | done-built | commit `3aa93ff` |
| 1 | CI/regression hardening: `.github/workflows/ci.yml` release-gate `summary` job, policy guards, `docs/CI_PIPELINE.md`, live-frame label test | done-built; CI run pending/observed history | commit `23edc99`; prior runs cancelled by later pushes, run for final tip tracked below |
| 2 | GUI polish: extracted testable helpers (`app_helpers.rs`), bounded undo/redo (`edit_history.rs`, 64 entries) wired in `blackbird-ui` | done-verified locally | commit `14614c6`; `blackbird-ui --lib` 208, `--bin` 31, clippy clean |
| 3 | Common benchmark report: `blackbird-solvers::benchmark` (`BenchmarkReport`, `AcceptanceStatus`, `VerificationLevel`, null for unmeasured) | done-verified locally | commit `bd517e0`; 3 unit tests; clippy clean |
| 4 | Packaging: `blackbird-ui` in Windows/Linux alpha bundles, launchers/desktop entry/icon, headless `--version`/`--help`, CI builds + smoke-checks GUI | done-verified on Windows; Linux script CI-only | commit `2b58128`; release build + package run (zip 32.3 MB, staged GUI `--version` ok); `bash` not available on host |
| 5 | Extension host safety: in-flight call tracking, `ExtHostError::Busy` refusing `unload`/`reload` during calls, counters released on success/error | done-verified locally | commit `925e0b8`; `blackbird-ext-host --lib` 51 pass / 1 ignored; `mods_gates` 38 pass; clippy clean |
| 6 | Project persistence: atomic save (temp + `sync_all` + backup + rename), explicit backup recovery (`load_with_recovery`, `recovered_from_backup`), UI logs recovery | done-verified locally | commit `b20a094`; 11 project tests (3 new) |
| 7 | Docs sync: `docs/ARCHITECTURE.md` rewritten (21 crates), README, `Mods.md`, `docs/CI_PIPELINE.md`, `docs/VALIDATION_GATES.md` status | done-built | commit `b1e49cc` |
| 8 | Profiling + performance report: `scripts/profile.ps1`, `docs/PERFORMANCE_REPORT.md` with measured wall times, binary sizes, and explicit null peak working set | done-verified locally; memory unmeasured | commit `c8e8710`; profile run exit 0 |
| 9 | Security audit: `docs/SECURITY_AUDIT.md` | done-built (document review, not a pen test) | this commit |
| 10 | Status + readiness docs, final CI check | done-verified | this commit; CI green on `c100435` (run 51624699571, all jobs success, mod-lifecycle skipped) |
| M40 | Milestone 40%: baseline audit, parametric L-bracket (`LBracketParams` + `build_l_bracket_document`), automated mesh study + Richardson/GCI (`mesh_study.rs`), `AnalysisStatus` & `CadTopologySelectionState`, `examples/structural/l_bracket/`, `docs/MILESTONE_40_REPORT.md` | done-built (external OCCT/Gmsh/`ccx` absent on host) | `blackbird-cad` 225/0, `blackbird-structures` 158/0, `cad_workspace::` 4/0, `sketch_view::` 3/0 |

## Validation gates (honest)

- `blackbird verify` gates: Phase 0 canonical, airfoil, scene, structures,
  live, tier, gpu_lbm_bench, demo, reference_library, rigid are the measured
  harness; see `docs/VALIDATION_GATES.md`.
- **RED gates**: **S2** Ladson NACA 0012 drag +45.6 counts vs ≤5 target
  (long ~17 h run not executed); **S3** grid study was 14.86% → 10.80% vs <3% at this date; since **GREEN** (`c2 = 0.834% < 3%`, see README);
  **S4** GPU cylinder drag Cd 1.0954 (−8.7% vs 1.2) with 7.3% window drift
  (resolution limit ~8,333 cells/D). These are not claimed as passed.
- 9 ignored tests remain deliberately ignored (long studies and one weather
  refresh); listed in `docs/audits/TEST_COVERAGE.md`.
- Formatting: `cargo fmt --check` is **not** gated; 180 files diverge. Debt
  TC-1 is recorded in `docs/audits/TEST_COVERAGE.md` and `docs/CI_PIPELINE.md`.

## Known gaps / blocked

| Item | Type | Note |
|---|---|---|
| S2 / S3 / S4 accuracy gates | RED | Out of scope for long runs; documented |
| Peak working set in profile | unmeasured | `PeakWorkingSet64` unreadable after exit on this host; reported as null |
| GUI visual verification | blocked | No display in CI/agent session; headless smoke only; no pixel oracle |
| Linux Bash package script execution | unverified on this host | `bash` not on PATH; CI `ubuntu-latest` leg is the real check |
| Formatting gate | deferred | 180 files diverge; decision documented |
| TLS on network services | not implemented | Documented; token auth + loopback defaults; use TLS terminator |
| Dependency advisory scan (SR-5) | not implemented | Manual policy + banned-crate guard only |
| Fuzzing beyond unit refusal gates (SR-6) | not implemented | Hand-written fuzz/fixture gates exist |

## CI status

- Runs for `3aa93ff` … `2b58128` were **cancelled** (superseded by the next
  push, `cancel-in-progress: true`), so they are not evidence of green.
- The run for `c100435` (run 51624699571) **completed success** on 2026-12-24: all 20 required jobs passed (tests across both OS and all six crate groups, clippy, verify, and alpha package on Windows and Linux), and the `release gate summary` job passed. The gated `mod lifecycle + wasmtime` job was skipped by design. Earlier phase commits were cancelled by subsequent pushes and are not counted as evidence (per `docs/CI_PIPELINE.md`, a cancelled run is not evidence).
