# Release Readiness (Final)

Date: 2026-12-24
Supersedes the Phase 0 audit in `docs/audits/RELEASE_READINESS.md` (kept for
history); this is the current verdict after Phases 0–10.

## Verdict

**Alpha-ready for local/headless use with stated caveats; not yet a
validated high-fidelity CFD release.** The CLI, solvers (panel/VLM/LBM/RANS
paths as documented), extension system, MCP/daemon/remote interfaces,
scripting sandbox, persistence, packaging (CLI + GUI), CI gate and docs are
built and locally verified. Accuracy gates S2/S3/S4 remain **RED** and the
GUI has no visual-regression oracle.

## What is ready (built + locally verified)

- Deterministic, headless-first CLI with JSON stdout; 21 workspace crates
  compile and clippy-clean; workspace tests green locally per phase.
- Solver tiers 0–3 with named limits, preflight blockers, honest headline
  coefficients and `BenchmarkReport` structure with null unmeasured fields.
- Extension host with 5 backends, capability policy, sealed invariants,
  in-flight `Busy` lifecycle guard, determinism (unmodded runs byte-identical).
- Scripting sandbox (Rune 0.14.2), path scoping, budgets.
- MCP stdio + HTTP with bearer-token auth off-loopback and framing limits;
  daemon job store with semantic validation; remote worker with bundle
  verification and quarantine.
- Atomic project save + rolling backup + explicit recovery.
- Packaging: Windows zip and Linux tar.gz include `blackbird` + `blackbird-ui`
  + launchers/desktop entry (CI Linux leg exercises the Bash script).
- Profiling script + measured performance report (wall times; memory
  unmeasured and reported as null).
- Docs: architecture, quickstart, Mods, CI pipeline, validation gates,
  security audit, implementation status, audits.

## What is not ready / caveats

1. **Accuracy gates RED**: S2 Ladson drag (+45.6 counts vs ≤5), S3 grid
   study (14.86% → 10.80% vs <3%), S4 cylinder drag (Cd 1.0954, −8.7%, drift
   7.3%, resolution-limited). Do not quote these as validated.
2. **Formatting debt**: `cargo fmt --check` not enforced; 180 files diverge
   (TC-1).
3. **CI verdict**: the final tip's CI run (`c100435`, run 51624699571)
   **completed success** on 2026-12-24 with every required job green;
   mod-lifecycle was skipped by design. Earlier phase pushes were cancelled
   by later pushes and are not counted (policy: `docs/CI_PIPELINE.md`).
4. **GUI** was smoke-checked headlessly (`--version`/`--help`, packaged
   staged binary) and has unit-tested helpers, but visual/pixel behaviour is
   not automatically verified.
5. **Peak working set** not measured (null in report); no memory claim.
6. **Linux Bash package script** not executed on this Windows host; CI runs
   it on `ubuntu-latest` with smoke checks.
7. **Security residual risks**: no TLS (documented; use TLS terminator), no
   RustSec/advisory scan in CI (SR-5), no coverage-guided fuzzing (SR-6),
   native mods in-process (SR-2), process backend less isolated (SR-3).
8. **Test counts** vary by crate; see the phase commits and
   `docs/audits/TEST_COVERAGE.md`; 9 deliberately ignored long-running tests
   remain ignored.

## Release checklist

- [x] Workspace builds release (`blackbird`, `blackbird-ui`) on Windows host
- [x] Alpha bundle produced and staged smoke checks pass (CLI run, GUI
      `--version`)
- [x] Unit/integration tests per changed crate + clippy `-D warnings` clean
- [x] Documentation set complete (`docs/ARCHITECTURE.md`, `README.md`,
      `docs/ALPHA_QUICKSTART.md`, `docs/CI_PIPELINE.md`,
      `docs/VALIDATION_GATES.md`, `docs/PERFORMANCE_REPORT.md`,
      `docs/SECURITY_AUDIT.md`, `docs/IMPLEMENTATION_STATUS.md`, this file,
      `docs/audits/*`)
- [x] Final green CI run observed on tip (`c100435`, run 51624699571: all jobs success; mod-lifecycle skipped by design)
- [x] Linux package script confirmed by CI `ubuntu-latest` leg (alpha package ubuntu-latest green)
- [ ] S2/S3/S4 accuracy gates (explicitly out of scope; remain RED)
- [ ] Formatting gate adopted (deferred)

## Try it

```powershell
# CLI
.\scripts\package-alpha.ps1 -Exe E:\bb-target\release\blackbird.exe `
    -UiExe E:\bb-target\release\blackbird-ui.exe -OutDir dist -SkipBuild

# Profile on this host
.\scripts\profile.ps1 -Blackbird E:\bb-target\release\blackbird.exe `
    -UiExe E:\bb-target\release\blackbird-ui.exe -Runs 5
```

See `docs/ALPHA_QUICKSTART.md` for bundle usage and
`docs/IMPLEMENTATION_STATUS.md` for the phase-by-phase record.
