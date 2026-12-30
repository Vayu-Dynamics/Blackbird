# Performance Report

Measured on the reference host with `scripts/profile.ps1`. Every number below
is a measurement from that run; anything the harness could not measure is
reported as **unmeasured** (`null`), never as zero.

## 1. Run identity

| Field | Value |
|---|---|
| Measured (local) | 2026-12-24 21:54:46 |
| Host | DESKTOP-DTCV0NB |
| OS | Microsoft Windows 11 Pro |
| CPU | 13th Gen Intel(R) Core(TM) i5-13450HX |
| RAM | 23.7 GB |
| Commit | `b1e49cc0a81ff241a23c6392886f809a8a7c88e0` |
| Binaries | release (`cargo build --release --locked`) |
| Runs per scenario | 5 |

## 2. End-to-end wall time

Wall clock for the whole process invocation (startup + solve + JSON print +
exit), measured with `System.Diagnostics.Stopwatch` around the process. This
is a cold-start CLI measurement, not an in-process solver benchmark.

| Scenario | Command | Median (ms) | Min (ms) | Max (ms) | Exit codes |
|---|---|---:|---:|---:|---|
| `cli_version` | `blackbird --version` | 75.7 | 72.9 | 83.1 | 0 ×5 |
| `ui_version` | `blackbird-ui --version` (headless) | 74.3 | 73.8 | 88.8 | 0 ×5 |
| `panel_first_flight` | `blackbird run crates/blackbird-core/templates/first_flight_naca0012.json` | 783.9 | 766.3 | 827.9 | 0 ×5 |
| `vlm_wing_re1e6` | `blackbird run cases/wing_vlm_re1e6/scene.json` | 794.2 | 759.0 | 839.3 | 0 ×5 |
| `polar_naca0012_0_8_step2` | `blackbird polar --airfoil 0012 --alpha-start 0 --alpha-end 8 --alpha-step 2` | 87.1 | 78.4 | 91.2 | 0 ×5 |
| `verify_list_groups` | `blackbird verify --list-groups` | 74.9 | 72.0 | 76.1 | 0 ×5 |

Notes:

- The ~75 ms floor is process startup plus loading the 42 MB release binary,
  not simulation time. `panel_first_flight` and `vlm_wing_re1e6` include the
  same startup, so the solver portion is roughly 700 ms end to end for each
  example scene on this host.
- The polar sweep above was **not** the full NACA 0012 polar gate; it is a
  short 5-point sweep at Re = 1e6 default. The `verify` airfoil gate
  (NACA 0012/2412 full bucket) is the refresh-time gate in
  `docs/VALIDATION_GATES.md`.
- No scenario was run under a loaded host or an optimizer; timings vary with
  background load. Treat min/median/max as one sample, not a benchmark suite.

## 3. Peak working set

| Scenario | Peak working set (MB) |
|---|---|
| all six | **unmeasured (null)** |

`scripts/profile.ps1` reads `Process.PeakWorkingSet64` after the process
exits. On this Windows 11 host that property was unreadable after exit for
every run, so the script reports `null` and the JSON carries
`peak_working_set_mb_median: null`. This is an honest gap: **no memory figure
is claimed here**. A future revision can sample the working set while the
process is alive (`Process.WorkingSet64` polled before `WaitForExit`, or
`GetProcessMemoryInfo` peak). The per-extension RAM/VRAM accounting in
`blackbird-ext-host` and the VRAM governor (`blackbird-core::governor`) are
separate, in-process measurements covered in `Mods.md` and `AGENTS.md` §9.

## 4. Binary sizes

| Artifact | Bytes | MiB (1,048,576) |
|---|---:|---:|
| `blackbird.exe` (CLI) | 42,058,240 | 40.1 |
| `blackbird-ui.exe` (GUI) | 51,397,120 | 49.0 |

## 5. Build and packaging measurements (single runs)

| Measurement | Value | Note |
|---|---|---|
| Release build of CLI + GUI from a warm dependency graph | 4 m 17 s | one run, `-j 2`, this host; not a controlled build benchmark |
| Windows alpha zip (`blackbird-alpha-0.1.0-win-x64.zip`) | 32,313,320 bytes (30.8 MiB) | includes CLI, GUI, launcher, docs, examples, licences |
| Staged `blackbird-ui.exe --version` | `blackbird-ui 0.1.0` | exit 0 |
| Staged `blackbird.exe run crates/blackbird-core/templates/first_flight_naca0012.json` | completed, `panel_2d`, `cl = 0.4355250131252795` | exit 0 |

These are single observations recorded during the alpha packaging work; see
`docs/ALPHA_QUICKSTART.md` for the bundle contents.

## 6. Not measured here

- **Peak memory** (section 3).
- **GPU timings / MLUPS** on the RTX 3050: use `blackbird lbm-bench` on the
  target host; the hardware baseline is `docs/HARDWARE_BASELINE.md`.
- **GUI frame rate / visual responsiveness**: the GUI was smoke-checked
  headlessly (`--version`), not profiled in a windowing session.
- **Long validation runs** (S2 Ladson ~17 h, S3 grid study, S4 cylinder
  grid study): deliberately not started here; status is recorded as RED in
  `docs/VALIDATION_GATES.md`.
- **CI leg durations**: available from GitHub Actions run history, not
  captured in this report.

## 7. Reproduce

```powershell
# Build the release binaries first (see README.md / AGENTS.md §3)
.\scripts\package-alpha.ps1 -SkipBuild ...   # optional, builds package
.\scripts\profile.ps1 `
    -Blackbird E:\bb-target\release\blackbird.exe `
    -UiExe E:\bb-target\release\blackbird-ui.exe `
    -Runs 5 `
    -OutFile profile.json
```

The script prints one JSON object to stdout and optionally writes it to
`-OutFile`. It exits non-zero if `-Runs < 1` or either executable is missing.
A peak working-set value that cannot be read is `null` in the JSON, and
`peak_working_set_mb_median` / `_max` are `null` when no run yielded one.
