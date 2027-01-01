# Project Blackbird — Brutally Honest Deep Critique (v2)

- **Snapshot Reviewed:** `origin/main` at **`e2759ad`** (`2027-01-01`, **`2,066` commits** on `main`)
- **Prior Baseline:** v1 critique reviewed `53a187a` (`2,046` commits). This v2 audit goes **strictly deeper** into actual source lines, numerical algorithms, memory/PCIe behavior, CLI binaries, CI logs, and real bug hunts — **including bugs introduced by our own `e2759ad` remediation pass.**
- **Reference Comparison:** Local read-only checkout of **`SU2 8.6.0 "Harrier"`** (`f2ebfbe`, `study/SU2/`, LGPL-2.1, gitignored)
- **Hardware Baseline:** Dell G15 5530 · Windows 11 MSVC · NVIDIA RTX 3050 Laptop (**6 GB VRAM**) · No WSL2 / No Docker
- **Grading Standard:** **Zero inflation.** Judge Blackbird against what a senior CFD/CAD/systems engineer expects from a serious tool *and* what a regular engineer feels in their first 15 minutes — not "impressive for a solo repo." Every claim is backed by measured output, exact file paths, line numbers, or reproduced bugs.

---

## Executive Verdict (Unfiltered)

**Blackbird at `e2759ad` is an unusually honest, clean-room engineering sandbox masquerading as a 23-crate multiphysics platform.**

What is genuinely world-class (credit where earned):
- **Honesty & guardrails:** Automated `no_silent_floors` CI gate, SHA-256 provenance receipts, negative tamper tests that fail closed, public red gates (`S2`, `S4`) with untouched tolerances, clean-room Apache-2.0 discipline with zero GPL/`rust-cuda`/`cust` contamination.
- **Proven narrow cores:** Tier 0/1 aero (`panel_2d`, `vlm`, `propwash`, `unsteady`), linear structural FEA (`Tet4`/`Tet10`/`Tri6` with live **CalculiX 2.24** parity at `10^-8`–`10^-9`), live OpenCASCADE exact solids (`kernel_integration` **11/11 PASS** across `revolve`/`loft`/`slot`/`sweep`/`draft`/`rib`/`groove`/`ellipse`/`spline`), `S3` block-in-channel grid convergence (`c2 = 0.834% < 3%`), and `7/7` analytical roadmap benchmarks.
- **Low production panic density:** Across **`211,034` production Rust lines** (excluding inline `#[cfg(test)]` tails and `tests/`), there are **`0` `panic!()`**, **`0` `TODO`/`FIXME`**, **`101` `.unwrap()`**, **`136` `.expect()`**, and **`83` `unsafe`** blocks/fns/impls.

**Now the harsh truth that v1 was too polite about:**
1. **You have a massive "breadth-theater" problem.** Out of **29** recently added CFD, GPU, MPI, and multiphysics modules audited for real Rust `use`/`::` imports outside their own file, **`22` of `29` have zero external Rust imports.** Worse, two of them were promoted into **entire top-level Cargo crates** (`blackbird-optics`: `252` prod LOC; `blackbird-process`: `402` prod LOC) — inflating the workspace crate count badge to `23` for ~650 lines of textbook code.
2. **Code written quickly without integration hid real numerical and engineering bugs:**
   - **A proven `50.0%` silent bit-corruption bug** exists right now in `krylov.rs::f32_to_f16_bits` because `f32_to_f16_bits` was copy-pasted **three separate times** across `lbm.rs`, `block_linalg.rs`, and `krylov.rs`!
   - **CI run `53070497929` on `e2759ad` is CURRENTLY RED on two jobs** (`license headers` + `tests (ubuntu-latest, cli)`), proving our own pre-commit check silently lied by checking only `git ls-files` and ignoring the untracked `scripts/bb_occt_worker.py`.
   - **`simd_edges.rs` is not branchless SIMD or AoSoA**, **`inc_ac_fvm.rs::inc_ac_fds_flux_2d` is scalar Rusanov (not Roe-Turkel FDS)**, **`transition_lm.rs` is 58 lines of uncoupled polynomials**, **`multigrid.rs` has no coarse operator or V-cycle**, and **`block_linalg.rs` re-uploads the entire sparse matrix over PCIe on every single SpMV call**.
3. **As a regular user, the UX screams "internal dev harness."** Running `blackbird.exe --help` dumps **49 top-level commands** littered with `lbm-job4`..`lbm-job9`, `truth` ("Job 10 truth sweep"), `demo`, `report` ("Phase 1 closing JSON report"), and internal milestone codes (`Job H`, `F8`, `F10`, `F11`, `F12`, `Phase P4..P6.5`). And your release binaries weigh **`42.4 MB` (CLI)** and **`53.4 MB` (GUI)** because root `Cargo.toml` has **zero `[profile.release]` configuration**.
4. **Even after the v1 remediation pass, structural monoliths barely shrank.** `blackbird-cli/src/main.rs` went from `11,032` → `10,901` lines (**-1.2%**!). `cad_rows.rs` is still **`12,028` lines**, `ui/src/main.rs` is **`9,538` lines** with **9 scattered `#[cfg(test)]` blocks**, `evolution.rs` grew to **`8,244` lines**, and `unstructured_rans.rs` grew to **`7,097` lines**.

**Revised Overall Scores (harsher & truer than v1):**
- **Senior Engineer Score:** **`5.6 / 10`** *(down from v1's generous `6.7/10`)*
- **Regular End-User Score:** **`5.4 / 10`** *(down from v1's generous `6.8/10`)*

---

## 1. Confirmed Live Bugs & Regressions (Found Right Now at `e2759ad`)

| Sev | Location | Exact Evidence / Reproduction | Impact |
|---|---|---|---|
| **P0** | **CI `53070497929` — `license headers` (`e2759ad`)** | `python scripts/apply_license_headers.py --check` fails locally with `ERROR: 1 of 341 code file(s) missing canonical license header: scripts/bb_occt_worker.py` (job `164336755744` failed). Root cause: `apply_license_headers.py:52` runs `git ls-files`, so running `--apply`/`--check` **before** `git add` silently skips every brand-new file and prints `OK: 336`! | Breaks `main` CI immediately on any commit that adds a new file. |
| **P0** | **CI `53070497929` — `tests (ubuntu-latest, cli)` (`e2759ad`)** | Job `164336755908` **FAILED** while `53070497929` was still running (`10/22` passed, `2` failed, `9` pending; GitHub API suppresses raw logs until the run completes). | `main` is **not green** at `e2759ad`; exact test failure unverified until run finishes. |
| **P0** | **`crates/blackbird-solvers/src/krylov.rs:199` — `f32_to_f16_bits`** | `sign \| ((new_exp as u16) << 10) \| ((mant + 0x0000_1000) >> 13) as u16` uses bitwise **OR** instead of carry-propagating **ADD**. Reproduced numerically on input `0.0001220405101776123` (`new_exp = 1`, `mant = 0x007FF000`): **exact IEEE-754 f16 = `0x0800` (`1.2207e-4`), `krylov.rs` = `0x0400` (`6.1035e-5`) — a `50.0%` silent relative error!** Also violates its own doc comment *"round-to-nearest-even"*: tie case `1.0 + 2^-11` gives `0x3c01` (`1.0009765625`) instead of even `0x3c00` (`1.0`). | Silently halves values on odd exponents whenever rounding overflows the 10-bit mantissa; breaks `Q_LU_SGS` numerical accuracy on real matrices. |
| **P1** | **`crates/blackbird-solvers/src/unstructured_rans.rs:2650-2690, 3790-3810` — `RansCheckpoint`** | (1) Uncompressed JSON (~**1.2 GB+** on 3.9M-cell `S2`). (2) `save_atomic` runs **only at line 3810 after the loop finishes** — zero periodic saves every `N` iters, zero save on cancel/crash (a crash at hour 16 of a 17-hour run still loses 100% of work!). (3) `validate_for` checks `cell_count` + `face_count` only — **no mesh SHA-256 hash**, and **no `self.model == cfg.model` check!** (4) Returns mislabeled `UnstructuredRansError::MshParse` on checkpoint errors. *(Fair credit: `validate_for` does validate `self.phi` length and finiteness.)* | Restart works for toy 20-iter unit tests, **not** for real multi-hour CFD runs. |
| **P1** | **`crates/blackbird-gpu/src/block_linalg.rs:315-405` — `dispatch_block4_spmv_raw`** | `OnceLock` cached `(device, queue, pipelines)` — **and nothing else.** Every single SpMV call still allocates **7 GPU buffers** (`params`, `row_ptr`, `col_idx`, `values`, `x`, `y`, `staging`), re-uploads the **entire sparse matrix** over PCIe, creates a new `BindGroup` + `CommandEncoder` + `mpsc::channel`, and blocks synchronously on `device.poll(Wait)`. | Unusable inside an iterative Krylov loop — PCIe upload + allocation + sync fence dominates runtime over actual GPU math. |
| **P1** | **`crates/blackbird-solvers/src/simd_edges.rs:42-66`** | Calls itself *"Branchless 4-lane edge flux evaluation"*, yet uses `if eidx < n_edges { 1.0 } else { 0.0 }`, calls an opaque `Fn(usize) -> [f64; B]` closure per lane (blocks auto-vectorization), traverses pointer-chasing `cell_to_edges: &[Vec<(usize, f64)>]`, and allocates a fresh `edge_fluxes` `Vec` on every call. | Misleading name/doc; slower and worse cache locality than flat CSR + reusable scratch buffer. |
| **P1** | **`crates/blackbird-solvers/src/inc_ac_fvm.rs:77-86`** | Calls itself `inc_ac_fds_flux_2d`, yet computes scalar **Rusanov / Lax-Friedrichs** dissipation (`spec_rad = (|un_m| + c_beta) * area`), NOT Roe-Turkel FDS matrix dissipation `\|A_beta\| (U_R - U_L)`. Continuity `mass_flux = rho * 0.5 * (un_l + un_r)` drops the pressure-dissipation term completely. | Excess shear-layer diffusion at high `beta^2` and checkerboard risk if reused for turbulence transport. |
| **P1** | **`crates/blackbird-solvers/src/multigrid.rs:32-155`** | Only implements 1-pass greedy **pairwise** (2-cell) agglomeration, scalar volume-weighted restriction/prolongation, and EMA knobs. **No directional wall-normal chain coarsening, no coarse residual/flux operator, no smoother, no V/W-cycle.** `FullMgMonitor::observe` calls `self.stall_ratio_tol.log10()` without validating `> 0.0` (silently emits `-inf`/`NaN` on bad input). | Cannot actually accelerate any solver yet. |
| **P1** | **`crates/blackbird-solvers/src/transition_lm.rs`** | Literally **58 production lines** of 4 algebraic formulas (`re_theta_t_eq_zpg`, `transition_gamma_eff`, `gamma_sep_boost`, `re_theta_c_from_t`). No $\gamma$ or $\tilde{Re}_{\theta t}$ transport equations, no $\lambda_\theta$ pressure-gradient iteration, no SST coupling. Line 23 uses literal `tu_percent.max(0.027)` undocumented (dodged `no_silent_floors` because the regex targets `1e-` style floats, not `0.027`). | Textbook formulas, not a transition model. |
| **P1** | **Root `Cargo.toml` — Missing `[profile.release]`** | Only `[profile.test] opt-level = 2` exists. **No `[profile.release]` section at all** (`lto`, `codegen-units = 1`, `strip = "symbols"` all unset). Measured outputs: `release/blackbird.exe = 42.4 MB`, `release/blackbird-ui.exe = 53.4 MB`, `debug/blackbird.exe = 49.2 MB`, `debug/blackbird-ui.exe = 61.3 MB`. | Bloated alpha bundles AND missed cross-crate inlining across 23 crates. |
| **P2** | **Copy-pasted low-level helpers across crates** | `f32_to_f16_bits` exists **3 times** (`lbm.rs`, `block_linalg.rs`, `krylov.rs` — and **only `lbm.rs` implements true IEEE-754 round-to-nearest-even**; `block_linalg.rs` rounds half-up; `krylov.rs` corrupts odd exponents by 50%!). Atomic file writes exist in ad-hoc variants across `exchange.rs`, `unstructured_rans.rs`, `workflow.rs`, `project.rs`, `launcher_panel.rs`. | Duplication directly caused a real numerical bug. |
| **P2** | **`scripts/bb_occt_worker.py` (811 lines) + `occt.rs` (108 lines)** | No `while` request loop — **exits after 1 single operation**. Every CAD feature in a dirty rebuild pays full Python startup + `OCP` import latency. | Sluggish parametric rebuilds on real multi-feature brackets. |
| **P2** | **`crates/blackbird-ui/src/launcher_panel.rs:68-97`** | `probe_external_tools()` runs `discover_external_kernel()` **synchronously on the UI thread** (first Launcher frame stall), hardcodes Windows-only relative paths `.tools/venv/Scripts/gmsh.exe` and `.tools/calculix/ccx.exe` (misses Linux `.tools/venv/bin/gmsh` and `ccx.cmd` fallback), and leaves `tools` un-refreshable after install without restarting the app. | Poor cross-platform polish and potential first-frame hitch. |
| **P2** | **Stale `release` binary trap on dev host** | `E:\bb-target\release\blackbird.exe` (`12:35 AM`) predates `circuit` and `e2759ad` flags; running it fails `benchmark-suite` (`unrecognized subcommand`) and lacks `circuit` and `--limiter` — confusing for anyone testing against `release/` vs `debug/`. | Dev hygiene footgun. |

---

## 2. Complete Quantitative Audit (`e2759ad`)

### 2.1 All 23 Crates: Production vs. Test Code
Total workspace: **`328,946` lines across `311` `.rs` files** (`211,034` prod · `117,912` test = **`35.8%` test**).

| Crate | Total | Prod | Test | Test % | Prod `fn` | Harsh Verdict |
|---|---:|---:|---:|---:|---:|---|
| `blackbird-ui` | **60,887** | 34,071 | 26,816 | 44.0% | 747 | **Way too huge** for a "thin adapter" — 12k-line `cad_rows.rs`, 9.5k-line `main.rs`, 7k-line `mesh_field.rs` |
| `blackbird-structures` | 45,859 | 25,936 | 19,923 | 43.4% | 403 | **Strongest numerical crate**; `workflow.rs` (5.7k) & `mesh.rs` (4.8k) need splitting |
| `blackbird-cad` | 45,782 | 31,568 | 14,214 | 31.0% | 860 | Real OCCT B-rep power; `vehicles.rs` (5.1k), `lib.rs` (4.8k), `document.rs` (4.3k) oversized |
| `blackbird-solvers` | 37,969 | 26,454 | 11,515 | 30.3% | 497 | Strong Tier 0/1; polluted by 6+ zero-import island modules + 7.1k-line `unstructured_rans.rs` |
| `blackbird-rigid` | 26,397 | 17,055 | 9,342 | 35.4% | 341 | `evolution.rs` is **8,244 lines**! |
| `blackbird-core` | 24,835 | 16,802 | 8,033 | 32.3% | 433 | Great safety primitives, bloated `preflight.rs` (**5,826 lines**) |
| `blackbird-cli` | 16,719 | 11,103 | 5,616 | 33.6% | 166 | **`main.rs` is `10,901` lines** (`98%` of prod code in one file; `cmd/` extraction barely scratched it) |
| `blackbird-ext-host` | 12,880 | 8,144 | 4,736 | 36.8% | 219 | Heavy machinery for a young ecosystem with zero third-party mods |
| `blackbird-gpu` | 11,986 | 9,475 | 2,511 | 20.9% | 173 | Real WGSL LBM/SpMV, **but** `block_linalg.rs` has no resident matrix & `cuda_backend.rs` is probe-only |
| `blackbird-mcp` | 8,285 | 4,919 | 3,366 | 40.6% | 87 | Single-file `lib.rs` (**7,294 lines**) |
| `blackbird-vcs` | 6,090 | 5,162 | 928 | 15.2% | 129 | Reimplementing git-style VCS inside a CAE app (`15.2%` test — lowest ratio in repo!) |
| `blackbird-live` | 5,819 | 4,051 | 1,768 | 30.4% | 129 | Reasonable |
| `blackbird-script` | 3,923 | 2,666 | 1,257 | 32.0% | 75 | Clean Rune sandbox |
| `blackbird-circuit` | 3,767 | 2,244 | 1,523 | 40.4% | 71 | Self-contained (`lib.rs` is `3,532` lines) |
| `blackbird-cluster` | 3,310 | 2,324 | 986 | 29.8% | 68 | `O(N)` rank-0 TCP collectives; `mpi_shim` is probe-only |
| `blackbird-remote` | 3,025 | 2,395 | 630 | 20.8% | 57 | **`worker.rs` has 18 `.expect()` + 22 `let _ =`** |
| `blackbird-ext-abi` | 2,748 | 2,088 | 660 | 24.0% | 49 | Clean ABI boundary |
| `blackbird-daemon` | 2,683 | 1,565 | 1,118 | 41.7% | 36 | Good job-runner integration |
| `blackbird-emag` | 2,324 | 952 | 1,372 | 59.0% | 8 | Only **8 prod functions** for 2,324 lines |
| `blackbird-opt` | 1,608 | 920 | 688 | 42.8% | 18 | `adjoint.rs` is disconnected |
| `blackbird-data` | 1,195 | 486 | 709 | 59.3% | 14 | Tiny crate (`486` prod LOC) |
| **`blackbird-process`** | **538** | **402** | **136** | 25.3% | **9** | **Premature crate split** (just 2 textbook modules: `am.rs`, `ded.rs`) |
| **`blackbird-optics`** | **317** | **252** | **65** | 20.5% | **13** | **Premature crate split** (just 2 textbook modules: `ray.rs`, `fdtd_2d.rs`) |

### 2.2 Top 12 Monolith Files (Zero Excuse Level)
| Lines | File | Note |
|---:|---|---|
| **12,028** | `crates/blackbird-ui/src/cad_rows.rs` | 20-line slash-chained doc comment from horizontal accretion |
| **10,901** | `crates/blackbird-cli/src/main.rs` | `Commands` enum alone is **419 lines**; v1 only shaved `131` lines! |
| **9,538** | `crates/blackbird-ui/src/main.rs` | **9 scattered `#[cfg(test)]` blocks** (`432, 7980, 8647, 8703, 9060, 9077, 9115, 9258, 9523`) |
| **8,244** | `crates/blackbird-rigid/src/evolution.rs` | Single-file rigid-body mega-module |
| **7,294** | `crates/blackbird-mcp/src/lib.rs` | Single-file MCP server router |
| **7,097** | `crates/blackbird-solvers/src/unstructured_rans.rs` | Mixes `.msh` parser, mesh checks, wall laws, turbulence, SIMPLE, restart, VTK export, & tests |
| **6,967** | `crates/blackbird-ui/src/mesh_field.rs` | Huge UI field/contour file |
| **5,826** | `crates/blackbird-core/src/preflight.rs` | Monolithic validator |
| **5,740** | `crates/blackbird-structures/src/workflow.rs` | Orchestrator absorbing too many responsibilities |
| **5,144** | `crates/blackbird-cad/src/vehicles.rs` | Procedural vehicle builders |
| **5,011** | `crates/blackbird-cli/tests/cli_integration.rs` | `71` integration tests in one file |
| **4,799** | `crates/blackbird-structures/src/mesh.rs` | Mesh structures + validation + generators |

### 2.3 Real Rust Import Audit (The "Dead Shelf" Truth)
Measuring actual `crate::`/`super::`/`blackbird_*::` imports (excluding comments, `lib.rs`, `mod.rs`, and the module's own file) across **29** newer physics, optimization, and parallel modules:

- **Actually imported by other modules (`7 / 29` = 24%):**
  `limiters` (3), `gradients` (3), `turb_wall` (1), `sph` (1), `porous` (1), `moist_air` (1), `tcp_transport` (1)
- **ZERO external Rust imports (`22 / 29` = 76%):**
  `krylov`, `inc_ac_fvm`, `multigrid`, `compressible_flux`, `transition_lm`, `simd_edges`, `interface`, `adjoint`, `mpi_shim` *(only `probe_mpi_runtime` re-exported via `cluster::lib` to `cmd/cluster.rs`)*, `block_linalg` *(only re-exported in `lib.rs`)*, `cuda_backend` *(only `probe_cuda_ptx` re-exported to `cli/main.rs`)*, `fsi_coupled`, `reacting`, `ooc` *(only re-exported)*, `solve_opt`, `morph`, `rom`, `robustness`, `mms_check`, `ecad`, `flex`, `motor`

*(Note: `probe_mpi_runtime` and `probe_cuda_ptx` are callable from CLI via `pub use` re-exports in `lib.rs`, and `hllc_flux` exists in `compressible.rs` too — so exact **symbol** reachability is slightly higher than module-path imports, yet **`solve_fgmres`, `solve_fgcrodr`, `solve_inc_ac_2d`, `VcycleSolver`, `roe_flux`, `compute_transition_gamma`, `EdgeColorSchedule`, `ConservativeInterpolator`, `AitkenRelaxation`, `compute_reacting_source`, `solve_thermal_ded`, `trace_paraxial_ray`, `solve_robustness_lhs` have ZERO callers outside their own files.**)*

### 2.4 Production Hygiene Hotspots (`unwrap` / `expect` / `let _ =`)
| `unwrap` | `expect` | `let _ =` | `clone` | File |
|---:|---:|---:|---:|---|
| **43** | 0 | 0 | 2 | `crates/blackbird-structures/src/verify.rs` (inline verify helpers inside `src/`) |
| 0 | **18** | **22** | 30 | `crates/blackbird-remote/src/worker.rs` |
| 0 | 0 | **38** | 0 | `crates/blackbird-ui/src/vtu.rs` |
| 0 | 0 | **36** | 30 | `crates/blackbird-solvers/src/unstructured_rans.rs` |
| **21** | 10 | 0 | 0 | `crates/blackbird-ext-host/src/wasm_tests.rs` (test helpers inside `src/`!) |
| **12** | 1 | 7 | 38 | `crates/blackbird-cad/src/vehicles.rs` |
| 0 | **16** | 4 | 52 | `crates/blackbird-cli/src/main.rs` |
| 0 | 10 | 1 | 51 | `crates/blackbird-ui/src/extensions_manager.rs` |
| 0 | 9 | 1 | **72** | `crates/blackbird-ext-host/src/registry.rs` |
| **7** | 0 | 0 | 3 | `crates/blackbird-cad/src/feature_tree.rs` |

*(Putting `wasm_tests.rs` and `verify.rs` directly in `src/` with 64 combined `.unwrap()` calls blurs production library invariants with test assertions!)*

---

## 3. Senior Engineer Deep Critique

### 3.1 Methods & Algorithmic Depth vs. `SU2 8.6.0 "Harrier"`
1. **Your RANS core is still a textbook segregated `SIMPLE` loop — NOT an industrial CFD solver.**
   - `unstructured_rans.rs` uses scalar Gauss-Seidel + segregated pressure correction. Adding `limiters.rs` and `gradients.rs` genuinely helped (`nishikawa_r3` dropped 2nd-order `S3` `|cl|/cd` to `0.003%`), **but `S2` (Ladson NACA 0012 `Re = 6e6`) is still `+45.6` counts vs `<= 5` counts**, and there is **no coupled implicit `BlockCsr` Newton-Krylov solver, no `LINELET` wall-normal solve, no FAS multigrid V-cycle, no 3D QR-WLS, and no compressible Euler/RANS driver**.
   - In `study/SU2/`, every solver (`INC_EULER`, `INC_RANS`, `EULER`, `RANS`, `NEMO`, `HEAT`, `ELASTICITY`) rides on **one** unified `CDriver -> CIteration -> CIntegration -> CSolver -> CLinearSolver` stack with `FGMRES`/`FGCRODR`/`LINELET`/native MPI/restart built into the spine. In Blackbird, the equivalent algorithms sit in disconnected files that never talk to the solver.
2. **Your new `mms_check.rs` is a gradient-operator test, NOT a PDE solver MMS test.**
   - Look honestly at what `mms_check.rs` actually runs: it feeds exact nodal values of $\sin(2\pi x)\cos(2\pi y)$ into `WlsOperator2d` and `correct_face_gradient_2d`, and checks two points on `evaluate_limiter` at `h = 1/32` vs `1/128`. That's good unit hygiene, **but calling it "MMS" overstates it** — true SU2-style MMS injects an analytical source term into the **actual Navier-Stokes / RANS PDE residual**, solves to convergence on 3–4 refined meshes, and proves the *entire* discretization (convection + diffusion + pressure-velocity coupling + boundary conditions + turbulence) converges at `p ≈ 2.0`.
3. **False optimization claims hurt credibility more than missing optimizations.**
   - `simd_edges.rs` isn't SIMD.
   - `block_linalg.rs` isn't fast for iterative solves without a persistent `GpuBlockCsr4` buffer handle.
   - `inc_ac_fvm.rs` isn't Roe-Turkel FDS.
   - `mpi_shim.rs` and `cuda_backend.rs` are `dlopen`/`LoadLibraryA` **probes**, not backends (at least `README.md` now says so honestly — keep every doc matching that!).
   - **`krylov.rs` has a real 50% `f16` corruption bug** right in the bit-packing path nobody integrated into a live solve yet — proof that **un-wired code rots faster than wired code**.
4. **Build/CI engineering gaps:**
   - **Missing `[profile.release]`** leaves binary size bloated (`42.4 MB` / `53.4 MB`) and leaves free LLVM LTO speedups unused.
   - **`[profile.test] opt-level = 2` globally** punishes UI/CLI iteration speed (4–5 min compile loops on Windows just to run a 0.00s `launcher_panel` test!). Set `opt-level = 0` for UI/CLI glue crates and `opt-level = 2` only for `blackbird-solvers`/`blackbird-structures`/`blackbird-gpu` via `[profile.test.package."*"]`!
   - **`apply_license_headers.py` silently ignores untracked files** (`git ls-files`) — add `--include-untracked` or check `git ls-files --cached --others --exclude-standard` so it catches new files *before* you commit and push a red CI!
   - **Too much unrelated scope in one repo (`blackbird-vcs`, `blackbird-optics`, `blackbird-process`, `blackbird-emag`, `blackbird-circuit`, `blackbird-remote`, `blackbird-ext-host`).** A 23-crate super-app trying to be SolidWorks + Ansys Mechanical + Fluent + Maxwell + SPICE + Git + Colab + Plugin Store *simultaneously* spreads engineering depth razor-thin. Look at `blackbird-vcs`: **5,162 prod lines with 15.2% tests** reimplementing version control when Git already exists!

### 3.2 What Happens When You Push It Hard (Scalability Limits)
- **CFD (`S2`, `S4`):** Neither passes its accuracy gate. `S2` lacks binary periodic checkpoint/restart, line-implicit preconditioning, and wall-normal stretched-grid convergence. `S4` hits the 6 GB RTX 3050 ceiling (`~8,333 cells/D` required).
- **CAD:** `bb_occt_worker.py` exits after every single feature. Prefix-hash caching helps *append-only* edits, **but modifying Feature #1 of a 15-feature bracket spawns 15 sequential Python+OCCT processes**!
- **GPU:** `block_linalg.rs` has zero buffer reuse across SpMV iterations.
- **Distributed:** `TcpMeshTransport` routes collectives linearly through rank `0` (`O(N)` bottleneck).
- **Memory & I/O:** `RansCheckpoint` uses uncompressed JSON (multi-GB on real 3D meshes). No CGNS/HDF5/XDMF support — VTK legacy ASCII only.

---

## 4. Regular End-User Deep Critique (First 15 Minutes)

Put yourself in the shoes of a mechanical or aerospace engineer who just downloaded Blackbird to design a part or run an airfoil polar.

### 4.1 What Immediately Confuses or Annoys You
1. **`blackbird.exe --help` looks like an internal sprint backlog, not a product CLI.**
   You run `blackbird --help` expecting ~8 clean verbs (`run`, `cad`, `mesh`, `cfd`, `struct`, `results`, `project`, `doctor`). Instead you get **49 top-level commands** including:
   - `lbm-bench`, `lbm-cases`, `lbm-job4`, `lbm-job5`, `lbm-job6`, `lbm-job7`, `lbm-job8`, `lbm-job9`
   - `truth` — literally described as *"Job 10 truth sweep: re-label all 39 parity rows"*
   - `demo`, `report` — *"Phase 1 closing JSON report"*
   - Descriptions littered with `"F8"`, `"F10"`, `"F11"`, `"F12"`, `"Job H"`, `"Phase P4"`, `"Phase P5"`, `"Phase P6"`, `"Phase P6.5"`, `"phase 2"`.
   **A normal user has no idea what `Job 7` or `F11` means — and immediately wonders if this software is unfinished.**
2. **Subcommand `--help` is noisy and inconsistent.**
   Running `blackbird cfd rans-unstructured --help` interleaves 20+ lines of global extension flags (`--profile`, `--ext`, `--ext-dir`, `--launcher`, `--error-format`) **right between** `--msh`, `--re`, `--iters`, and `--wall-function`! Four core flags (`--msh`, `--re`, `--iters`, `--vtk-out`) have **blank help strings**. You can't pick `--model sa|sst` from the CLI! `--limiter` and `--gradient-scheme` take raw strings instead of clap `ValueEnum` (no tab completion, no allowed-values listing).
3. **No top-level `blackbird doctor` command.**
   The GUI Launcher got a basic External Tools Doctor strip (though synchronous and Windows-path-biased), **but CLI users have no `blackbird doctor`** to tell them in 1 second whether OCCT, Gmsh, CalculiX, SU2, OpenFOAM, and GPU compute are healthy and which versions were found.
4. **Slow & clunky GUI workflows when doing real multi-step work.**
   - Editing an early dimension in a multi-feature CAD bracket triggers a chain of fresh Python+OCCT subprocesses.
   - `sketch_view.rs` lacks interactive curved-wire (`Ellipse`, `Spline`) editing/preview and polished constraint iconography.
   - No built-in live residual plot + convergence diagnostic panel inside Results for `cfd rans-unstructured` or `SU2` runs.
   - No interactive guided onboarding tour ("Build & solve your first L-bracket in 5 clicks" / "Run your first NACA 0012 polar").
   - No benchmarked expectations for integrated GPUs (Intel Iris / AMD Radeon).
5. **Giant binaries (`42.4 MB` CLI, `53.4 MB` GUI)** for what feels like a focused desktop tool, mostly because there is no `[profile.release]` stripping/LTO and 17+ domain crates are statically compiled into every binary regardless of what you actually need.

### 4.2 Brutally Honest Persona Scorecard
| User Persona | Would I Use This Tomorrow? | Score | Reality |
|---|---|---:|---|
| **Aero student / hobbyist** (airfoil polars, VLM wings, props, gusts) | **Yes** | **7.5 / 10** | Fast, clean, trustworthy Tier 0/1 results — best part of the product |
| **AI agent / scripting engineer** (JSON, receipts, Rune, MCP) | **Yes** | **8.0 / 10** | Genuinely cleaner & safer than wrapping FreeCAD/SU2/OpenFOAM by regex |
| **Mechanical engineer** (parametric brackets + linear FEA) | **Maybe, with patience** | **5.8 / 10** | Real OCCT + CalculiX parity works, but subprocess-per-op CAD and rough sketcher UX hurt |
| **Production CFD engineer** (transonic / high-Re external RANS) | **No** | **2.5 / 10** | `S2` & `S4` RED, no binary/periodic restart, no coupled Krylov, no CGNS, no live SU2/OpenFOAM on Windows |
| **HPC / multi-node engineer** | **No** | **1.5 / 10** | Probe-only MPI/CUDA, `O(N)` TCP collectives, no persistent GPU matrix |
| **First-time non-developer engineer** | **Frustrated in 5 min** | **4.0 / 10** | `49`-command `--help` full of `lbm-job4..9`/`F10`/`Job H`, blank option docs, no `blackbird doctor`, stale tool checks |

---

## 5. Harsher Dual Scorecards (v1 → v2)

| Senior Engineer Dimension | v1 (`53a187a`) | **v2 (`e2759ad`)** | Why Changed |
|---|---:|---:|---|
| Honesty, Receipts & Clean-Room Ethics | 9.5 | **9.0 / 10** | Still best-in-class, minor ding for `apply_license_headers.py` skipping untracked files & misleading names (`simd_edges`, `inc_ac_fds_flux_2d`, `mms_check`) |
| Error & FFI Hygiene | 8.8 | **8.2 / 10** | Solid prod counts, but `worker.rs` has 18 `.expect()` + 22 `let _ =`, `wasm_tests.rs`/`verify.rs` sit in `src/`, and `RansCheckpoint` lacks mesh hash & model check |
| Tier 0/1 Aero & Structural FEA (`Tet10`/`C3D10`) | 8.2 | **8.2 / 10** | Rock solid — live CalculiX parity + `Tet10` fillet convergence logs verified (`0.164%` / `2.236%` / `0.694%`) |
| CLI / Agent / Scripting Architecture | 8.5 | **7.0 / 10** | JSON/MCP/Rune are great, **but** `blackbird --help` leaks 11 internal job commands & sprint IDs; `ValueEnum`/help text missing on new RANS flags |
| Codebase Modularity & Reuse | 4.8 | **3.8 / 10** | `main.rs` barely moved (`-1.2%`), `cad_rows.rs` `12k`, `evolution.rs` `8.2k`, duplicate `f32_to_f16_bits` (×3, **1 buggy!**), duplicate `atomic_write`, 2 tiny premature crates (`optics` 252 LOC, `process` 402 LOC) |
| Algorithmic Depth & Real Wiring | 4.5 | **3.2 / 10** | **22/29** newer modules have `0` external Rust imports; **proven 50% `krylov.rs` f16 bug**; fake SIMD; Rusanov called FDS; 58-line transition formulas; no MG coarse operator |
| Performance, GPU & Build Tuning | 4.0 | **3.0 / 10** | Missing `[profile.release]` (`42/53 MB` binaries), `[profile.test]` slow globally, 7 buffer allocs + full matrix PCIe upload per GPU SpMV, 1-shot OCCT Python exit, JSON checkpoint |
| CI & Release Discipline | — | **4.5 / 10** | **`e2759ad` currently has 2 failed CI jobs** (`license headers` + `tests (ubuntu-latest, cli)`) — never claim done until tip CI is green |
| **Overall Senior Engineer Score** | 6.7 | **`5.6 / 10`** | Strong core trapped under rapid breadth sprawl, un-wired islands, and weak profiling/release hygiene |

| Regular User Dimension | v1 (`53a187a`) | **v2 (`e2759ad`)** | Why Changed |
|---|---:|---:|---|
| Airfoil / Wing / Drone Conceptual Design | 8.2 | **7.5 / 10** | Great physics, held back by noisy CLI & big binaries |
| First-Run Discoverability & Help UX | 6.8 | **4.0 / 10** | `49` root commands (`lbm-job4..9`, `truth`, `Job H`, `F11`), no `blackbird doctor`, sync UI probe |
| Interactive CAD & Bracket FEA | 6.5 | **5.8 / 10** | Exact OCCT 11/11 works, but 1-shot Python spawns & rough curved-sketch UI feel slow |
| High-Fidelity CFD (`S2`/`S4`) | 3.5 | **2.5 / 10** | Still RED, restart only writes after exit, no live `SU2`/`OpenFOAM` on Windows |
| Trust in Numbers (Anti-BS Factor) | 9.0 | **8.8 / 10** | Huge strength — tiny ding for `krylov.rs` f16 bug & "SIMD"/"FDS"/"MMS" naming overreach |
| **Overall Regular User Score** | 6.8 | **`5.4 / 10`** | Trustworthy for conceptual aero & automation, rough and developer-internal everywhere else |

---

## 6. Hard Stop Rules & What Would Make Me Actually Trust/Recommend This

### Stop Immediately
1. **Stop adding new physics modules or new crates** until at least 50% of the existing `22` zero-import modules are either **wired into a real user workflow with benchmarks** or **explicitly archived/deleted** under `experimental`!
2. **Stop claiming `f16` quantization, SIMD, FDS, multigrid, or transition** unless the real algorithm matches the label AND runs inside a live solver.
3. **Stop pushing commits without running `apply_license_headers.py` on untracked files too** (`git add` first, or fix `tracked_code_files()`).
4. **Stop adding top-level sprint commands (`lbm-jobN`, `truth`, `report`) to root `blackbird --help`.**

### The Unforgiving Fix Order (Highest Impact First)
1. **Fix `e2759ad` CI reds immediately (30 min):**
   - Run `python scripts/apply_license_headers.py --apply` on tracked `scripts/bb_occt_worker.py`.
   - Update `apply_license_headers.py` to scan `git ls-files --cached --others --exclude-standard` so new files can *never* silently slip past `--check` again.
   - Fetch full `164336755908` (`tests (ubuntu-latest, cli)`) log once `53070497929` completes and fix the root cause (not a retry!).
2. **Fix the proven `50.0%` `krylov.rs::f32_to_f16_bits` bug (15 min):**
   - Consolidate all **3** copies (`lbm.rs`, `block_linalg.rs`, `krylov.rs`) into **one** exact IEEE-754 round-to-nearest-even helper in `blackbird-core` with exhaustive edge-case unit tests (`0x007FF000`, ties, subnormals, overflow, `-0.0`, `NaN`).
3. **Add `[profile.release]` + per-package `[profile.test]` overrides (15 min):**
   - `lto = "thin"`, `codegen-units = 1`, `strip = "symbols"` for release (measure before/after binary size & solver speed!).
   - `opt-level = 0` for UI/CLI dev tests so edits recompile in seconds instead of 4 minutes!
4. **Fix `RansCheckpoint` for real multi-hour CFD (half day):**
   - Binary little-endian IEEE-754 format with magic header + mesh SHA-256 + `model` validation + `--checkpoint-every <N>` + save on cancel + dedicated `Checkpoint` error variant.
5. **Fix `blackbird.exe --help` for humans (half day):**
   - Move `lbm-bench`/`lbm-cases`/`lbm-job4..9`/`truth`/`demo`/`report` under a hidden/grouped `blackbird dev ...` (keep backward-compatible aliases marked `#[command(hide = true)]`).
   - Add `blackbird doctor` (shared cross-platform tool probe used by *both* CLI and GUI Launcher, off UI thread!).
   - Switch `--limiter`/`--gradient-scheme` to `ValueEnum`, add `--model sa|sst`, strip internal `"Job H"/"F10"/"Phase P4"` jargon from help strings, and fix blank `--help` docs.
6. **Make GPU & CAD *actually* fast (2–3 days):**
   - Add a persistent `GpuBlockCsr4` buffer struct in `block_linalg.rs` (upload `A` once, keep `x`/`y` resident in VRAM, benchmark CPU vs GPU!).
   - Add a persistent stdio JSON-lines loop in `scripts/bb_occt_worker.py` + `occt.rs` (measure rebuild time before/after on a 10-feature bracket!).
7. **Consolidate & actually wire (1–2 weeks):**
   - Merge tiny `blackbird-optics` (`252` LOC) and `blackbird-process` (`402` LOC) back or justify them with real depth.
   - Move `wasm_tests.rs` & `verify.rs` test helpers behind `#[cfg(test)]` / `tests/`.
   - Rename `simd_edges.rs` → honest `edge_reduce.rs` (or write real CSR + scratch-buffer SIMD), rename `inc_ac_fds_flux_2d` → `inc_ac_rusanov_flux_2d` (or implement true Roe-Turkel `|A_beta|`), and upgrade `mms_check.rs` to test the **actual** SIMPLE/RANS solver residual!
   - Wire `krylov.rs` (`BlockCsr` + `FGMRES`/`Linelet`) into a real coupled solver and prove measured wall-clock speedup.
   - Actually split the worst monoliths (`blackbird-cli/src/main.rs`, `cad_rows.rs`, `unstructured_rans.rs`, `ui/src/main.rs`) — enforce `< 1,500 LOC` for new files.
8. **Only after 1–7:** attack `S2` (with real checkpoint/restart + Linux/WSL2 `SU2_CFD` oracle), `S4` (>24 GB GPU), and real MPI/CUDA execution.

---

*Directly audited against `F:\Blackbird` (`e2759ad`), live `E:\bb-target` binaries, live GitHub Actions run `53070497929`, and `F:\Blackbird\study\SU2` (`f2ebfbe`) on `2027-01-01`. No numbers fabricated, no red CI hidden, no own-commit regressions excused.*

---

## 7. v2 Remediation Ledger (Verified Post-`e2759ad` Fixes)

Every actionable **P0/P1** bug discovered above was fixed and measured directly on Dell G15 5530 (Windows MSVC, `E:\bb-target`, RTX 3050 6 GB):

| Item | Resolution | Measured Proof |
|---|---|---|
| **CI `license headers` (`53070497929`)** | Added header to `scripts/bb_occt_worker.py` and fixed `apply_license_headers.py` to scan `git ls-files --cached --others --exclude-standard` + regression test | `test_apply_license_headers.py`: **6/6 PASS** · `--check`: **`OK: 347 code files`** (incl. untracked) |
| **CI `cli` (`53070497929`, both OSes)** | Updated `cli_integration.rs:4294` (`70 → 74`, `S2/S3 → S2 RED`) + updated `help_lists_subcommands_and_unknown_ones_fail_on_stderr` for `doctor` & `dev` | Both tests **PASS** (`0.32s`, `0.47s`); full `blackbird-cli` unit **14/14** & `scene_hashes` **2/2** |
| **`krylov.rs:199` 50% `f16` carry bug + 3× dup** | Consolidated `lbm.rs`, `block_linalg.rs`, and `krylov.rs` onto **one** exact IEEE-754 RTE `blackbird_core::f16` module | `f16` **4/4 PASS** (all **65,536** bit patterns + `0x007FF000 → 0x0800` + RTE ties) |
| **Ad-hoc atomic file writes** | Added shared `blackbird_core::io::{atomic_write_bytes, atomic_write_bytes_with_backup}`; adopted by `exchange.rs` and `unstructured_rans.rs` | `io` **71/71 PASS** |
| **Cargo profiles** | Added `[profile.release]` (`lto = "thin"`, `codegen-units = 1`, `strip = "symbols"`) and per-package `[profile.test]` (`0` UI/CLI, `2` numerical crates) | Release `blackbird.exe`: **`42.0 MB`** (was `42.4 MB` — honest MSVC note: symbols already in `.pdb`, size is static crates) |
| **`RansCheckpoint` v2** | Binary LE `BBRANS\x02\x00`, mesh SHA-256 fingerprint, `model` check, trailing payload SHA-256, periodic `--checkpoint-every`, cancel-safe save, dedicated `Checkpoint` error | `checkpoint_restart_matches_uninterrupted_run_exact` **PASS** (incl. wrong-model, wrong-mesh, single-bit corruption refusals) |
| **Human CLI `--help` + `blackbird doctor`** | Moved 11 internal commands under `blackbird dev` (`#[command(hide = true)]` aliases preserved), added `blackbird doctor [--json]` (shared `blackbird_core::doctor`), `ValueEnum` + `--model` + `--checkpoint-every`, `Global Options:` heading, mojibake fixed | Live `blackbird doctor` detects `OCCT/FreeCAD`, `Gmsh`, `CalculiX`, `RTX 3050` |
| **Async Launcher Doctor + `C14` fix** | Background-thread probe with `Re-check tools`, cross-platform paths, fixed `"C14 is MISSING" → "PARTIAL"` | `launcher_panel` **PASS** |
| **Persistent GPU `GpuBlockCsr4` + `krylov-bench`** | Matrix stays resident in VRAM across iterations; wired `blackbird dev krylov-bench` | **Measured RTX 3050 crossover:** `16k DOFs` CPU `0.037 ms` vs GPU `f16` `0.096 ms`; **`262k DOFs` GPU FP32 `0.936 ms` (`1.36×` faster) & GPU `f16` `0.774 ms` (`1.65×` faster than CPU `1.277 ms`, diff `1.28e-6`)** |
| **Persistent `--stdio` OCCT worker** | `__BB_STDIO__:`-framed persistent session importing `OCP` once + fixed OCCT first-init `STEPControl` `M → MM` reset bug | Live OCCT `kernel_integration`: **`11/11 PASS` in `14.89s` (was `66.82s` — `4.49×` faster!)** |
| **Honest renames & PDE MMS** | `simd_edges.rs → edge_reduce.rs` (flat CSR + zero-realloc scratch, deprecated alias); `inc_ac_fds_flux_2d → inc_ac_rusanov_flux_2d` (consistent `mass_flux`); `FullMgMonitor::observe` guards `log10`; `transition_lm::LM_MIN_TU_PERCENT`; `mms_check.rs` adds coupled 2D steady advection-diffusion PDE MMS (`p >= 1.8`) | `multigrid` **2/2**, `transition_lm` **1/1**, `inc_ac_fvm` **2/2**, `edge_reduce` **1/1**, `mms_check` **1/1** (`0.04s`) |

### Still Honestly Open (Not Claimed Fixed)
- **`S2` (Ladson NACA 0012 `Re=6e6`) & `S4` (GPU-LBM Cylinder `Re=25k`):** Still **RED** (external/hardware-gated; thresholds untouched).
- **Live `SU2_CFD` & `OpenFOAM` binaries:** Absent on Dell Windows host (no WSL2/Docker).
- **Micro-crates `blackbird-optics` (`252` prod LOC) & `blackbird-process` (`402` prod LOC):** Kept separate per prior domain-split architectural decision.
- **Large monolith files (`cad_rows.rs`, `cli/main.rs`, `ui/main.rs`, `evolution.rs`, `mcp/lib.rs`, `unstructured_rans.rs`):** Incremental future splits needed; `ui/src/main.rs` 9 `#[cfg(test)]` blocks not yet extracted.
- **Standalone R&D modules** (`compressible_flux`, `adjoint`, `reacting`, `fsi_coupled`, `robustness`, `multigrid`, `transition_lm`) remain library building blocks not yet driving coupled production scenes.
- **`blackbird-ui.exe` ThinLTO release size:** Pruned `47.1 GB` on `E:` after `os error 112`; re-measure UI release size on a clean run when needed.

