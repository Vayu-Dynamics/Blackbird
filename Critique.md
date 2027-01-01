# Project Blackbird — Brutally Honest Engineering & User Critique

- **Snapshot Reviewed:** `origin/main` at **`53a187a`** (`2027-01-01`, `2,046` commits on `main`)
- **Reference Comparison:** Local read-only checkout of **`SU2 8.6.0 "Harrier"`** (`f2ebfbe`, `study/SU2/`, LGPL-2.1, gitignored)
- **Hardware Baseline:** Dell G15 5530 · Windows 11 MSVC · NVIDIA RTX 3050 Laptop (**6 GB VRAM**) · No WSL2 / No Docker
- **Dual Perspectives:** (1) Principal Systems / CFD / CAE Reviewer & (2) Practicing End-User Engineer
- **Tone Rule:** No sycophancy, no fabricated maturity percentages, no softening red gates or half-wired modules. Every criticism cites real files, line counts, or measured command outputs.

---

## Executive Verdict

Project Blackbird is **one of the most disciplined, ambitious solo/agent-assisted Rust engineering codebases you will ever see** — and at the exact same time, it suffers from a classic **breadth-before-depth, island-module sprawl** problem.

What is genuinely impressive:
- **Zero-compromise integrity culture.** Almost nobody in open-source CAE builds automated CI tests like `no_silent_floors`, refuses missing units/faces loudly instead of silently guessing, records SHA-256 provenance receipts on every run, preserves red accuracy gates (`S2`, `S4`) publicly instead of fudging tolerances, and maintains `336/336` verified Apache-2.0 headers with zero `rust-cuda`/`cust`/GPL taint.
- **Real, verified numerical cores.** Panel+IBL, VLM, CalculiX 2.24 `C3D4`/`C3D10` parity (`10^-8`–`10^-9`), live OpenCASCADE `bb-geom/1` exact solids (now incl. `revolve`/`loft`/`slot`), `S3` block-in-channel grid convergence (`c2 = 0.834% < 3%`), `7/7` live analytical roadmap benchmarks, live RTX 3050 WGSL `BlockCsr<4>` FP32/`f16`-packed SpMV, and SHA-256 4-rank TCP halo exchange.
- **Remarkably clean production error hygiene.** Across **`328,832` lines of Rust** (`307` files under `crates/`), excluding inline `#[cfg(test)]` blocks leaves only **`99` `.unwrap()`**, **`130` `.expect()`**, **`2` `TODO`/`FIXME`/`unimplemented!`**, and **`108` `unsafe`** (tightly quarantined to FFI/ABI shims).

What is genuinely holding it back:
- **Island-library sprawl.** Nine recently added solver/physics modules (`inc_ac_fvm`, `multigrid`, `compressible_flux`, `transition_lm`, `simd_edges`, `interface`, `krylov`, `fsi_coupled`, `reacting`) have **0 callers outside their own files**. They compile, pass clean unit tests, and look great in a changelog — **but a user running Blackbird cannot actually run them.**
- **Severe God-file bloat.** Five source files exceed **6,500 lines each**, and `blackbird-ui` alone is **58,266 lines (~18% of the entire workspace)** despite calling itself a "thin adapter with no simulation logic."
- **Documentation & registry drift.** `README.md`, `ALPHA_QUICKSTART.md`, and **even the compiled GUI Launcher (`blackbird-core/src/launcher.rs`)** disagree with `docs/MODULE_MAP.md` (`57/13/8` & `S3 RED` vs `58/16/4` & `S3 PASS`).
- **Real-world solver maturity gap vs. `SU2 8.6.0`.** Blackbird is a strong **learning, conceptual-design, and agent-orchestration platform**; it is **not yet** a production external-flow RANS or multi-node HPC solver, and its `S2`/`S4` red gates prove it honestly.

---

## Measured Snapshot (`53a187a`)

| Metric | Project Blackbird (`53a187a`) | `SU2 8.6.0 "Harrier"` (`f2ebfbe`) |
|---|---:|---:|
| Primary Language | Rust (`1.98.1`, stable) | C++17 + Python (`SU2_PY`) |
| Crates / Core Subdirs | **23 crates** (`307` `.rs` files in `crates/`, `308` tracked) | `667` files in `SU2_CFD` + `Common` |
| Lines of Code | **`328,832` lines** of Rust + `6` WGSL shaders | Multi-hundred-kLoC mature C++ CFD suite |
| Commits on `main` | **`2,046`** | Decade+ institutional history |
| License | **Apache-2.0** (clean-room, zero GPL/LGPL link) | LGPL-2.1 (with MPI/PETSc/CoolProp/etc.) |
| Regression / Test Cases | `25` dirs in `cases/` + `7` roadmap benchmarks | **`471` `.cfg` cases** across `60+` physics categories |
| Unit Test Files | Heavy inline `#[cfg(test)]` (~100k+ lines) | `29` C++ unit-test files |
| CI Status | `53067563566` (`53a187a`): `7/21` green at 5 min, `0` failed (`ubuntu core` `no_silent_floors` **FIXED**; prior `6a18a55` failed only that test) | Mature multi-platform CI |
| Header Compliance | **`336/336` OK** (CI-gated) | — |
| `clippy -D warnings` | **0 warnings, 0 errors** across all 23 crates | — |

### Crate Size Distribution (Top 10 by LOC)
| Crate | Files | Lines | Honest Assessment |
|---|---:|---:|---|
| `blackbird-ui` | 33 | **58,266** | Far too big for a "thin adapter" — heavy duplication and giant view files |
| `blackbird-cad` | 35 | **44,332** | Broad & solid, but `vehicles.rs` (`4,961`), `lib.rs` (`4,585`), `document.rs` (`4,132`) need splitting |
| `blackbird-structures` | 42 | **43,772** | Best numerical crown jewel alongside `blackbird-solvers`; `workflow.rs` (`5,547`) is bloated |
| `blackbird-solvers` | 41 | **35,618** | Strong Tier 0/1; `unstructured_rans.rs` (`6,870`) is monolithic; 9 new modules are islands |
| `blackbird-rigid` | 17 | **25,601** | Deep & well-gated (`evolution.rs` is `8,054` lines!) |
| `blackbird-core` | 26 | **23,539** | Great discipline (`no_silent_floors`), but `launcher.rs` is stale vs `MODULE_MAP.md` |
| `blackbird-cli` | 4 | **15,954** | **`main.rs` is `11,032` lines (`10,715` prod lines!)** — worst maintainability bottleneck |
| `blackbird-ext-host` | 16 | **12,212** | Ambitious 5-backend mod host; `mods_gates.rs` (`2,766`) |
| `blackbird-gpu` | 19 | **10,755** | Pure `wgpu 31` WGSL strength; `cuda_backend.rs` is probe-only (no kernel launcher yet) |
| `blackbird-mcp` | 3 | **7,984** | **`lib.rs` is `7,294` lines** — single-file RPC router |

---

## 1. Professional Reviewer Critique

### 1.1 Architecture & God-File Sprawl — **Grade: C+**
The **dependency DAG** between crates is genuinely well-designed (library-first, clean separation between `ext-abi`, `core`, `solvers`, `gpu`, `cli`, `mcp`, `ui`). The **file-level architecture inside the crates** is rough:

- `crates/blackbird-ui/src/cad_rows.rs`: **12,028 lines** (`5,246` prod + `6,782` test)
- `crates/blackbird-cli/src/main.rs`: **11,032 lines** (`10,715` prod + `317` test — **virtually all production dispatch in one file!**)
- `crates/blackbird-ui/src/main.rs`: **9,538 lines** (with **9 scattered `#[cfg(test)]` blocks** at lines `432, 7980, 8647, 8703, 9060, 9077, 9115, 9258, 9523`!)
- `crates/blackbird-rigid/src/evolution.rs`: **8,054 lines**
- `crates/blackbird-mcp/src/lib.rs`: **7,294 lines** (`4,311` prod + `2,983` test)
- `crates/blackbird-solvers/src/unstructured_rans.rs`: **6,870 lines** (`4,414` prod + `2,456` test)
- `crates/blackbird-structures/src/workflow.rs`: **5,740 lines** (`3,014` prod + `2,726` test)

**Why this hurts in practice:**
1. **Compile-time tax.** Touching one flag in `blackbird-cli/src/main.rs` or one tweak in `unstructured_rans.rs` forces rustc to re-typecheck 7k–11k lines, causing 4–5 minute incremental CLI test builds on Windows.
2. **Code-review blindness.** Nobody — human or AI agent — can hold a 10,715-line `main.rs` in context safely. It encourages duplicated structs, stale branches, and accidental bugs (like the earlier duplicate handler block in `blackbird-cli`).
3. **Inline test chaos.** Scattering 9 separate `#[cfg(test)]` modules throughout `blackbird-ui/src/main.rs` makes separating production logic from test harness code painful.

### 1.2 The "Island Library" Problem (Breadth vs. Depth) — **Grade: D+**
Measured cross-module reference counts across the entire `crates/` tree:

| Module | External References | Reality Check |
|---|---:|---|
| `inc_ac_fvm.rs` | **0** | Unit-tested math island — unreachable from CLI/scene/UI |
| `multigrid.rs` | **0** | Unit-tested math island — unreachable |
| `compressible_flux.rs` | **0** | Unit-tested math island — no 2D/3D Euler/NS driver yet |
| `transition_lm.rs` | **0** | Unit-tested correlations — not coupled to RANS transport |
| `simd_edges.rs` | **0** | Unit-tested kernel — not driving `unstructured_rans.rs` |
| `interface.rs` | **0** | Unit-tested helpers — not driving multizone runs |
| `krylov.rs` | **0** | Unit-tested `BlockCsr`/`FGMRES`/`FGCRODR`/`Linelet` — **not wired into SIMPLE or `inc_ac_fvm`** |
| `fsi_coupled.rs` | **0** | Unit-tested Aitken RBF — no scene driver |
| `reacting.rs` | **0** | Unit-tested chemistry — no flow driver |
| `sph.rs`, `moist_air.rs` | **1 each** | Only a minimal `blackbird multiphysics` CLI demo |
| `porous.rs` | **4** | Wired into `unstructured_rans.rs` hook test |

**Blunt reviewer takeaway:** Writing clean-room unit-tested algorithmic building blocks is valuable **as R&D**, and keeping `MODULE_MAP.md` honest about them (`PARTIAL`) helps. **Stop adding new standalone physics islands until existing ones are wired into runnable, validated user workflows.** Right now Blackbird has a **Ferrari engine parts shelf** sitting next to a solid single-cylinder SIMPLE loop.

### 1.3 Side-by-Side Comparison with `SU2 8.6.0 "Harrier"` (`/study/SU2/`)
Inspecting `study/SU2/` directly exposes the real chasm between a clean-room young project and a decade-old production CFD suite:

| Dimension | `SU2 8.6.0 "Harrier"` | Project Blackbird (`53a187a`) | Honest Gap |
|---|---|---|---|
| **Solver breadth & coupling** | `33` solver classes, `29` numerics classes, `32` variable classes, `39` output writers — unified under `CDriver` → `CIteration` → `CIntegration` → `CSolver` | Strong Tier 0/1 aero + solid segregated `SIMPLE` (`unstructured_rans.rs`); coupled AC / compressible / adjoint / MG exist only as standalone islands | **Huge.** SU2 runs coupled 3D compressible RANS, DDES, harmonic balance, turbomachinery, CHT, and discrete adjoint FSI end-to-end. |
| **Linear algebra & BL stiffness** | `FGMRES` / `FGCRODR` + **`LINELET`** + `Q_LU_SGS` + PaStiX wired directly into *every* implicit solver step | `krylov.rs` has the exact same algorithms — **but zero live solver calls it**; `unstructured_rans.rs` still uses scalar Gauss-Seidel + PCG | **High.** Wiring `krylov.rs` into an actual coupled implicit step is the single biggest speed unlock left. |
| **Gradient & limiter integration** | Unified `computeGradients*` + `CLimiterDetails` + `Frozen_Limiter_Disc` across all solvers | **Good progress!** Waves 1–2 (`limiters`, QR `WlsOperator2d`, `SA-neg`, `SST-SUST`, `Spalding`) are now **opt-in wired** into `unstructured_rans.rs` (`nishikawa_r3` cut 2nd-order `|cl|/cd` from `0.077%` → **`0.003%`**!) | **Medium.** Still not default, not yet driving `S2` to `<= 5` counts, and 3D QR-WLS isn't built yet. |
| **Checkpointing & Restart** | Native restart files across steady/unsteady/multizone/adjoint runs | GPU LBM has checkpoints; **unstructured RANS has NO checkpoint/restart** (a 17-hour `S2` crash loses everything!) | **Critical for serious CFD.** |
| **Validation Corpus** | **`471` `.cfg` test cases** spanning MMS, V&V, DDES, transition, adjoints, FSI, turbomachinery | `25` cases + `7` roadmap benchmarks (`7/7` PASS) + `S3` PASS + CalculiX `C3D4`/`C3D10` parity | **Large.** `SU2`'s `TestCases/` + `mms/` + `vandv/` is a scientific moat. |
| **MPI / Multi-node HPC** | Native MPI + OpenMP + CUDA/HIP/PETSc/PaStiX battle-tested on thousands of ranks | `TcpMeshTransport` (pure-Rust SHA-256 loopback/LAN, **O(N) rank-0 all-reduce/barrier**) + **`--features mpi` is only a `dlopen` `MPI_Init` probe!** | **Huge.** Do not call `mpi_shim.rs` "MPI support" — it probes whether `libmpi`/`msmpi` exists; it does **zero** `MPI_Send`/`MPI_Recv`/`MPI_Allreduce`. |
| **GPU / CUDA** | Mature CUDA kernels + mixed-precision GPU paths | `wgpu 31` WGSL **really works live** on RTX 3050 (`BlockCsr<4>` FP32 & `f16`-packed SpMV + LBM!). **`--features cuda-ptx` is only a `cuInit`/`cuDeviceGetCount` probe** — it launches **zero** PTX kernels! | **Honest labelling required.** Call `cuda_backend.rs` a "runtime probe", not a "CUDA backend". |
| **Config & Scripting UX** | Giant flat `.cfg` key-value files + `SU2_PY` (powerful but clunky & error-prone typos) | **Blackbird actually WINS here on ergonomics/safety!** Typed JSON schemas, strict fail-loud validation, SHA-256 receipts, Rune sandbox, MCP server, and desktop GUI. | **Blackbird advantage!** |
| **Licence & Clean-Room Safety** | LGPL-2.1 (dynamic link / viral concerns for some commercial users) | **Pure Apache-2.0** with external subprocess boundaries | **Blackbird advantage!** |

### 1.4 Security, Reliability & Hygiene — **Grade: A-**
- **Best-in-class error discipline:** `no_silent_floors` CI gate works (literally caught 2 subtle floors on `6a18a55` and stopped merge until fixed!).
- **Process safety:** Native Win32 Job Object + RSS/CPU telemetry (`job_runner.rs`) manages Gmsh, CalculiX, daemon, SU2/OpenFOAM adapters cleanly.
- **Provenance & tamper protection:** All 4 negative tamper tests fail closed (`workflow.rs`); prefix-hash caching in `recompute_exact` prevents stale STEP reuse.
- **One glaring gap:** `blackbird-cad/src/document_kernel.rs` writes prefix-cache sidecars with `let _ = std::fs::write(&sidecar_path, bytes);` (silently ignoring write failure — low severity since cache miss is safe, but slightly breaks "fail loudly" style if disk is full).
- **Another subtle gap:** `crates/blackbird-cad/src/kernel/occt.rs` embeds a **~900-line Python script inside a Rust raw string literal** — no Python linter (`ruff`/`mypy`), no syntax check until runtime, no modularity. Moving it to `scripts/bb_occt_worker.py` (like `bb_gmsh_worker.py`) would make it drastically easier to maintain and test!
- **`unsafe` audit:** `108` total production `unsafe` lines, almost all concentrated in `cuda_backend.rs` (29), `native.rs` (20), `c_abi.rs` (17), `sdk.rs` (12), `mpi_shim.rs` (8), `bulk.rs` (6). Cleanly quarantined, though `cuda_backend.rs` & `mpi_shim.rs` duplicate the exact same `LoadLibraryA`/`dlopen` boilerplate.

### 1.5 Scalability & Performance — **Grade: C**
- **Single-workstation sweet spot:** Tier 0 (`panel_2d` < 5 s), Tier 1 (`vlm`, `propwash`, `unsteady`), 100–20k element FEA (`Tet4`/`Tet10`), and small/medium unstructured RANS (`S3` `128×64` in 37 s debug) are fast and rock-solid.
- **Where scaling breaks today:**
  1. **RTX 3050 6 GB ceiling:** `S4` (`Re=25k` cylinder) physically needs `~8,333 cells/D`, far past 6 GB VRAM. `block_linalg.rs` allocates fresh `wgpu::Instance`/`Adapter`/`Device` **on every single `gpu_block4_spmv_f32` call**! Reusing a persistent device context is essential before any iterative GPU loop can be fast.
  2. **`TcpMeshTransport` collectives:** `all_reduce_sum_f64` and `barrier` funnel linearly through rank `0` (`O(N)` messages). Fine for 4–8 workstation ranks, breaks at 64+ ranks (needs tree/ring or real MPI bindings).
  3. **OCCT subprocess-per-feature:** `recompute_exact` spawns a **fresh Python + `OCP` process for every single CAD feature** (`Box`, `Hole`, `Fillet`, ...), paying Python+OCCT import overhead every time (mitigated partly by our new prefix-hash cache, not solved for dirty rebuilds). A persistent stdio worker session would cut CAD rebuild times 5×–10×!
  4. **Out-of-core (`ooc.rs`) disconnected:** Paged CSR + PCG exists in `blackbird-core`, but neither `workflow.rs` nor `unstructured_rans.rs` uses it for large meshes.
  5. **No multi-level / restartable RANS:** Running `S2` (3.9M cells, ~17 hours) without checkpoint/restart or FAS multigrid is operationally fragile.

### 1.6 Reusability — **Grade: B-**
- **High reuse at the crate boundary:** CLI, MCP, daemon, Rune scripts, and UI genuinely share `blackbird-core`, `blackbird-solvers`, `blackbird-cad`, and `blackbird-structures`.
- **Weak reuse at the UI / adapter boundary:**
  - `blackbird-ui` has **two competing workspace models** (`workspace::Workspace` = `Model/Mesh/Setup/Solve/Results/Agent` vs `cad_workspace::WorkspaceId` = `PartDesign/SurfaceDesign/...`) — confusing for both contributors and users.
  - `blackbird-ui/src/cad_rows.rs` (`12,028` lines) re-encodes huge tables of row-building/validation logic.
  - `MODULE_REGISTRY` in `blackbird-core/src/launcher.rs` is a **manual copy** of `docs/MODULE_MAP.md` — so they immediately drifted apart (`57/13/8` vs `58/16/4`). Generate it at build time or test parity!
  - `LoadLibraryA`/`dlopen` helper duplicated across `cuda_backend.rs` and `mpi_shim.rs`.
  - `UnstructuredRansConfig` literals are copy-pasted across **15 call sites** (every new optional field forces editing `scene_run.rs`, `mcp/lib.rs`, `cli/main.rs`, and 6 tests — **`UnstructuredRansConfig` desperately needs `Default`**!).

---

## 2. End-User Engineer Critique

### 2.1 First-Run Experience & Launcher — **Grade: B-**
- **What feels awesome:**
  - Extract-and-run alpha bundle (`ALPHA_QUICKSTART.md`) with zero installer fuss, two runnable examples, clear expected numbers (`cl ≈ 0.4355`), and honest status disclaimers.
  - The **Launcher (`launcher_panel.rs`)** is genuinely thoughtful: profile cards (`FixedWing`, `Drones`, `Rocketry`, `Structures`, `Everything`, `KernelOnly`, `Custom`), dependency auto-enabling *with stated reasons*, **human-in-the-loop agent proposal approve/reject**, and an honest disclaimer that kernel-only saves only ~0.1 MB idle RAM (`4.3 MB` vs `4.4 MB`) in a static binary.
  - Fixed modal z-order & opaque background bugs (gizmo no longer bleeds through).
- **What frustrates a real user:**
  - **The Launcher lies by omission (staleness):** It still displays `57/13/8`, marks `S3` as **`RED`**, marks `C14`/`C19`/`C21`/`F3` as **`MISSING`** (disabled!), and `E4` as `PARTIAL` — directly contradicting `docs/MODULE_MAP.md` (`58/16/4`, `S3 PASS`, `E4 DONE`)!
  - **Launcher saves `launcher.json` to CWD blindly** (`save_path: "launcher.json"`). Double-clicking from a read-only folder or launching from different directories silently creates scattered `launcher.json` files or fails. It should default to the OS user config directory (`%APPDATA%\Blackbird\launcher.json` / `~/.config/blackbird/launcher.json`).
  - **No automatic external-tool doctor in the Launcher:** A first-time user doesn't know if `OCP`, `Gmsh`, `CalculiX`, `SU2`, or `OpenFOAM` are installed or working until they hit a runtime error deep inside a solve. One green/yellow/red "External Tools Check" strip at the bottom of the Launcher would save hours of confusion.

### 2.2 Desktop GUI / UX (`blackbird-ui`) — **Grade: B-**
- **Strengths:**
  - Crisp 6-tab Blender-style workflow (`Model`, `Mesh`, `Setup`, `Solve`, `Results`, `Agent`), `Ctrl+K` command palette driven from a single action registry (no orphan buttons!), real background cancellable jobs (`cad_jobs.rs`), real `--probe-state` testing, atomic save with `is_dirty`, and the new **6th `FieldKind::MeshQuality`** contour mode + interactive **`Compare results.json`** panel.
  - Honest empty/no-data states (neutral gray geometry instead of fake teal `Cp=0`, disabled streamlines with reason when no solved `cl`).
- **Pain points as a daily engineer:**
  - **No native file/project dialogs consistency everywhere or undo depth visibility** on complex CAD edits, and **no persistent Python OCCT worker**, so editing a dimension on a multi-feature bracket feels noticeably sluggish on rebuilds.
  - **Live 2D sketcher & CAD picking:** Picking hits display-mesh triangles with provenance fallback, and complex curved-wire previews (`Ellipse`, `Spline`) are not yet rendered interactively in `sketch_view.rs`.
  - **No built-in residual/convergence plot wizard for RANS `S2`/`S3` or `SU2` logs** inside the Results workspace (still mostly CLI JSON + external scripts).
  - **No integrated tutorial / guided "build your first L-bracket" or "analyze NACA 0012" click-through tour** directly inside the Welcome/Launcher screen.
  - **Massive bundle/RAM expectations undocumented for iGPUs:** Measured only on RTX 3050; Intel/AMD iGPU users have zero real expectations.

### 2.3 CLI & AI-Agent Productivity (`blackbird`, `blackbird-mcp`, Rune) — **Grade: A-**
This is where Blackbird **genuinely shines** compared to legacy CAD/CAE software:
- Clean JSON stdout, diagnostics on stderr, deterministic hashes, exit-code taxonomy, `benchmark-suite --format markdown`, `cluster su2-check/openfoam-check/mpi-probe`, `gpu-info --cuda`, `circuit dc|transient|ac`, `results export-csv|compare|convergence|bundle`, `scenario motor-esc`, Rune scripting sandbox, and MCP server make AI-agent orchestration dramatically cleaner than driving FreeCAD/SU2/OpenFOAM by brittle regex.
- **Friction points:**
  - `blackbird circuit dc` outputs `"mna_solution"` as a flat array `[V(1), V(2), I(V1)]` without named labels per index (a user with 30 nodes and 4 voltage sources has to count indices manually!).
  - **`blackbird cfd rans-unstructured`** does not yet expose CLI flags for our newly wired opt-in flags (`--limiter`, `--gradient-scheme`, `--sa-neg`, `--sst-sust`, `--spalding-wall`) — right now only Rust API / library callers can enable them!
  - **`blackbird-cad` new exact ops (`revolve`, `loft`, `sweep`, `draft`, `slot`, `ellipse`, `spline`)** aren't all exposed cleanly via `blackbird cad` CLI or `sketch_view.rs` yet.

### 2.4 Real Productiveness Verdict
| Engineer Persona | Productive Today? | Why |
|---|---|---|
| **Student / hobbyist learning aero (airfoils, VLM wings, props, gusts)** | **YES (8/10)** | Fast, deterministic, validated Tier 0/1, clean polar sweeps, great JSON + GUI |
| **AI-agent / automation engineer running sweeps & receipts** | **YES (8.5/10)** | Unmatched cleanliness: JSON, SHA-256 receipts, MCP, Rune, fail-loud errors |
| **Mechanical engineer designing simple brackets & running linear FEA** | **MOSTLY (7/10)** | Real OCCT + Gmsh + CalculiX parity + `Tet10`/`Tri6` + L-bracket workflow; sluggish per-feature OCCT subprocess |
| **Production CFD engineer (external transonic / high-Re RANS)** | **NO (3.5/10)** | `S2` RED, `S4` RED, no checkpoint/restart, no live coupled Krylov/Linelet, no CGNS/HDF5, no live `SU2`/`OpenFOAM` here |
| **HPC / multi-node cluster engineer** | **NO (2.5/10)** | `mpi_shim` and `cuda_backend` are runtime probes only; `TcpMeshTransport` uses `O(N)` rank-0 collectives |

---

## 3. Dual Scorecards (Honest, Zero Inflation)

### A. Professional Reviewer Scorecard
| Category | Score | Reasoning |
|---|---:|---|
| Engineering Honesty & Verification Culture | **9.5 / 10** | `no_silent_floors`, SHA-256 receipts, public red gates, tamper tests, clean-room Apache-2.0 discipline |
| Error Handling & FFI Hygiene | **8.8 / 10** | Only `99` `.unwrap()` / `130` `.expect()` across `210k` prod lines; `unsafe` quarantined |
| Tier 0/1 Aero & Structural Core (`Tet4`/`Tet10`) | **8.2 / 10** | Verified CalculiX parity, `7/7` benchmarks, `S3` PASS (`0.834%`), `Tri6` loads |
| CLI / Agent / Scripting Ergonomics | **8.5 / 10** | Best-in-class headless JSON + MCP + Rune + Job Object execution safety |
| Codebase Modularity & Maintainability | **4.8 / 10** | `12k`, `11k`, `9.5k`, `8k`, `7.3k`, `6.9k` LOC monoliths; `UnstructuredRansConfig` lacks `Default` |
| Solver Depth vs. Wiring ("Anti-Island" Score) | **4.5 / 10** | 9 new modules have `0` external callers; `mpi_shim`/`cuda_backend` are probe-only |
| Scalability & Industrial CFD Readiness | **4.0 / 10** | No RANS restart, per-op OCCT spawns, per-call `wgpu` device creation, `O(N)` TCP collectives, `S2`/`S4` RED |
| Documentation Consistency | **5.5 / 10** | `README.md`, `ALPHA_QUICKSTART.md`, and `launcher.rs` lag behind `MODULE_MAP.md` & `53a187a` |
| **Overall Reviewer Score** | **6.7 / 10** | Exceptional foundation and integrity; held back by monolith files, island modules, and CFD/HPC depth |

### B. End-User Engineer Scorecard
| Experience Area | Score | Reasoning |
|---|---:|---|
| Airfoil / Wing / Drone Conceptual Design | **8.2 / 10** | Fast, accurate within gates, clean GUI + CLI |
| Launcher & First-Run Clarity | **6.8 / 10** | Great concept & agent approval UX, dragged down by stale status chips, CWD `launcher.json`, and no tool doctor |
| Interactive CAD & Bracket FEA | **6.5 / 10** | Real exact geometry & FEA, dragged down by slow subprocess-per-op rebuilds & incomplete curved-sketch UI |
| High-Fidelity CFD (`S2`/`S4`/Compressible) | **3.5 / 10** | Honest red gates, missing checkpointing, missing live `SU2`/`OpenFOAM` on Windows |
| Reliability & Trust in Output Numbers | **9.0 / 10** | Never lies, never silently fabricates data, clearly flags stale/unverified/red |
| **Overall End-User Score** | **6.8 / 10** | Trustworthy and super productive for conceptual aero/FEA/automation; immature for heavy CFD/CAD |

---

## 4. What Is Actually Left / Missing (Complete Honest List)

### P0 — Fix Drift & Broken Expectations Immediately
1. **Sync stale truth sources with `53a187a`:**
   - `README.md` (still says `21` crates, `57/13/8 = 81.4%`, `285/285` headers, `S3 RED`!)
   - `docs/ALPHA_QUICKSTART.md` (still says `S3 RED`, `8,700 cells/D`)
   - `crates/blackbird-core/src/launcher.rs` (`MODULE_REGISTRY` still shows `57/13/8`, `S2/S3 RED`, `C14`/`C19`/`C21`/`F3` `Missing`, `E4` `Partial` — add a unit test asserting exact parity with `docs/MODULE_MAP.md`!)
2. **Rename / clarify probe-only features in docs & comments:** `mpi_shim.rs` and `cuda_backend.rs` are **runtime library probes**, not full MPI/CUDA execution backends.
3. **Verify `53067563566` CI completes green on `53a187a`** (Ubuntu `core` already fixed & green!).

### P1 — High-Leverage Real Engineering Upgrades (Stop Building Islands!)
4. **Expose CLI flags on `cfd rans-unstructured`** for `--limiter` (`venkat`/`nishikawa-r3`), `--gradient-scheme`, `--sa-neg`, `--sst-sust`, and `--spalding-wall`, plus add `#[derive(Default)]` to `UnstructuredRansConfig` to kill 15 copy-pasted struct literals.
5. **Wire `krylov.rs` (`BlockCsr`, `FGMRES`, `FGCRODR`, `Linelet`, `Q_LU_SGS`)** into an actual live solver (e.g., `inc_ac_fvm` coupled runner or `unstructured_rans` momentum/pressure step) with wall-clock speedup benchmarks.
6. **Add checkpoint/restart to `unstructured_rans.rs`** (essential before any multi-hour `S2` run!).
7. **Persistent `wgpu` Device context in `blackbird-gpu/src/block_linalg.rs`** (stop recreating `Instance`/`Adapter`/`Device` per SpMV call).
8. **Persistent OCCT worker session + move Python script out of `occt.rs` into `scripts/bb_occt_worker.py`** — gives 5×–10× faster CAD rebuilds and real Python linting (`ruff`) + tests.
9. **Live-test remaining new OCCT ops** (`sweep`, `draft`, `ellipse`, `spline`, `rib`, `groove`) — currently only `revolve`, `loft`, and `slot` have live OpenCASCADE assertions in `kernel_integration.rs`.
10. **Launcher UX upgrades:** OS config dir default for `launcher.json` (not CWD) + built-in **External Tools Doctor** (`OCP`, `Gmsh`, `CalculiX`, `SU2`, `OpenFOAM`).
11. **Split the top 4 god files** (`blackbird-cli/src/main.rs` → `cmd/*.rs`, `cad_rows.rs`, `unstructured_rans.rs` → `mesh_io`/`wall_law`/`turbulence`/`simple`, `blackbird-ui/src/main.rs` → move 9 inline `#[cfg(test)]` blocks cleanly).
12. **Unify `workspace::Workspace` vs `cad_workspace::WorkspaceId`** in `blackbird-ui` so users & contributors have one mental model.
13. **Named node/branch labels in `blackbird circuit dc/transient` JSON output** instead of raw index-only `mna_solution`.

### P2 — Host-Gated, Accuracy, & Roadmap Items
14. **Close `S2` (Ladson NACA 0012 `Re = 6e6`)**: currently `+45.6` counts vs `<= 5` (~3.9M cells, ~17 h; needs checkpoint/restart first + `scripts/run_s2_su2_oracle.py` on a Linux/WSL2 host).
15. **Close `S4` (GPU-LBM Cylinder `Re = 25k`)**: currently `-16.1%`, needs `8,333 cells/D` on a >24 GB VRAM GPU (`scripts/run_s4_cloud.sh`).
16. **Live `SU2_CFD` & `OpenFOAM` (`simpleFoam`) runs** (no WSL2/Docker on this Windows PC; mock E2E passes).
17. **Live multi-level `Tet10` convergence table** saved to `evidence-2026-12-30/tet10_convergence.log` (Gmsh 4.12.1 + CalculiX 2.24 *are* installed here!).
18. **Human teammate alpha test (`G15`)** using `docs/ALPHA_QUICKSTART.md`.
19. **Fixed-wing AVL numeric parity (`C4`)** once a citable external dataset is attached.
20. **Remaining `4` `MISSING` modules in `docs/MODULE_MAP.md`:** `B4` (CGNS/HDF5, deferred by rule), `C20` (DES/LES on RANS meshes), `D13` (crash/impact), `E5` (full-wave/antenna EM).
21. **Remaining `PARTIAL` depth items:** real non-probe MPI collectives / CUDA PTX kernel launches (when a cluster/Linux CUDA box exists), `TcpMeshTransport` tree/ring collectives, `ooc.rs` wired into large FEA solves, curved-wire rendering in `sketch_view.rs`, and full `SU2`-style `mms/` (Method of Manufactured Solutions) verification suite.

---

## 5. Bottom-Line Advice: What to Stop Doing & What to Start Doing

### Stop Doing
- **Stop writing new standalone solver files with zero callers.** Breadth is already **84.6% weighted** — more un-wired modules hurt clarity without helping users.
- **Stop growing `main.rs`, `cad_rows.rs`, and `unstructured_rans.rs`.** Enforce a soft cap (~1,500 LOC per file) on every new PR.
- **Stop leaving `README.md` and `launcher.rs` manually duplicated from `MODULE_MAP.md`.**

### Start Doing (Highest-ROI Next 4 Weeks)
1. **Sync `README.md`, `ALPHA_QUICKSTART.md`, and `launcher.rs`** (+ automated parity test against `MODULE_MAP.md`).
2. **Add `Default` to `UnstructuredRansConfig`, expose `--limiter` / `--gradient-scheme` / `--sa-neg` / `--sst-sust` / `--spalding-wall` on CLI, and add RANS checkpoint/restart.**
3. **Extract `scripts/bb_occt_worker.py` + persistent worker mode** and live-test `sweep`/`draft`/`ellipse`/`spline`/`rib`/`groove`.
4. **Build an `mms/` (Method of Manufactured Solutions) test group** inspired by `SU2/TestCases/mms` — mathematically proves 2nd-order convergence of `unstructured_rans.rs` in seconds on any laptop without waiting 17 hours!
5. **Split `blackbird-cli/src/main.rs`** into per-domain submodules (`src/cmd/*.rs`) — immediate compile-time & reviewability win.
6. **Run the live `Tet10` convergence table** and **wire `krylov.rs` into a real runnable solver** with measured speedup numbers.

---

*Reviewed directly against `F:\Blackbird` (`53a187a`) and `F:\Blackbird\study\SU2` (`f2ebfbe`). Every file size, reference count, CI job status, and gate figure was measured live on 2027-01-01.*
