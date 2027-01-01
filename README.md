<p align="center">
  <img src="docs/assets/blackbird_vangogh_banner.jpg" alt="Project Blackbird — Van Gogh inspired aerodynamic streamlines flowing past a swept-wing jet silhouette" width="100%" />
</p>

<h1 align="center">Project Blackbird</h1>

<p align="center">
  <strong>Headless-first multiphysics &amp; aerodynamics simulation engine in Rust — built for engineers and AI agents.</strong>
</p>

<p align="center">
  <img alt="License: Apache-2.0" src="https://img.shields.io/badge/license-Apache--2.0-blue.svg" />
  <img alt="Rust 1.98.1" src="https://img.shields.io/badge/rust-1.98.1-orange.svg" />
  <img alt="Workspace: 23 crates" src="https://img.shields.io/badge/crates-23-2f81f7.svg" />
  <img alt="Strict breadth: 74.4%" src="https://img.shields.io/badge/strict%20breadth-74.4%25%20(58%2F78)-2ea44f.svg" />
  <img alt="Weighted breadth: 84.6%" src="https://img.shields.io/badge/weighted%20breadth-84.6%25%20(66%2F78)-1f6feb.svg" />
  <img alt="Platforms: Windows & Linux" src="https://img.shields.io/badge/platform-Windows%20%7C%20Linux-555555.svg" />
</p>

---

## What We Are Doing — and How

**Project Blackbird** is an open-source, headless-first physics simulation engine written in **Rust**. It performs the real numerical maths — panel methods, vortex lattice, finite-volume RANS, lattice-Boltzmann fluid dynamics, finite-element structures, rigid-body contact dynamics, MNA circuits, electromagnetics, and multi-objective optimization — and emits **deterministic JSON results with SHA-256 provenance receipts**. The desktop 3D GUI is optional.

### Core Engineering Principles
- **Clean-room, literature-backed solvers:** Algorithms are implemented from open published papers (Drela 1989, Lehmann 2022, Ginzburg et al., Guo et al., Smagorinsky 1963 / Lilly 1967, Roache GCI) — never copied from GPL or non-commercial projects.
- **Strict oracle boundary:** External GPL/LGPL tools (**Gmsh**, **FreeCAD**, **CalculiX**, **SU2**, **OpenFOAM**, **XFOIL**, **AVL**) run solely as separate child processes communicating via files. None are linked or vendored.
- **Fail loudly, never guess:** Unknown units, non-watertight meshes, out-of-range Mach numbers, missing provenance, or unphysical inputs return structured errors naming the offending field.
- **Built for modest hardware:** Headless CPU solvers need no GPU; the GUI and GPU LBM paths need a wgpu/Vulkan/DX12 adapter (RTX 3050 6 GB baseline, 5,000 MB hard VRAM ceiling; measured on a Dell G15 5530, integrated-graphics performance unmeasured).
- **Agent-native & scriptable:** Every solver is reachable through one Rust library API, a JSON CLI (`blackbird`), an MCP server (`blackbird-mcp`), a persistent daemon (`blackbird-d`), and a sandboxed Rune scripting runtime.

> **New here?** Start with the 5-minute quickstart: [`docs/ALPHA_QUICKSTART.md`](docs/ALPHA_QUICKSTART.md) (Windows zip via `scripts\package-alpha.ps1`, Linux tarball via `scripts/package-alpha.sh`).

---

## Repository Statistics at a Glance

_Measured from the tree this README ships in; regenerate with the Source commands before quoting. Breadth from [`docs/MODULE_MAP.md`](docs/MODULE_MAP.md):_

| Metric | Value | Source |
|---|---:|---|
| Workspace crates | **23** | `crates/` |
| Rust source files | **318** | `git ls-files -- '*.rs'` |
| Lines of Rust | **350,859** | `crates/**/*.rs` |
| WGSL compute & render shaders | **6** | `git ls-files -- '*.wgsl'` |
| Code files passing Apache-2.0 header check | **347 / 347** | `scripts/apply_license_headers.py --check` |
| Tracked breadth modules | **78** | [`docs/MODULE_MAP.md`](docs/MODULE_MAP.md) |
| Modules `DONE` / `PARTIAL` / `MISSING` | **58 / 16 / 4** | [`docs/MODULE_MAP.md`](docs/MODULE_MAP.md) |

---

## Progress Counter — How Much Is Done vs. Left

_Source of truth: [`docs/MODULE_MAP.md`](docs/MODULE_MAP.md) (reproducible via §4 PowerShell snippet). "DONE" measures gated breadth, **not** accuracy parity with ANSYS or CATIA._

```text
Strict Breadth   (DONE / 78)               [███████████████░░░░░]  74.4%  (58 / 78)
Weighted Breadth ((DONE + 0.5×PARTIAL)/78) [█████████████████░░░]  84.6%  (66 / 78)
In Progress      (PARTIAL / 78)            [████░░░░░░░░░░░░░░░░]  20.5%  (16 / 78)
Still Left       (MISSING / 78)            [█░░░░░░░░░░░░░░░░░░░]   5.1%  (4 / 78)
```

### Honest Accuracy Gate Status

Red gates are **never** hidden or widened to look green:

| Tier / Gate | Status | Evidence & Notes |
|---|---|---|
| Tier 0 — 2D panel + IBL (`panel_2d`) | **GREEN** | NACA 0012/2412 `Cl` ≤ 3%, `Cd` ≤ 10% vs XFoil ref, sweep < 5 s (attached flow only) |
| Tier 1 — 3D horseshoe VLM, propwash, unsteady | **GREEN** | Induced drag ≤ 5%, slipstream ≤ 5%, unsteady peak `Cl` ≤ 12%. AVL numeric parity **deferred** |
| Tier 2 — CPU/GPU D3Q19 LBM canonical | **GREEN** | Poiseuille & canonical proofs pass |
| **S4** — GPU external-flow LBM cylinder drag | **RED** | `-16.1%` vs reference (physical resolution limit `~8,333 cells/D`, >6 GB VRAM) |
| **S2** — Unstructured RANS Ladson drag | **RED** | +45.6 counts vs 5-count gate at 112,640 cells (~17 h full run not started) |
| **S3** — Unstructured RANS grid study | **GREEN** | `run_block_grid_study_refined`: `c2 = 0.834% < 3.0%`, `gci_fine = 0.186%`, `|cl|/cd <= 1.09%` |
| Roadmap analytical benchmarks | **GREEN** | `blackbird benchmark-suite --format markdown`: **7/7 PASS** |
| Structures & rigid-body dynamics | **GREEN** | `structures` + `rigid` verify groups; CalculiX 2.24 `C3D4` & `C3D10` parity (`10^-8`–`10^-9`) |
| VTK / VTU external export (`B5`) | **GREEN** | Verified externally with VTK 9.7.3 + meshio 5.3.5 (`scripts/verify_vtk_external.py`) |

Full measured numbers live in [`docs/VALIDATION_GATES.md`](docs/VALIDATION_GATES.md).

---

## Architecture

Blackbird enforces a strict **library-first, thin-adapter** dependency direction: all simulation logic lives inside the core, CAD, solver, and GPU crates; scripts orchestrate solves above solvers; CLI, daemon, MCP, and GUI remain thin clients calling the same library APIs.

```mermaid
flowchart TB
  subgraph Foundation["Foundation & ABI"]
    ext_abi["blackbird-ext-abi"]
    core["blackbird-core"]
    cad["blackbird-cad"]
    circuit["blackbird-circuit"]
  end

  subgraph Physics["Physics, Meshing & Compute"]
    solvers["blackbird-solvers"]
    gpu["blackbird-gpu"]
    structures["blackbird-structures"]
    rigid["blackbird-rigid"]
    emag["blackbird-emag"]
    opt["blackbird-opt"]
    data["blackbird-data"]
    cluster["blackbird-cluster"]
  end

  subgraph Runtime["Runtime & Orchestration"]
    live["blackbird-live"]
    daemon["blackbird-daemon"]
    script["blackbird-script"]
    ext_host["blackbird-ext-host"]
    vcs["blackbird-vcs"]
    remote["blackbird-remote"]
  end

  subgraph Adapters["Thin User & Agent Adapters"]
    cli["blackbird-cli (blackbird)"]
    mcp["blackbird-mcp (blackbird-mcp)"]
    ui["blackbird-ui (blackbird-ui)"]
  end

  ext_abi --> core
  core --> solvers
  core --> gpu
  core --> structures
  core --> rigid
  core --> emag
  core --> opt
  core --> data
  core --> cluster
  cad --> structures
  cad --> rigid
  solvers --> live
  solvers --> daemon
  solvers --> script
  solvers --> ext_host
  gpu --> live
  gpu --> daemon
  gpu --> ext_host
  structures --> live
  live --> ext_host
  script --> ext_host
  ext_host --> cli
  ext_host --> mcp
  ext_host --> ui
  daemon --> cli
  daemon --> mcp
  vcs --> cli
  remote --> cli
```

### Workspace Crates (23)

| Crate | Purpose |
|---|---|
| `blackbird-ext-abi` | Frozen extension ABI: manifest/capability schemas, C vtables, bulk slices, `UiSpec` |
| `blackbird-core` | Scene JSON (`0.1.0`), SHA-256 receipts, ISA + ΔISA atmosphere, airfoils, VRAM governor, Job Object runner (`job_runner`), `ooc`, wind, ground, suspension, 6-DoF flight, design studies |
| `blackbird-cad` | Parametric bodies, STL/PLY/OBJ/3MF/glTF/GLB/STEP intake, validation/repair, 2D sketcher, feature tree, mates, plane frames, provenance-backed face picking, OCCT `bb-geom/1` (`revolve`/`loft`/`sweep`/`draft`/`slot`/`ellipse`/`spline`) |
| `blackbird-solvers` | Panel 2D, NeuralFoil-style cross-check, VLM + AVL `.avl` import, propwash, unsteady/dynamic stall, CPU LBM, structured + Gmsh RANS (opt-in Waves 1–2 limiters/QR-WLS/SA-neg/SST-SUST/Spalding), CHT, acoustics, 1D compressible, plus library modules (`sph`, `fsi_coupled`, `compressible_flux`, `krylov`) |
| `blackbird-gpu` | `wgpu 31` adapter ranking, governor-checked compute kernels, D3Q19 FP32/FP16 LBM, external-flow LBM, WGSL `BlockCsr<4>` FP32/`f16`-packed SpMV, plus opt-in `--features cuda-ptx` **runtime library probe** (`cuda_backend.rs`) |
| `blackbird-structures` | FEA (`Bar2`/`Beam2`/`Tri3`/`Tet4`/`Tet10`/`Hex8`/`Quad4`), `Tri6` surface loads, Keast-11 modal mass, thermal, buckling, fatigue, fracture, composites, nonlinear, explicit, SIMP topology, CalculiX 2.24 bridge, mesh study |
| `blackbird-process` | Additive manufacturing (AM inherent-strain) and Directed Energy Deposition (DED Goldak/Rosenthal) |
| `blackbird-optics` | Ray/Fresnel/ABCD optics and 2D TM FDTD |
| `blackbird-cluster` | RCB/slab partitioning, thread ranks, SHA-256 `TcpMeshTransport`, mock SU2/OpenFOAM adapters, plus opt-in `--features mpi` **runtime library probe** (`mpi_shim.rs`) |
| `blackbird-rigid` | Rigid-body dynamics: GJK/EPA, BVH, XPBD joints, CCD, islands/sleep, terrain/mesh colliders, live stepper |
| `blackbird-circuit` | SPICE-style MNA: DC, transient, AC sweep, diode/BJT/MOSFET/op-amp/logic gates |
| `blackbird-emag` | 2D/3D magnetostatics FEM, Lorentz force, eddy-current skin depth and loss |
| `blackbird-opt` | Latin hypercube sampling, RBF surrogate, NSGA-II, SVD POD ROM, robustness, discrete adjoint library (`adjoint.rs`) |
| `blackbird-live` | Real-time steppers (Poiseuille, cylinder LBM, UVLM, Newmark, crack, fatigue, POD-ROM) and typical-section FSI/flutter |
| `blackbird-data` | Frozen-provenance weather import (Open-Meteo, METAR) |
| `blackbird-script` | Sandboxed Rune `0.14.2` scripting layer with execution budgets |
| `blackbird-ext-host` | Extension discovery, registry, 56 first-party slots, declarative/Rune/WASM/native/process backends, hot reload |
| `blackbird-daemon` | Persistent job queue with bounded GPU concurrency & cooperative cancellation (`blackbird-d`) |
| `blackbird-vcs` | Local content-addressed versioning: objects, branches, diff, merge, fsck |
| `blackbird-remote` | Remote compute worker/client with verified receipts and Colab notebook generator |
| `blackbird-cli` | Headless CLI (`blackbird`); JSON on stdout, logs on stderr |
| `blackbird-mcp` | Hand-written MCP JSON-RPC server (stdio and HTTP) |
| `blackbird-ui` | Optional `eframe`/`egui-wgpu` 3D viewport, CAD/CAE Bracket Workbench, undo/redo, live mode |

---

## Current Modules vs. What Is Planned

### Domain Summary (78 Modules Tracked in [`docs/MODULE_MAP.md`](docs/MODULE_MAP.md))

| Domain | Done | Partial | Missing | Highlights |
|---|---:|---:|---:|---|
| **A. CAD & Geometry** | 10 | 3 | 0 | Parametric bodies, STL/PLY/OBJ/3MF/glTF/GLB, repair, 2D sketcher, feature tree, mates, vehicle builder, 3-view SVG; STEP (`A4`) & B-rep edits (`A5`) partial |
| **B. Meshing & Exchange** | 5 | 1 | 1 | Structured meshes, external Gmsh + `MeshReceipt`, VTK/VTU verified externally (`B5`), units contract, named selections |
| **C. Aero & Fluids** | 13 | 7 | 1 | Panel 2D, VLM + AVL import, viscous VLM, BEMT propwash, unsteady stall, Dryden gust, GPU LBM proofs, 1D compressible, CHT, acoustics, FSI; `S3` **PASS** (`0.834%`), `S2`/`S4` **RED** |
| **D. Structures & Dynamics** | 12 | 0 | 1 | Linear static FEA (`Tet4`/`Tet10`/`Tri6`), modal, thermal, buckling, fatigue, fracture, nonlinear, explicit, composites, SIMP topology, rigid bodies, suspension, terrain |
| **E. Electromagnetics & Circuits** | 4 | 0 | 1 | 2D/3D magnetostatics, eddy currents, SPICE-style MNA circuits (`blackbird circuit dc\|transient\|ac`) |
| **F. Optimization & Design** | 3 | 1 | 0 | Design studies (wing + non-wing), LHS/RBF/NSGA-II, discrete adjoint library (`PARTIAL`) |
| **G. Platform, Workflow & UX** | 11 | 4 | 0 | CLI, Rune sandbox, MCP server, daemon, extensions (5 backends), local VCS, materials, weather, live steppers |
| **Total** | **58** | **16** | **4** | **74.4% strict · 84.6% weighted** |

### Planned / Not Yet Implemented (4 `MISSING` Modules)

| ID | Module | Domain | Current State |
|---|---|---|---|
| `B4` | Conforming CGNS / HDF5 import & export | Meshing | Deferred (`hdf5` banned by policy) |
| `C20` | Scale-resolving RANS (LES / DES on RANS meshes) | Fluids | Smagorinsky LES exists in GPU LBM only |
| `D13` | Crash / impact simulation (material failure + contact) | Structures | Explicit Taylor/Hertz exist (`D7`) |
| `E5` | Full-wave / antenna electromagnetics | EMAG | Static & eddy current only |

### Near-Term Priorities
1. **Resolve red accuracy decisions:** Close or re-scope **S2** (Ladson RANS drag) and **S4** (GPU-LBM cylinder drag). S3 (RANS grid study) passes; keep it green.
2. **Fixed-wing workflow polish:** External AVL numeric parity dataset (`C4`) and end-to-end trainer study → polar → report pipeline.
3. **Drone / mechatronics learning path:** Add CLI subcommand for `blackbird-circuit` (`E4`) plus a guided motor/ESC scenario.
4. **Teammate alpha verification (`G15`):** Independent human run of the Windows zip or Linux tarball from [`docs/ALPHA_QUICKSTART.md`](docs/ALPHA_QUICKSTART.md).

---

## Building & Running

### Windows (MSVC)

Always build through the wrapper script (clears global MinGW `CC`/`CXX` and loads VS MSVC):

```powershell
.\scripts\cargo-msvc.ps1 test --workspace --locked
.\scripts\cargo-msvc.ps1 clippy --workspace --all-targets --locked -- -D warnings
.\scripts\cargo-msvc.ps1 run --release --bin blackbird -- verify
.\scripts\cargo-msvc.ps1 run --release --bin blackbird -- polar --airfoil 0012 --alpha-start 0 --alpha-end 8 --alpha-step 2
.\scripts\cargo-msvc.ps1 run --release --bin blackbird -- run scripts/examples/polar_sweep.rn
.\scripts\package-alpha.ps1 -Exe <path-to-release-blackbird.exe>
```

### Linux

```bash
./scripts/build-linux.sh headless   # workspace minus blackbird-ui, release
./scripts/build-linux.sh ui         # GUI only
./scripts/build-linux.sh all        # everything
./scripts/build-linux.sh verify     # test + clippy + blackbird verify
./scripts/package-alpha.sh          # alpha tarball into dist/
```

### Scenes & Design Studies

One scene JSON selects the solver (`panel_2d`, `vlm`, `propwash`, `unsteady`, `rans`, `cht`, `compressible`, `lbm_poiseuille_cpu`, `gpu_lbm_bench`, `structures`, `rigid`):

```powershell
blackbird run cases/wing_vlm_re1e6/scene.json
blackbird study run cases/design_study_trainer/study.json --out report.json
```

---

## Documentation Map

- [`docs/ALPHA_QUICKSTART.md`](docs/ALPHA_QUICKSTART.md) — 5-minute quickstart and crash-log path
- [`docs/MODULE_MAP.md`](docs/MODULE_MAP.md) — 78 modules, DONE/PARTIAL/MISSING counts, 80% roadmap
- [`docs/VALIDATION_GATES.md`](docs/VALIDATION_GATES.md) — pass criteria, measured numbers, and red gates
- [`docs/KERNEL_MODS.md`](docs/KERNEL_MODS.md) — kernel vs. extension split and measured RAM
- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) · [`docs/SCRIPTING.md`](docs/SCRIPTING.md) · [`docs/remote-worker.md`](docs/remote-worker.md) · [`docs/HARDWARE_BASELINE.md`](docs/HARDWARE_BASELINE.md)
- [`AGENTS.md`](AGENTS.md) — build rules, crate boundaries, and non-negotiable engineering contracts

---

## License & Attribution

Copyright (c) 2026 **Kalpajit Bepary — Project Blackbird (Vayu Dynamics)**.

Project Blackbird is open source under the **Apache License, Version 2.0** ([LICENSE](LICENSE), SPDX `Apache-2.0`). Everyone may use, copy, modify, and redistribute it — including commercially and in edited versions — under that license.

- **Attribution stays:** retain copyright notices, file headers, `LICENSE`, and [NOTICE](NOTICE) in copies and modified versions, credit **Kalpajit Bepary — Project Blackbird (Vayu Dynamics)** (`https://github.com/Vayu-Dynamics/Blackbird`), and mark modified files as changed per Apache-2.0 §4.
- **No warranty:** provided "AS IS" under Apache-2.0 §§7–8.
- **Prior releases:** copies distributed under earlier terms (`MIT OR Apache-2.0`, then the short-lived proprietary `LICENSE.txt`) remain governed by the terms accompanying those copies.

## Contributing & Community

Contributions are welcome! Please read [CONTRIBUTING.md](CONTRIBUTING.md) for build/test instructions, header checks (`python3 scripts/apply_license_headers.py --check`), and oracle-boundary rules, and [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md) for community standards.
