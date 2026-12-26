# Project Blackbird

Blackbird is a headless-first physics simulation engine written in Rust,
focused on aerodynamics and built for both human engineers and AI agents.
It does the actual maths — panel methods, vortex lattice, RANS, LBM, FEA,
rigid bodies, circuits and more — and prints deterministic JSON results
with SHA-256 receipts. The GUI is optional.

Proprietary / Source-Available (see [LICENSE.txt](LICENSE.txt)), Windows and Linux, designed to run on
modest hardware (integrated graphics included, no dedicated GPU required).

**New here?** Start with the 5-minute quickstart:
[`docs/ALPHA_QUICKSTART.md`](docs/ALPHA_QUICKSTART.md) (alpha bundle:
`blackbird` CLI executable + optional `blackbird-ui` GUI + launcher scripts
+ example scenes; Windows zip built by `scripts\package-alpha.ps1`, Linux
tarball by `scripts/package-alpha.sh` or the CI `blackbird-alpha-Linux-x64`
artifact; `-SkipUi` / `BLACKBIRD_SKIP_UI=1` builds a CLI-only bundle and
records `ui_included: false`).

## Honest status (2026-12-22)

Accuracy tiers are labelled; a red gate is never hidden. Full module map
with 78 modules and DONE/PARTIAL/MISSING counts: [`docs/MODULE_MAP.md`](docs/MODULE_MAP.md).

| Tier / area | What is built | Gate state |
|---|---|---|
| 0 — 2D panel + integral boundary layer, NeuralFoil-style cross-check | NACA/UIUC/CST airfoils, polars, compressibility + Kirchhoff post-stall | **Green**: NACA 0012/2412 Cl within 3%, Cd within 10% of XFoil, sweep < 5 s. Attached flow only |
| 1 — 3D horseshoe VLM (sweep, dihedral, ground effect, sideslip, spanwise gust), BEMT propwash, Dryden gust, unsteady/dynamic stall | Wing, whole-aircraft assembly, AVL `.avl` import, viscous/compressible VLM | **Green** scene gates (VLM induced drag vs lifting line 5%, propwash 5%, unsteady peak Cl 12%). AVL numbers comparison deferred |
| 2 — LBM | CPU D3Q19 Poiseuille + GPU benchmark; GPU external-flow LBM (voxelizer, Bouzidi walls, Smagorinsky LES, momentum-exchange force) | Poiseuille/canonical gates green. **S4 RED**: cylinder Cd 1.0954 (−8.7% vs 1.2), window drift 7.3% — resolution limit (~8,700 cells/D) |
| 3 — RANS | Structured SIMPLE FVM (laminar/SA/k-ω SST) + Gmsh `.msh` v2 unstructured import; drag-only headline | **S2 RED**: Ladson drag +45.6 counts vs 5 (~17 h to close, not run). **S3 RED**: grid study 14.86% → 10.80% vs < 3%. S1 letter met |
| Structures & dynamics | Linear static FEA, modal, thermal, buckling, fatigue, fracture, composites, nonlinear, explicit, SIMP topology, rigid-body contact dynamics, suspension, terrain/contact | Crate tests + `verify` (`structures`, `rigid` groups). Worked cantilever case vs beam theory |
| Electromagnetics, circuits, optimisation | 2D/3D magnetostatics, eddy currents, SPICE-style MNA circuits, NSGA-II/LHS/RBF, design studies | Crate tests; libraries (circuit has no CLI subcommand yet) |
| Platform | CLI (~40 subcommands), MCP server (stdio + HTTP), daemon + job queue, Rune scripting sandbox, local versioning, remote worker, extension system (5 backends, 56 first-party slots), GUI viewport | Built; `docs/KERNEL_MODS.md` has the measured RAM and kernel-vs-mod split |

## Workspace architecture (21 crates)

| Crate | Purpose |
|---|---|
| `blackbird-ext-abi` | Frozen extension ABI: manifest/capability schemas, C vtables, bulk buffers, UiSpec |
| `blackbird-core` | Scene JSON (`0.1.0`), SHA-256 receipts, ISA + ΔISA atmosphere, airfoils, VRAM governor, ground/wind/suspension/flight/design-study |
| `blackbird-cad` | Parametric bodies, STL/PLY/OBJ/3MF/glTF/GLB/STEP intake, mandatory geometry validation, repair, sketch, feature tree, mates, vehicles |
| `blackbird-solvers` | Panel 2D, VLM, AVL import, propulsion, gust, unsteady, LBM, RANS (structured + Gmsh), CHT, acoustics, compressible 1D, one `run_scene` path |
| `blackbird-gpu` | `wgpu` adapter ranking, governor-checked compute kernels, D3Q19 benchmark, external-flow LBM, mod kernel dispatch |
| `blackbird-structures` | FEA, modal, thermal, buckling, fatigue, fracture, composites, nonlinear, explicit, topology optimisation, materials DB, Gmsh meshing |
| `blackbird-rigid` | Rigid-body dynamics: GJK/EPA, BVH, XPBD joints, CCD, islands/sleep, terrain/mesh colliders, snapshots, live stepper |
| `blackbird-circuit` | SPICE-style MNA: DC, transient, AC sweep, level-1 diode/BJT/MOSFET/op-amp/logic gates |
| `blackbird-emag` | 2D/3D magnetostatics FEM, Lorentz force, eddy-current skin depth and loss |
| `blackbird-opt` | Latin hypercube sampling, RBF surrogate, NSGA-II multi-objective optimiser |
| `blackbird-cluster` | RCB/slab partitioning, thread ranks, SU2 case export |
| `blackbird-live` | Real-time steppers (Poiseuille, cylinder LBM, UVLM, Newmark, crack, fatigue, POD-ROM) and typical-section FSI/flutter |
| `blackbird-data` | Frozen-provenance weather import (Open-Meteo, METAR) |
| `blackbird-script` | Sandboxed Rune 0.14.2 driver scripting layer with budgets |
| `blackbird-ext-host` | Extension discovery, registry, 56 first-party slots, declarative/Rune/WASM/native/process backends, hot reload |
| `blackbird-daemon` | Persistent job queue (bounded GPU concurrency), cooperative cancellation, `blackbird-d` binary |
| `blackbird-vcs` | Local content-addressed versioning: objects, branches, diff, merge, fsck |
| `blackbird-remote` | Remote compute worker/client with verified receipts and Colab notebook generator |
| `blackbird-cli` | Headless CLI (`blackbird`); JSON on stdout, logs on stderr |
| `blackbird-mcp` | Hand-written MCP JSON-RPC server (stdio and HTTP) |
| `blackbird-ui` | Optional `eframe`/`egui-wgpu` 3D viewport, workbench, panels, edit history (undo/redo), live mode; bundled with the alpha package and smoke-checked headlessly (`--version`/`--help`) in CI |

## Building & running

### Windows (MSVC)

Always build through the wrapper (it clears global MinGW variables and
loads the MSVC environment):

```powershell
.\scripts\cargo-msvc.ps1 test --workspace --locked
.\scripts\cargo-msvc.ps1 run --release --bin blackbird -- verify
.\scripts\cargo-msvc.ps1 run --release --bin blackbird -- polar --airfoil 0012 --alpha-start 0 --alpha-end 8 --alpha-step 2
.\scripts\cargo-msvc.ps1 run --release --bin blackbird -- run scripts/examples/polar_sweep.rn
.\scripts\package-alpha.ps1 -Exe <path-to-release-blackbird.exe>   # alpha zip into dist\
```

### Linux

```bash
./scripts/build-linux.sh headless   # workspace minus blackbird-ui, release
./scripts/build-linux.sh ui         # GUI only
./scripts/build-linux.sh all        # everything
./scripts/build-linux.sh verify     # test + clippy + blackbird verify
./scripts/package-alpha.sh          # alpha tarball into dist/
```

## Scenes and solvers

One scene format selects the solver. `blackbird run <scene.json>` runs
the selected solver (`panel_2d` by default; also `vlm`, `propwash`,
`unsteady`, `rans`, `cht`, `compressible`, `lbm_poiseuille_cpu`,
`gpu_lbm_bench`, `structures`, `rigid`). Old scenes keep working and keep their hash. Examples:
`cases/wing_vlm_re1e6/scene.json` (VLM) and
`cases/naca0012_rans_re3e6/scene.json` (RANS). The GPU LBM variant is a
benchmark, not a validated body-flow solve. Headline rules are strict:
RANS is drag-only, propwash reports thrust/power/lift, and a benchmark
never reports a headline coefficient.

## Design studies

A study JSON varies named wing geometry parameters on a base scene,
samples them (sweep or seeded Latin hypercube), solves every sample
through the VLM, and records a deterministic report — the same
study/scene/seed gives the same `samples_hash` across the CLI, MCP, and
Rune adapters. Example:
`blackbird study run cases/design_study_trainer/study.json --out report.json`
(schema and Rune module: `docs/SCRIPTING.md`).

## Documentation map

- [`docs/ALPHA_QUICKSTART.md`](docs/ALPHA_QUICKSTART.md) — 5-minute quickstart, crash-log path
- [`docs/MODULE_MAP.md`](docs/MODULE_MAP.md) — 78 breadth modules, DONE/PARTIAL/MISSING, 80%-by-June-2027 set
- [`docs/KERNEL_MODS.md`](docs/KERNEL_MODS.md) — kernel vs mods classification, dependency direction, measured RAM
- [`docs/VALIDATION_GATES.md`](docs/VALIDATION_GATES.md) — pass criteria, measured numbers, red gates
- [`AGENTS.md`](AGENTS.md) — build/test rules, crate boundaries, contracts
- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md), [`docs/SCRIPTING.md`](docs/SCRIPTING.md),
  [`docs/remote-worker.md`](docs/remote-worker.md), [`Mods.md`](Mods.md),
  [`docs/HARDWARE_BASELINE.md`](docs/HARDWARE_BASELINE.md)

## Roadmap

Previously listed "future plans" that are now built: local git-style
versioning (`blackbird-vcs`), remote compute offload with verified
receipts (`blackbird-remote`), and the GUI viewport/workbench
(`blackbird-ui`). What remains is sequenced in
[`docs/MODULE_MAP.md`](docs/MODULE_MAP.md) §3 — starting with the
accuracy-tier decisions (S2/S3/S4) and the fixed-wing + drone/mechatronics
learning path.

## License & Attribution

Copyright (c) 2026 **Kalpajit Bepary — Project Blackbird (Vayu Dynamics)**. All Rights Reserved.

Use of Project Blackbird is governed by the **Project Blackbird License Agreement** in [LICENSE.txt](LICENSE.txt), unless a separate written license from Kalpajit Bepary or Vayu Dynamics governs your use.

- **Evaluation, learning & academic research**: permitted under the terms of [LICENSE.txt](LICENSE.txt), provided you retain all copyright notices, file headers, `LICENSE.txt`, and [NOTICE](NOTICE), and credit **Kalpajit Bepary — Project Blackbird (Vayu Dynamics)**.
- **Commercial use, redistribution, or rebranding**: requires a separate written license agreement.
- **Prior releases**: copies distributed prior to `LICENSE.txt` remain governed by the `MIT OR Apache-2.0` terms accompanying those earlier releases.

## Contributing & Community

Contributions are welcome! Please read [CONTRIBUTING.md](CONTRIBUTING.md) for build/test instructions, solver & licensing rules, and [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md) for community standards.
