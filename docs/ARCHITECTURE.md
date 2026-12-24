# Blackbird Architecture

Last synced: 2026-12-24 (21 workspace crates; source of truth remains the code
and `AGENTS.md`).

## 1. Design principles

- **Library-first, thin adapters**: simulation logic lives in `blackbird-core`,
  `blackbird-cad`, `blackbird-solvers`, `blackbird-gpu`, `blackbird-rigid`,
  `blackbird-structures`, `blackbird-circuit`, `blackbird-emag` and
  `blackbird-opt`. The CLI (`blackbird`), daemon (`blackbird-d`), MCP server
  (`blackbird-mcp`) and GUI (`blackbird-ui`) are adapters over the same
  library APIs. Scripts (`blackbird-script`) orchestrate solves and never run
  inside a solver hot path.
- **Headless by construction**: every solver path works without a GPU, a
  display, or the GUI. GUI dependencies exist only in `blackbird-ui`, which is
  excluded from headless builds. Results go to stdout as JSON; logs go to
  stderr through `tracing`.
- **Deterministic and replayable**: default seed `0`, canonical SHA-256 scene
  hashing, immutable run receipts, append-only journals, and `float_roundtrip`
  enabled so persisted numbers round-trip bit-exactly.
- **Fail loudly**: unknown units, non-watertight meshes, a future
  `schema_version`, a non-finite input, or a VRAM request above the 5,000 MB
  hard ceiling stop with a named diagnostic. A measurement a backend cannot
  take is `None`, never a fabricated number.
- **Honest status**: features are `design-only` / `draft` / `built` /
  `compiled` / `run-proven`. Only `blackbird verify` or the equivalent test
  passes a gate; S2, S3 and S4 remain RED (see `docs/VALIDATION_GATES.md`).

## 2. Crate dependency DAG

Real dependency direction (from each `Cargo.toml`; `AGENTS.md` §5 has the
per-crate detail):

```text
blackbird-ext-abi      (manifest, capability table, C ABI, UiSpec, bulk views)
blackbird-core         (scene, receipts, atmosphere, airfoils, governor,
                        preflight, ground/wind/suspension/flight, project)
blackbird-cad          (mesh intake + validation + repair, parametric bodies,
                        sketch/features/mates, glTF/GLB/STEP, vehicles)
blackbird-solvers      (panel_2d, neuralfoil, vlm, avl, propulsion, gust,
                        unsteady, lbm, rans, unstructured_rans, cht, acoustics,
                        compressible, structures bridge, trim, benchmark,
                        scene_run, extension seam, solver_closure, hook_wire)
blackbird-gpu          (adapter ranking, governor checks, D3Q19 bench,
                        external-flow LBM, mod kernel dispatch)
blackbird-structures   (FEA, modal, thermal, buckling, fatigue, fracture,
                        composites, nonlinear, explicit, SIMP, mesh)
blackbird-rigid        (GJK/EPA, BVH, XPBD, CCD, terrain/mesh contacts,
                        snapshots, live stepper)
blackbird-circuit      (MNA DC/AC/transient, level-1 devices, logic gates)
blackbird-emag         (2D/3D magnetostatics, Lorentz force, eddy currents)
blackbird-opt          (LHS, RBF surrogate, NSGA-II)
blackbird-data         (frozen-provenance weather; ERA5 credential check)
blackbird-daemon       (persistent job queue, cancellation, blackbird-d)
blackbird-script       (sandboxed Rune 0.14.2 orchestration layer)
blackbird-live         (real-time steppers, FSI/flutter, DynamicLiveStepper)
blackbird-cluster      (RCB/slab partitioning, thread ranks, SU2 export)
blackbird-vcs          (content-addressed local versioning)
blackbird-remote       (remote worker/client, bundle verification, Colab gen)
blackbird-ext-host     (registry, discovery, 5 backends, hot reload, hooks)
blackbird-mcp          (stdio + HTTP JSON-RPC MCP server)
blackbird-cli          (blackbird binary; all subcommands)
blackbird-ui           (optional eframe/egui-wgpu GUI; excluded headless)
```

Adapter dependencies are additive: `blackbird-cli` depends on the domain
crates and `blackbird-ext-host`; `blackbird-mcp` mirrors that surface;
`blackbird-ui` depends on the same libraries and holds no solver logic.

### Extension host seam

`blackbird-solvers` defines the narrow `SceneExtensionHost` trait and typed
solver-closure hooks; `blackbird-ext-host` implements them on
`ExtensionRegistry`. Solvers never depend on the host crate. The ext host
crate is wrapped in `Arc<Mutex<ExtensionRegistry>>` by adapters (`SharedLiveHost`).
Calls are ref-counted per extension in `ExtensionRegistry::active_calls`;
`unload` and `reload` refuse with `ExtHostError::Busy { id, active }` while a
call is in flight, so a lifecycle change cannot tear down a backend mid-answer.
Capability policy is add/edit only (`Add`/`Override`/`Wrap`; `delete` is
refused before schema parsing), resolution is deterministic
`(priority DESC, id ASC)`, and sealed core invariants cannot be overridden.

### Launcher selection model

`blackbird-core::launcher` is the single shared selection model
(`launcher.json`: profile + enabled module ids, dependency-closed). CLI, MCP,
daemon and UI boot from it via `--launcher FILE` or `$BLACKBIRD_LAUNCHER`.
Selection gates what boots and is callable; domain modules are not yet
dynamically loadable, so idle-RAM saving is small (measured ~0.1 MB; stated
honestly in `AGENTS.md`).

### Project persistence

`blackbird-core::project::Project::save` writes a sibling temp file
(`<name>.tmp-<pid>`), `sync_all`s it, copies the previous file to
`<name>.bak`, and renames the temp over the target. A failed save leaves the
previous project untouched and removes the temp file. Strict `Project::load`
refuses corrupt JSON; `Project::load_with_recovery` falls back to `.bak` and
reports `recovered_from_backup: true`, which the UI logs on open.

### Benchmark report contract (Phase 3)

`blackbird_solvers::benchmark::BenchmarkReport` is the common JSON record for
solver benchmarks: identity, solver version, optional source revision/hardware,
mesh/conditions/settings, reference data, measured results, optional relative
error, convergence, execution time, optional memory (null when unmeasured),
acceptance status (`passed` / `failed` / `not_run`) and verification level
(`unit_test` / `numerical_consistency` / `grid_convergence` /
`analytical_validation` / `experimental_validation`). It adapts
`CaseVerificationResult` without inventing a relative error.

## 3. Scene and provenance contract

- `CaseScene` (`schema_version` `"0.1.0"`): canonical SHA-256 `canonical_hash`;
  optional `solver` (default `panel_2d`, not serialized, so old hashes hold);
  optional `aircraft`, `mesh`, `terrain`, `wind` and `named_selections` fields
  are omitted when absent, keeping old scene hashes unchanged.
- `RunReceipt`: `run_id`, `scene_hash`, `solver`, `solver_version`, `seed`,
  `host_gpu`, `status`, `results_hash`, `headline_coefficients`; additive
  fields (`extensions_applied`, `gate_note`, `worker`) are omitted when absent.
- `blackbird_solvers::run_scene` is the single CPU dispatch: preflight first
  (first blocker stops the run), then the solver, then receipt + results.
- `JournalEntry` records mutations for `journal.jsonl`.

## 4. Atmosphere and airfoils

- ISA (`T0 = 288.15 K`, `p0 = 101,325 Pa`, `rho0 = 1.225 kg/m^3`, lapse
  `0.0065 K/m` to 11,000 m, isothermal to 20,000 m) plus `temperature_offset_k`.
- Geometric, pressure and density altitudes are always distinct fields.
- NACA 4-digit, UIUC `.dat` (Selig/Lednicer) and Kulfan CST airfoils.

## 5. Solver tiers

| Tier | Module | Method | Limits |
|---|---|---|---|
| 0 | `panel_2d`, `neuralfoil` | Linear-vorticity panel + integral boundary layer; calibrated thin-airfoil surrogate as a second opinion (not MIT NeuralFoil weights) | Attached flow only (band ±12.5° at the headline); stall out of scope |
| 1 | `vlm`, `avl`, `propulsion`, `gust`, `unsteady` | Horseshoe VLM (stations for sweep/dihedral, ground effect, sideslip, spanwise gust), BEMT propwash, Dryden gust, Leishman–Beddoes unsteady | Mach limits per formulation (`VLM_PG_MACH_LIMIT = 0.7`, viscous Korn `0.88`); AVL import solves all surfaces together on one lattice (sweep/dihedral/incidence/controls applied; flat-plate sections, no AVL-binary parity claimed) |
| 2 | `lbm`, `gpu` external LBM | CPU D3Q19 Poiseuille; GPU D3Q19 benchmark + voxelized external flow (Bouzidi walls, Smagorinsky LES, momentum-exchange) | S4 cylinder drag RED: resolution limit ~8,333 cells/D, `tau-1/2 = 1.2e-4`, drift 7.3% |
| 3 | `rans`, `unstructured_rans` | Cell-centred SIMPLE FVM; SA / k-omega SST; Gmsh `.msh` v2 import by physical-group name | Drag-only headline; S2 and S3 RED (Ladson +45.6 counts at 112,640 cells; grid change 14.86% → 10.80% vs <3%) |
| extras | `compressible`, `cht`, `acoustics`, `structures`, `rigid`, `circuit`, `emag`, `opt` | 1D Euler (HLLC/MUSCL), conjugate heat transfer, FWH + 1D duct modes, FEA/structures, rigid bodies, MNA circuits, magnetostatics, design studies | Each documented in its module/docs; zero aero headline coefficients where not aerodynamic |

Headline rule: panel/VLM/propwash/unsteady take lift from their solver; RANS
is drag only (`cl = cm = 0`, `attached_flow = false`); CPU LBM Poiseuille,
GPU bench, structures and rigid report all headline coefficients as zero with
`attached_flow = false`. Never bind a headline coefficient to a throughput.

## 6. Packaging and platforms

- Windows: `scripts/cargo-msvc.ps1` (loads MSVC env, clears MinGW CC/CXX);
  `scripts/package-alpha.ps1` stages `blackbird.exe` + `blackbird-ui.exe` +
  `launch-gui.cmd` + docs/examples/licences and zips
  `blackbird-alpha-<version>-win-x64.zip`. `-SkipUi` produces a CLI-only
  bundle recorded as `ui_included: false`.
- Linux: `scripts/build-linux.sh headless|ui|all|verify`;
  `scripts/package-alpha.sh` stages `blackbird` + `blackbird-ui` +
  `launch-gui.sh` + `blackbird.desktop` + `blackbird.svg` and archives
  `blackbird-alpha-<version>-linux-x64.tar.gz`. `BLACKBIRD_SKIP_UI=1` for
  CLI-only. The Bash script is syntax-logic reviewed on the Windows host; CI
  runs it on `ubuntu-latest` with smoke checks.
- `blackbird-ui` handles `--version` and `--help` headlessly, so package and
  CI smoke checks can verify the staged GUI binary without a display.
- CI: `.github/workflows/ci.yml` jobs `tests`, `clippy`, `verify`, `package`,
  `summary`, gated `mod-lifecycle`. See `docs/CI_PIPELINE.md`.
