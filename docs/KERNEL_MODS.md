# Kernel vs mods — what loads, what is linked, and the measured RAM cost

> **Status labels** follow `AGENTS.md` §2: `design-only` / `draft` / `built` /
> `compiled` / `run-proven`. This document classifies the 21 workspace crates
> as they exist in the tree today and reports a RAM measurement taken on the
> Dell host on 2026-12-22. Numbers are measured, not estimated.
> **Scope**: the extension architecture contract is in `Mods.md`; the
> per-crate map is `AGENTS.md` §5; the receipt/byte-identity rules are
> `AGENTS.md` §18.

## 1. Short answer

Blackbird today has **one static binary per adapter** (CLI, MCP, daemon, UI)
that links **all 21 workspace crates**. Every crate is always loaded; none
is dynamically loaded or unloaded on demand. The kernel/mod split that does
exist is at the **capability** level:

- **Kernel (cannot be edited by a mod)**: `blackbird-ext-abi` (the mod ABI
  contract and the sealed-target list), `blackbird-core` (scene schema,
  hashing, receipts, preflight invariants, governor), and
  `blackbird-ext-host` (discovery, manifest validation, the first-party
  slot table, resolution, backends, hot reload). The host is the one crate
  that ever runs a mod.
- **First-party domain crates** are linked into the adapters and exposed to
  mods as **56 built-in capability slots** (one per solver, closure hook,
  CAD body, mesh reader, live stepper, GPU kernel, data connector, asset
  pack, verify gate, VCS operation, plus the core preflight/codec and view
  hooks). A mod may `add`, `override` or `wrap` a slot; it can never
  `delete` one or edit a sealed target.
- **External mods** are not workspace crates. They live in `extensions/`
  directories (or `--ext-dir` roots) and load at run time through one of
  five backends: `rune`, `declarative`, `wasm`, `native`, `process`.
- **Missing**: no domain crate is itself a loadable module. The Cargo
  feature `core-only` (`--no-default-features --features core-only`) removes
  the first-party slot table registration but **still links every domain
  crate** into the binary. So the promise "only the kernel + the needed
  extension loads, to minimise RAM" is only partly delivered today: the
  measured saving comes from skipping the extension-host boot and loading
  fewer external mods, not from omitting domain crate code. Splitting domain
  crates into loadable modules is future architecture, not built.

## 2. The three layers

```text
  kernel (always linked, never moddable)
    blackbird-ext-abi   -- frozen manifest / capability / C vtable / bulk / UiSpec / SDK
    blackbird-core      -- scene schema, hashing, receipts, preflight, governor,
                           atmosphere, airfoil, materials/reference contracts,
                           suspension, ground, wind, flight, design studies
    blackbird-ext-host  -- discovery, validation, pins, first-party slots, resolution,
                           backends, hot reload, scene bridge, live host bridge
              |
              v   (narrow library API; the host depends on domain crates)
  first-party domain crates (linked into the adapters; each answers slots a mod can edit)
    solvers, cad, structures, rigid, gpu, live, cluster, circuit, emag, opt,
    data, script, vcs, remote
              |
              v   (library-first: all simulation logic lives here or above the kernel)
  adapters (thin hosts; call the same library API)
    blackbird-cli, blackbird-mcp, blackbird-daemon, blackbird-ui
```

Dependency direction is the one recorded in `AGENTS.md` §5 (read from the
`Cargo.toml` files, which are the authority):

- `blackbird-ext-abi` depends only on serde/serde_json/thiserror — nothing
  else, so `blackbird-core` can hold `AppliedExtension` without a cycle.
- `blackbird-core` depends on ext-abi only.
- `blackbird-solvers` depends on core, rigid, structures.
- `blackbird-ext-host` depends on core, ext-abi, gpu, live, script, solvers
  — it is the one mod host and never the other way round
  (`blackbird-solvers::extension::SceneExtensionHost` is the narrow trait the
  solvers define; the host implements it).
- Adapters (CLI, MCP, daemon, UI) are above everything; the UI holds no
  simulation logic and is excluded from headless builds.
- External mods link nothing in the workspace: they speak the frozen C ABI
  (`BbExtVTableV1`/`BbHostVTableV1`), the WASM ABI, the JSON-lines process
  protocol, the Rune sandbox API, or a declarative JSON pack.

## 3. Crate-by-crate classification (21 crates)

"Slots" = first-party capability slots registered by
`blackbird-ext-host/src/registry.rs` (`register_builtin_*`). A mod can
`override`/`wrap` an editable slot; sealed targets are refused at discovery.
"Linked" = statically linked into the `blackbird` CLI release binary and the
other adapters (`blackbird-mcp`, `blackbird-d`, `blackbird-ui` where noted).

| # | Crate | Layer | Linked today | First-party slots it answers | Mod may edit? | Status |
|---|---|---|---|---|---|---|
| 1 | `blackbird-ext-abi` | kernel | yes | none (the contract itself) | no — sealed ABI, id/path rules, vtable | built |
| 2 | `blackbird-core` | kernel | yes | `preflight:builtin.core`, `scene_codec:builtin.scene_json`, `ui_panel:builtin.workbench`, `viewport_overlay:builtin.flow` (4) | sealed core invariants refused; hooks are editable in the solvers crate | built |
| 3 | `blackbird-ext-host` | kernel (the mod host) | yes | `register_builtin_*` table; 56 slots total | the slot table is feature `builtins` (default); `core-only` = 0 slots | run-proven |
| 4 | `blackbird-solvers` | domain | yes | 12 solvers (`panel_2d`, `vlm`, `propwash`, `unsteady`, `rans`, `unstructured_rans`, `lbm_cpu`, `lbm_gpu`, `rigid`, `structures`, `cht`, `acoustics`) + 7 closure hooks (`ibl_transition`, `post_stall`, `station_incidence`, `wake_velocity`, `turbulence_closure`, `wall_law`, `device_stamp`) = 19 | yes (add/override/wrap through the scene bridge; clamp-free, `Result` hooks) | built |
| 5 | `blackbird-cad` | domain | yes | 3 parametric bodies (`wing`, `fuselage`, `nacelle`) + 5 mesh readers (`stl`, `ply`, `obj`, `3mf`, `step`) = 8 | yes; a CAD builder's output must pass `validate_mesh` | built (P2 glTF reader draft) |
| 6 | `blackbird-structures` | domain | yes | reached through `solver:builtin.structures` (no separate slot) | via the structures solver slot | built |
| 7 | `blackbird-rigid` | domain | yes | reached through `solver:builtin.rigid` (no separate slot) | via the rigid solver slot | built |
| 8 | `blackbird-gpu` | domain | yes | 1 `gpu_kernel:builtin.lbm_d3q19` | yes (`gpu_kernel` dispatch with budget check; 256 MiB default per extension under the 5,000 MB ceiling) | built |
| 9 | `blackbird-live` | domain | yes | 7 live steppers (`poiseuille`, `cylinder`, `uvlm_wing`, `newmark_cantilever`, `paris_crack`, `miner_fatigue`, `pod_rom`) | yes (`DynamicLiveStepper`; unload restores the builtin) | built |
| 10 | `blackbird-cluster` | domain | yes | none | n/a (host adapter surface only) | built |
| 11 | `blackbird-circuit` | domain | yes | none (no CLI/MCP circuit solver slot yet) | n/a | built |
| 12 | `blackbird-emag` | domain | yes | none | n/a | built |
| 13 | `blackbird-opt` | domain | yes | none | n/a | built |
| 14 | `blackbird-data` | domain | yes | 2 connectors (`open_meteo`, `metar`) | yes (`data_connector`) | built |
| 15 | `blackbird-script` | domain | yes | none (it is the sandbox the `rune` backend and script orchestration use) | n/a | built |
| 16 | `blackbird-vcs` | domain | yes | 3 (`diff_renderer`, `commit`, `integrity` — `integrity` sealed) | yes except sealed `integrity` | built |
| 17 | `blackbird-remote` | domain | yes | none | n/a | built |
| 18 | `blackbird-cli` | adapter | binary `blackbird` | none (boots the host: `--profile`, `--ext`, `--ext-dir`; `ext` subcommands) | n/a | built |
| 19 | `blackbird-mcp` | adapter | binary `blackbird-mcp` (stdio / HTTP) | none; advertises only **loaded** extensions' `mcp_tool` capabilities | n/a | built |
| 20 | `blackbird-daemon` | adapter | binary `blackbird-d` | none; installs the host as the queue's `SceneExecutor` | n/a | built |
| 21 | `blackbird-ui` | adapter | binary `blackbird-ui` (GUI; excluded from headless/CI builds) | `ui_panel`, `viewport_overlay` are rendered natively from `UiSpec`; no egui/wgpu ABI crosses the DLL boundary | n/a | built |

Asset packs (`asset_pack:builtin.materials`, `asset_pack:builtin.reference`)
are data directories (`materials/`, `cases/reference/`), not crates.

Slot count check: `blackbird ext list` on the release binary reports **56**
capabilities across 14 kinds (`solver=12`, `solver_closure=7`, `verify_gate=10`,
`live_stepper=7`, `mesh_importer=5`, `cad_builder=3`, `vcs=3`, `asset_pack=2`,
`data_connector=2`, `preflight=1`, `scene_codec=1`, `ui_panel=1`,
`viewport_overlay=1`, `gpu_kernel=1`).

## 4. Loading mechanism as it exists today

### 4.1 What counts as a mod

A mod is a **directory** discovered under the project's `extensions/` root
(or any `--ext-dir <path>` root appended to it) holding an `extension.json`
manifest plus its entry file(s). Discovery and every manifest read go
through `decode_text` (valid UTF-8, no NUL byte — a UTF-16 or BOM file is
refused by name with the PowerShell fix) and `read_manifest_bytes`
(`MAX_MANIFEST_BYTES = 1 MiB`). `extension.disabled` beside the manifest is
a file, not a flag, so the next process sees the same state.

Manifest validation (all in `blackbird-ext-abi::manifest`):

- ids: ASCII letters/digits/`.`/`_`/`-`, no whitespace, no `/` or `\`, no
  empty namespace segment;
- paths: no empty/NUL, no absolute path, no `C:` drive prefix, no `..`
  segment;
- capability `mode`: `add` / `override` / `wrap` only — `delete` is refused
  by name before schema parsing;
- sealed targets: `bad_reynolds`, `bad_alpha`, `bad_mach`, `bad_ncrit`,
  `bad_terrain`, `bad_wind`, `deny_unknown_fields`, `non_finite`,
  `receipt_hash`, `verify_core`, `builtin.core`, the 5,000 MB `VramBudget`,
  `RunReceipt` SHA-256 and every `verify_gate:builtin.*` prefix are refused
  at **discovery** (the entry is recorded in `registry.rejected()`);
- resolution: `(priority DESC, id ASC)`; an equal-priority clash on the same
  target is `ExtError::AmbiguousOverride`; `wrap` depth is capped
  (`MAX_WRAP_DEPTH`); composition is `wrap` only — re-entry through the host
  table answers `UNKNOWN_CAPABILITY` by contract.

### 4.2 Boot profiles

| Selection | What happens | CLI |
|---|---|---|
| `standard` (default) | discover and load every extension under the roots | `run ...` |
| `core` | **no host at all** (`ExtFlags::boot` returns `None`): no discovery, no slot lookup, no module load | `--profile core run ...` |
| `auto` | load only what a scene names, just in time | `--profile auto run ...` |
| selective | load exactly the named extensions | `--ext a,b run ...` |

`--profile core --ext ...` is refused by name. `--ext-dir <path>` appends
a discovery root.

### 4.3 Backends

| Backend | What runs | Budgets / limits |
|---|---|---|
| `builtin` | first-party slot table only (not an external mod) | 56 slots, feature `builtins` |
| `declarative` | JSON pack: materials, reference tables, `UiSpec`, 256-row `ColorMap` LUT, `.wgsl` kernels (naga-validated; dispatched through wgpu with a `12n + 16` byte budget check) | default 256 MiB VRAM per extension, 5,000 MB governor ceiling |
| `rune` | Rune `=0.14.2` script admitted through the `blackbird-script` sandbox | 10,000,000 instructions, 16 MiB memory, 5,000 ms wall clock, 1 MiB source, 1 MiB captured logs |
| `wasm` | `wasmi` interpreter by default; `wasmtime` JIT only under the opt-in `wasmtime-jit` Cargo feature; four `wasi_snapshot_preview1` shims (`environ_get`, `environ_sizes_get`, `fd_write`, `proc_exit`), any other import refused | `WASM_FUEL_PER_CALL`, `memory_budget_mb` |
| `native` | `.dll`/`.so` through `libloading` from a per-generation **shadow copy** (a rebuild while loaded is never file-locked) | frozen C vtables `BbExtVTableV1`/`BbHostVTableV1`; shadow file removed on unload |
| `process` | child process speaking `blackbird-ext-proc/1` JSON Lines | 16 MiB line cap, 120 s call timeout, 20 ms cancel poll, killed on cancel/timeout/unload/`Drop` |

Hot reload: `load`/`reload` re-read the manifest and verify the
`files[].sha256` pins **before** unloading, so a broken rebuild or a
hand-edited pinned file refuses while the old mod keeps answering.

Provenance: any `override` or `wrap` sets `gate_note.gates_skipped` with
`blackbird_ext_abi::MODDED_MARKER` and the receipt carries
`extensions_applied` with `manifest_sha256`. An unmodded run is
byte-identical to the pre-extension process (pinned by
`an_unmodded_host_reproduces_the_direct_run_byte_for_byte` and
`an_empty_registry_intercepts_nothing_and_reports_no_provenance`).

### 4.4 Cargo features (what `core-only` actually does)

- `blackbird-cli`, `blackbird-mcp`, `blackbird-remote`: `default =
  ["all-builtins"]`; `core-only = []`.
- `blackbird-ext-host`: `builtins` (default) registers the 56-slot
  first-party table; `wasm-wasmi` and `native-dll` are the default backend
  features; `wasmtime-jit` is opt-in.
- `--no-default-features --features core-only` builds the **same loader with
  zero first-party slots**. `scripts/lean-build-gate.ps1` proves the
  difference: the full binary reports 56 slots including
  `preflight:builtin.core`, the core-only binary reports 0 slots and still
  boots a Rune and a native mod and returns to zero loaded on unload.
- Feature selection does **not** remove any domain crate from the binary:
  `blackbird-cli/Cargo.toml` lists all domain crates unconditionally.

### 4.5 What is missing (explicitly not built)

1. **No loadable domain crates.** All 21 crates are statically linked.
   "Kernel only" means the same binary with the host boot skipped, not a
   smaller program.
2. **No lazy or on-demand linkage.** The OS pages in code on first touch
   (which is why a `--version` start touches only ~4.4 MB), but no crate is
   unloaded or omitted at run time.
3. **No built-in-crate-as-module packaging.** A built-in solver can be
   overridden by an external mod, but it cannot be shipped/loaded as a
   separate `.dll`/`.wasm` in place of the linked one.
4. **`cluster`, `circuit`, `emag`, `opt`, `remote` expose no extension
   slot** today (they run through their own CLI commands only).
5. What remains unproven on this host only: the Linux behaviour of the
   extension crates is covered by CI's `extensions` test group (see the
   latest CI run), not re-run here.

## 5. Measured RAM (same PC, same scene, same binary)

**Host**: Dell G15 5530, Windows, `x86_64-pc-windows-msvc`, release build.
**Binary**: `blackbird.exe` **38.8 MB** (shipped `all-builtins` build).
**Workload**: `cases/wing_vlm_re1e6/scene.json` (VLM wing).
**Harness**: `scripts/measure-ram.ps1` — starts the process, polls
`PeakWorkingSet64` every 2 ms while it is alive (PowerShell 5.1 reads 0
after the child exits), 5 runs per case, median reported.
**Shipped extensions found under the project `extensions/` root**:
`user.demo` (rune, `memory_bytes` 1189) and `user.native` (native,
`memory_bytes` 0), both `state: loaded` under the standard profile.

| Case | Arguments | Peak MB (median) | min–max MB | Elapsed ms |
|---|---|---:|---:|---:|
| startup only | `--version` | 4.4 | 3.9–7.4 | 74 |
| **kernel only** | `--profile core run <scene>` | **4.3** | 4.3–4.6 | 700 |
| kernel + one Rune mod | `--ext user.demo run <scene>` | 4.3 | 3.1–4.9 | 709 |
| kernel + one native mod | `--ext user.native run <scene>` | 4.3 | 4.1–4.9 | 700 |
| scene auto | `--profile auto run <scene>` | 4.3 | 4.2–7.3 | 712 |
| **full standard** | `run <scene>` (loads both discovered mods) | **4.4** | 4.2–4.5 | 723 |

Raw JSON: produced by `powershell -ExecutionPolicy Bypass -File
scripts\measure-ram.ps1 -Runs 5 -OutJson ram-standard.json`.

### How to read these numbers (honest)

- The **difference between kernel-only and full load is ~0.1 MB** (4.3 vs
  4.4 MB median), inside the 0.1–4 MB run-to-run spread. Loading two tiny
  external mods and booting the extension host costs almost nothing on this
  workload.
- This is **not** evidence that "only the kernel loads saves RAM" in the
  sense the team means: it is evidence that **the static binary dominates**
  and that skipping the host/mod load does not shrink the process because
  all 21 crates (and the solver code) are already mapped in. The real memory
  drivers in Blackbird are solver working sets (meshes, LBM lattices,
  RANS fields), which grow with the case, not with the mod count.
- The **kernel-only** figure above is `--profile core` (host boot skipped)
  on the shipped binary. A genuinely lean **core-only feature** build
  (`--no-default-features --features core-only`) was also built and
  measured; the result (§5.1) is the same binary size to the kilobyte —
  proving that the feature removes the slot table, not the linked crates.

### 5.1 Core-only feature build (measured, same session)

Built with `cargo build --release --offline --locked -p blackbird-cli
--no-default-features --features core-only --bin blackbird` through the
MSVC wrapper, then measured with the same harness (`-Runs 5`, same scene).

| Build | Features | `ext list` slots | Binary bytes (MB) | `ext list --boot` loaded | Peak MB median (range) |
|---|---|---:|---:|---:|---|
| shipped | default `all-builtins` | 56 | 40,653,824 (38.77) | 2 (`user.demo`, `user.native`) | 4.3 (4.2–4.5) `standard`; 4.3 (4.3–4.6) `--profile core` |
| core-only | `--no-default-features --features core-only` | 0 | 40,656,384 (38.77) | 2 (same mods) | 4.3 (4.2–4.7) `standard`; 4.5 (4.2–7.8) `--profile core` |

The core-only binary is **2,560 bytes larger** than the shipped one (linker
layout noise; the same 21 crates are linked). It reports 0 first-party slots
but still discovers, loads and runs external mods (`loaded_count = 2` under
`standard`), which is the `scripts/lean-build-gate.ps1` contract. In short:
**a slimmer build does not exist yet**; the only way to cut process memory
today is a smaller case or running the GPU/LBM solvers on smaller grids.

To reproduce the RAM rows: build a release binary, then from the repository
root run `powershell -ExecutionPolicy Bypass -File scripts\measure-ram.ps1 -Exe <path-to-blackbird.exe> -Runs 5 -OutJson ram.json`.

## 6. What a new mod author does (today's flow)

All commands are `blackbird ext ...` from the repository root (or any
project with an `extensions/` directory).

1. **Scaffold** a directory that builds and loads:
   `blackbird ext scaffold user.my_mod --backend rune --kind solver`
   (backends: `rune`, `wasm`, `native`, `process`, `declarative`; default
   output `extensions/<id>`).
2. **Edit** `extension.json` and the entry file. The manifest declares the
   capability (`kind`, `id`, `mode` = `add`/`override`/`wrap`, `priority`,
   optional `vram_budget_mb`/`memory_budget_mb`), and `files[]` pins with
   SHA-256 for any binary/script artefact.
3. **Build** it if the backend needs it: `blackbird ext build user.my_mod`
   (Rune/declarative need no build; native/WASM compile the fixture).
4. **Validate** before loading: `blackbird ext validate <dir>` /
   `blackbird ext inspect user.my_mod`.
5. **Load / call / reload / unload**:
   `blackbird ext load user.my_mod`,
   `blackbird ext call <capability address> --args '{...}'`,
   `blackbird ext reload user.my_mod`,
   `blackbird ext unload user.my_mod`.
   Or run a scene through the mod in one command:
   `blackbird ext run user.my_mod <scene.json>` (load, solve, unload).
6. **Use it in a run**: `blackbird --ext user.my_mod run <scene.json>`
   (selective profile), or leave it in `extensions/` and use the default
   `standard` profile (`--profile auto` loads only what a scene names).
7. **Turn it off** without deleting: `blackbird ext disable user.my_mod`
   (writes `extension.disabled` beside the manifest).

A mod's capability answers with data (JSON or ABI structs); the host
checks every numeric answer (`parse_solver_answer` refuses `null` in a
coefficient slot and any non-finite number by JSON path). A `verify_gate`
mod answers `{"passed": bool, "detail": str?}`; anything else is a failed
gate, and `verify --ext <ids>` reports mod gates separately — it never
turns a missing gate green.

## 7. Evidence and references

- `Mods.md` — the extension architecture plan, §6 measured status.
- `AGENTS.md` §5 (crate map and dependency direction), §18 (extension
  system contract, budgets, gates).
- `crates/blackbird-ext-host/src/registry.rs` — boot profiles, discovery
  roots, `register_builtin_*` slot table.
- `scripts/lean-build-gate.ps1` — full vs core-only slot-count gate.
- `scripts/measure-ram.ps1` — the RAM harness used for §5.
- `crates/blackbird-ext-host/tests/mods_gates.rs` — 38 acceptance gates
  (`good` baseline byte-identity, override/unload, sealed targets, wasm,
  process, live stepper, kernel dispatch, hardenings).
