# Dependency Audit — Phase 0

Date: 2026-12-24
Audited commit: `5207a31`

Scope: workspace dependency direction between the 21 crates, third-party
dependency versions pinned in root `Cargo.toml`, feature flags, and the
project's do-not-take list. Facts come from each crate's `Cargo.toml` and
the root manifest.

## 1. Third-party dependencies (workspace-pinned)

From the root `[workspace.dependencies]`:

| Crate | Version | Used by (primary) |
|---|---|---|
| `anyhow` | 1.0.105 | CLI, adapters (context-only error reporting) |
| `clap` | 4.6.10 (derive) | `blackbird`, `blackbird-d`, `blackbird-mcp` |
| `faer` | 0.24.4 | RANS, structures, rigid, live |
| `glam` | 0.34.3 | GPU, UI |
| `nalgebra` | 0.35.0 | circuit, rigid, structures |
| `ndarray` | 0.17.2 | solvers, structures |
| `naga` | 31.0.1 (dev-only) | `blackbird-ui` shader validation test |
| `rune` | `=0.14.2` | `blackbird-script` |
| `serde` / `serde_json` | (float_roundtrip) | workspace-wide |
| `sha2` | — | scene hashes, provenance, stores |
| `stl_io` | — | CAD STL reader |
| `thiserror` | — | per-crate error enums |
| `toml` | — | config |
| `tracing` | — | stderr logs |
| `wgpu` | 31.0.1 | `blackbird-gpu`, UI |
| `libloading` | — | native mod backend |
| `wasmi` | 2.0.6 | wasm mod backend (default) |
| `wasmtime` | 51.0.1 | wasm JIT backend (opt-in `wasmtime-jit`) |

Per-crate pins exist only for `ureq`, `bytemuck`, `rayon`, and the egui
stack, per AGENTS.md.

`naga` is dev-only and pinned to the same version `wgpu` 31 links, so the
shader a test parses is the shader the renderer compiles.

## 2. Internal dependency graph (from crate `Cargo.toml` files)

```
ext-abi      -> (no internal deps)
core         -> ext-abi
cad          -> core
structures   -> core, cad
solvers      -> core, rigid, structures
gpu          -> core
data         -> core
circuit      -> (no internal deps)
emag         -> (no internal deps)
opt          -> (no internal deps)
rigid        -> core
cluster      -> core, gpu
daemon       -> core, gpu, solvers
live         -> core, cad, gpu, solvers, structures
script       -> core, daemon, data, solvers
ext-host     -> core, ext-abi, gpu, live, script, solvers
vcs          -> core, cad
remote       -> cli, mcp, ext-host, core, solvers, gpu   (worker/client + Colab notebook)
mcp          -> core, cad, cluster, daemon, emag, ext-host, gpu, live, opt, remote, script, solvers, vcs
cli          -> core, cad, circuit, cluster, data, emag, ext-host, gpu, live, opt, remote, script, solvers, structures, vcs
ui           -> core, cad, cluster, emag, ext-abi, ext-host, gpu, live, opt, remote, rigid, solvers, structures, vcs
```

Design rule (AGENTS.md §5): library-first, thin adapters; simulation logic
only in `core`, `cad`, `solvers`, `gpu`. Verified by inspection: CLI, MCP,
daemon and UI call the same library entry points (`run_scene`, etc.) and
the UI holds no solver logic. UI solves via `solve_panel` calling
`blackbird_solvers::run_scene`.

## 3. Feature flags

- `blackbird-cli`, `blackbird-mcp`, `blackbird-ui`, `blackbird-remote`:
  `default = ["all-builtins"]` (enables `builtins` on `blackbird-ext-host`),
  plus `core-only`.
- `blackbird-ext-host`: `default = ["wasm-wasmi", "native-dll", "builtins"]`,
  opt-in `wasmtime-jit`.
- `blackbird-ext-abi`: `sdk`.

Core-only build measured earlier: 40.66 MB binary, 0 capability slots, load
still works, RAM 4.3–4.5 MB (see `docs/KERNEL_MODS.md`).

## 4. Do-not-take list adherence

Not present as dependencies anywhere in the workspace: `pravash`,
`oxiphysics`, `lbm-rs`, `bevy-sph`, `fvx`, `deep_causality_cfd`,
`nsbu-solver`, `occt-sys`, `opencascade-rs`, `fornjot`, `voxelize-rs`,
`hdf5`, `ocl`, `vulkano`, `rust-gpu`, `gpgpu`, `rust-cuda`/`cust`.
GPL/LGPL tools (SU2, OpenFOAM, OpenLB, waLBerla, XFOIL, AVL, Gmsh,
FreeCAD) are external processes only, never linked or vendored.

## 5. Findings

### DA-1 — `remote` and `mcp` depend on each other's layers (layer inversion smell)
- File / location: `crates/blackbird-remote/Cargo.toml`,
  `crates/blackbird-mcp/Cargo.toml`.
- Actual behaviour: `blackbird-remote` depends on `blackbird-cli` (and
  transitively on nearly every crate) because the remote worker reuses the
  CLI's worker entry surface; `blackbird-mcp` depends on `blackbird-remote`
  for `tokens_equal` (shared constant-time token comparison). This creates
  a wide fan-out from `remote` and a cycle-shaped layering where `remote`
  sits above `cli` in the graph even though `cli` may want remote commands.
- Expected: adapters depend on shared libraries, not on each other's crate
  internals; token comparison should live in a small shared crate or in
  `core`, not force `mcp` → `remote` → `cli`.
- Severity: Low (compile-time coupling and rebuild scope; no runtime fault).
- Correction (Phase 5, optional/low-risk): do not restructure crates in
  this pass unless a clean, test-covered move exists; record the coupling
  as accepted debt with the documented graph in `docs/ARCHITECTURE.md`.
  If touched, move only `tokens_equal` into `blackbird-core` (or keep the
  re-export) so `mcp` does not need `remote`.
- Verification: `cargo metadata` dependency tree before/after; workspace
  clippy + tests unchanged.

### DA-2 — `blackbird-rigid` has no path to `blackbird-gpu` while `live` depends on both
- File / location: `crates/blackbird-live/Cargo.toml` (`core, cad, gpu,
  solvers, structures`), `crates/blackbird-rigid/Cargo.toml` (`core` only).
- Actual behaviour: correct by design (rigid is CPU-only; live bridges
  rigid/solvers/gpu for real-time display). No finding; recorded here so the
  graph in `docs/ARCHITECTURE.md` stays authoritative.
- Severity: Info.
- Correction: none.
- Verification: n/a.

### DA-3 — `blackbird-ui` depends on 14 crates, including `cluster` and `emag`
- File / location: `crates/blackbird-ui/Cargo.toml`.
- Actual behaviour: UI pulls in nearly the whole workspace so the
  workbench can reach every solver family; this is consistent with the
  optional-GUI design and the `core-only` feature path for stripping.
- Severity: Info.
- Correction: none in this plan; keep core-only feature path green.
- Verification: `cargo check -p blackbird-cli --no-default-features`
  remains part of the extension test group.

### DA-4 — Dev-only `naga` pin must track `wgpu`
- File / location: root `Cargo.toml` (`naga = "31.0.1"` dev-dependency of UI,
  `wgpu = "31.0.1"`).
- Actual behaviour: versions match at audit time (`31.0.1`). A future
  `wgpu` bump must bump `naga` together or `shaders.wgsl` validation can test
  the wrong frontend.
- Expected: documented invariant; no code change needed.
- Severity: Info.
- Correction: keep the AGENTS.md rule; mention in dependency doc section.
- Verification: `cargo tree -p blackbird-ui -e normal,dev | grep naga`
  shows one version.

### DA-5 — No dependency vulnerability scanning in CI
- File / location: `.github/workflows/ci.yml`.
- Actual behaviour: CI builds with `--locked` and caches; there is no
  `cargo deny`/`cargo audit` step and no policy config for advisories or
  licences.
- Expected: at minimum a documented manual audit process; adding an online
  advisory database tool would need network access and a new dependency.
- Severity: Low (supply-chain assurance).
- Correction (Phase 9 / docs): document the pinned-version policy, licence
  compliance (MIT OR Apache-2.0) and manual check procedure in
  `docs/SECURITY_AUDIT.md`; do not add a network-dependent CI gate in this
  offline workspace.
- Verification: doc records the exact pinned versions and the do-not-take
  list enforcement (grep of `Cargo.lock`).

## 6. Summary

- Dependency direction matches the documented DAG; no do-not-take crate
  present; no `todo!()`/`unimplemented!()`.
- One low-severity coupling (DA-1) recorded; one assurance gap (DA-5)
  addressed by documentation in Phase 9.
