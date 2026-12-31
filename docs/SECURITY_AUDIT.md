# Security Audit

Date: 2026-12-24
Scope: the Blackbird workspace at `c8e8710` / `b1e49cc` (21 crates, CLI, GUI,
daemon, MCP server, remote worker, scripting sandbox, extension host,
packaging, CI).

This is a code-review audit of the implemented controls and their tests. It
is **not** a penetration test, a third-party audit, or a vulnerability
discovery campaign; no fuzzing beyond the unit/refusal gates listed below was
run, and no CVE database scan is configured in CI.

## 1. Assets and trust boundaries

| Asset | Boundary | Notes |
|---|---|---|
| Local files (scenes, projects, meshes, scripts, journals, job stores) | CLI/daemon/MCP/UI arguments | Path scoping, `deny_unknown_fields`, size caps |
| Processes on the host | Extension host backends, external Gmsh/FreeCAD | Separate processes; native mods are in-process |
| Network listeners | MCP HTTP (`blackbird-mcp --listen`), daemon REST, remote worker | Loopback by default; bearer token required off-loopback (MCP) / on every non-health route (worker) |
| Script execution | Rune scripts, Rune mods, WASM mods | Sandbox + instruction/memory/time budgets + path scoping |
| Baked credentials / data | ERA5 credential check, weather data | No secrets in repo; frozen data files |
| CI supply chain | GitHub Actions, crates.io dependencies | Pinned workspace versions, banned-crate policy guard |

## 2. Controls in place (with code and gates)

### 2.1 Input validation and fail-loudly

- `CaseScene` and nested structs use `deny_unknown_fields`; unknown fields
  are refused by name. A future `schema_version` is refused; only `0.0.1`
  migrates explicitly up to `0.1.0`.
- `blackbird-core::preflight` returns named blockers before any solve
  (`missing_airfoil`, `bad_reynolds`, `bad_mach`, `bad_ncrit`, `bad_alpha`,
  `bad_terrain`, `bad_wind`, selection/assignment errors, grid/iteration
  budgets, rigid limits, `bad_aircraft_*`). `run_scene` refuses the first
  blocker as `SceneRunError::Preflight`.
- Mesh intake (`blackbird-cad`) validates finite coordinates, degenerate
  triangles, manifold/watertight edges, positive volume, and index bounds for
  STL/PLY/OBJ/3MF/GLB/glTF/STEP; `write_stl` refuses an invalid mesh. Units
  must be stated explicitly on the CLI; they are never guessed.
- Non-finite inputs are refused by name across solvers, the ext host answer
  parser (`parse_solver_answer` refuses `null` in coefficient slots), and
  script return values.

### 2.2 Resource limits

- VRAM governor: `blackbird-core::governor::VramBudget` enforces a 5,000 MB
  hard ceiling before allocation, with named shortfall and suggested grid.
- Per-solver caps: RANS iterations, LBM steps/grid, polar points (10,001),
  SIMP DOFs, script instructions/memory/wall-clock, script log size, scene
  and terrain sample budgets, aircraft tessellation/panel budgets, daemon
  queue limits (64 MiB store / 100,000 records / payload budgets), MCP HTTP
  header (1 MiB) and body (16 MiB) limits, process-mod line limit (16 MiB)
  and call timeout, `MAX_ADVANCE_SUBSTEPS` and rigid work budgets.
- Ext host: per-extension VRAM default 256 MiB under the sealed governor
  ceiling; kernel buffer set is checked (`12n + 16` bytes) before any adapter
  or allocation (`GpuError::KernelBudgetExceeded`).

### 2.3 Scripting sandbox (`blackbird-script` + Rune mods)

- Rune sandbox blocks `std::fs`, `std::process`, `std::net`, env vars, FFI,
  and raw GPU/WGSL at admission; source capped at 1 MiB; budgets enforced.
- Path scoping rejects absolute paths and `..` escapes for scripts/scenes.
- Rune mods are admitted through the same sandbox and budgets as
  `script check`.

### 2.4 Extension host (`blackbird-ext-host`)

- Manifest validation: one id rule (`id_chars_error`: ASCII alnum, `.`, `_`,
  `-`, no whitespace/path separators/empty segments), one relative-path rule
  (`validate_relative_path`: no absolute, no drive prefix, no `..`, no empty
  segment), `MAX_MANIFEST_BYTES = 1 MiB`.
- Text decoding: `decode_text` refuses non-UTF-8 and NUL bytes by name
  (catches UTF-16 without BOM) rather than guessing an encoding.
- Capability policy: `delete` mode is refused before schema parsing; sealed
  core invariants (`is_sealed_target`) are refused at discovery, never
  listed, recorded in `registry.rejected()`.
- Deterministic resolution `(priority DESC, id ASC)` with
  `ExtError::AmbiguousOverride` on equal-priority clash; wrap chain depth
  capped (`MAX_WRAP_DEPTH`).
- Backend isolation: WASM (`wasmi` default; optional `wasmtime-jit`) exposes
  only four `wasi_snapshot_preview1` shims (`environ_get`, `environ_sizes_get`,
  `fd_write`, `proc_exit`) and refuses any other import; no filesystem or
  environment access. Process backend speaks line-delimited JSON with a
  20 ms cancel poll and kills the child on cancel/timeout/unload/`Drop`.
  Native `.dll` runs in-process from a per-generation shadow copy.
- Lifecycle: `active_calls` ref-count per extension; `unload`/`reload`
  refuse with `ExtHostError::Busy { id, active }` while a call is in flight,
  so a mod cannot be torn down mid-answer; the counter is released on both
  success and error.
- Provenance: any override/wrap sets the `MODDED_MARKER` in
  `gate_note.gates_skipped` and records `extensions_applied` with
  `manifest_sha256`; an unmodded process is byte-identical.
- Tests: `mods_gates` 38 tests incl. the P3 fuzz gates
  (`fuzzed_extension_and_capability_ids_are_refused_by_name`,
  `duplicate_capability_ids_are_refused_naming_the_address_and_owner`,
  `manifest_and_kernel_paths_refuse_traversal_and_absolute_forms`,
  `unknown_fields_oversized_manifests_and_sealed_wraps_are_refused`,
  `every_spelling_of_delete_mode_is_refused_by_name`,
  `a_wrap_chain_past_the_depth_limit_is_refused_by_name`,
  `a_pack_with_null_in_each_answer_slot_is_refused_by_field_name`), plus
  registry tests for the in-flight guard and memory accounting.

### 2.5 Network services

- MCP HTTP (`blackbird-mcp/src/http.rs`): default bind `127.0.0.1:7850`
  loopback without a token; a non-loopback bind requires `--token-env VAR`
  (validated at startup, but token read from the environment — never a
  literal argument, never logged). Every route except `GET /health` requires
  `Authorization: Bearer <token>`, compared byte-for-byte in constant time
  with `blackbird_remote::tokens_equal`; unknown routes are also behind the
  token. Bounded headers/body with named 400/413/431/invalid_utf8 refusals;
  `GET /mcp` is 405; plain JSON-RPC request/response, no SSE/session id.
  Tests: `http::tests` (token guarding, parity, framing refusals,
  `read_token_env`, `validate_bind`).
- Remote worker (`blackbird-remote/src/worker.rs`): `GET /health` open;
  every other route bearer-authenticated with 401 named errors; token from
  env (`--token-env`); one job at a time through preflight +
  `run_scene_with_extensions_events` + `CancelToken`; bundle paths are
  forward-slash relative only, per-file sha256, 64 MiB default bundle cap.
  Client recomputes `results_hash` and verifies artifact sha256, quarantines
  on mismatch.
- Daemon (`blackbird-daemon`): stdio JSON-RPC by default or REST with
  `--listen`; job store semantic validation and budget checks refuse a
  corrupt/tampered `jobs.json` by name; completed results re-hash to the
  receipt `results_hash`.
- MCP argument contract: a present argument of the wrong type/value errors
  naming the key; it never falls back silently to a default.
- No TLS is implemented (stated in `AGENTS.md` / `docs/remote-worker.md`);
  off-machine exposure needs a TLS terminator or a trusted network.

### 2.6 Persistence and files

- `Project::save` writes to a sibling temp file, `sync_all`s, copies the old
  file to `.bak`, and renames over the target; a failed save leaves the
  previous file intact. Strict load refuses corrupt JSON; recovery from
  `.bak` is explicit (`recovered_from_backup`) and logged by the UI.
- Weather data is frozen to `data/weather_<hash12>.json` with SHA-256
  provenance; live API calls are not allowed during solves. ERA5 credential
  check fails clearly, no silent fallback.
- Packaging scripts hash binaries (SHA-256 in `VERSION.json`), write UTF-8
  without BOM, and stage only known files.
- `.gitignore` excludes `*.validation.json` and build outputs; no secrets or
  keys are committed.

### 2.7 Dependencies and CI

- Root `[workspace.dependencies]` pins shared crate versions; `--locked` is
  used in builds and CI.
- CI `summary` job enforces the project's banned do-not-take crate list and
  refuses `todo!`/`unimplemented!` in the workspace.
- GPL/LGPL tools (Gmsh, FreeCAD, SU2, XFOIL, AVL) are external subprocesses
  or validators only, never linked or vendored.

## 3. Residual risks and open items

| # | Risk | Severity | Status / mitigation |
|---|---|---|---|
| SR-1 | No TLS on MCP HTTP / remote worker / daemon REST | Medium if exposed off-host | Documented; bind loopback by default; token required off-loopback; use a TLS terminator |
| SR-2 | Native `.dll`/`.so` mods run in-process with user privileges; no OS sandbox | Medium (trusted mods assumed) | Mods are opt-in local artifacts; shadow copy; in-flight guard; cannot be unloaded mid-call; no sandbox claimed |
| SR-3 | Process mod backend is less isolated than WASM/Rune; JSON-lines only; bounded by timeout/line cap | Low–Medium | Documented in `Mods.md`; child killed on cancel/timeout/unload/drop |
| SR-4 | External Gmsh/FreeCAD/FreeCADCmd/CalculiX/SU2/OCP subprocesses run with user privileges on user-supplied files | Low | External tools are user-chosen, not linked; failures are named (`step_error`); `scripts/run_s2_su2_oracle.py` and `scripts/run_s4_cloud.sh` invoke SU2 / the LBM cloud test as separate processes only and refuse cleanly when the tool/hardware is absent |
| SR-5 | No automated RustSec/advisory scan in CI; dependency review is manual + pinned versions + banned-crate guard | Medium | Open item; `cargo audit`/`cargo-deny` not wired |
| SR-6 | No coverage-guided fuzzing; refusal tests are hand-written unit gates | Low–Medium | Open item; P3 fixtures cover id/path/manifest/answer-null cases |
| SR-7 | GUI has no pixel-level oracle; screenshots depend on adapter | Low (availability, not security) | Headless smoke via `--version`/`--help`; probes assert state transitions |
| SR-8 | `wasmtime-jit` optional engine not default; `wasmi` default path tested | Low | CI has the `wasmtime-jit` step on gated schedule/manual runs |
| SR-9 | Constant-time comparison assumes a well-behaved allocator/CPU; not verified side-channel resistance | Low | `tokens_equal` used; local tool threat model |
| SR-10 | Windows ACL issue on the repo `.git` (agent workaround used temp index) is a host/workspace issue, not a product control | Informational | Not shipped |

## 3.1 External oracle scripts added after this audit (2027-01-01)

- `scripts/run_s2_su2_oracle.py` (added in `92852d8`): an external SU2 subprocess
  oracle harness for Gate S2 (Ladson TM-4074 NACA 0012). SU2 is GPL-licensed
  and is only spawned as a separate `SU2_CFD` process; the script refuses to
  run (named error) when SU2 is not on `PATH`. It was **not executed** on the
  Dell host (SU2 absent), so it provides no measured result and S2 remains RED.
- `scripts/run_s4_cloud.sh` (added in `92852d8`): a Linux cloud runner invoking
  the existing ignored `cylinder_drag_grid_study` test in a release build on a
  Vulkan GPU host; **not executed** here (no cloud GPU), so S4 remains RED.
- CalculiX (`ccx` 2.24) and the OCP/Gmsh Python bridge are external processes
  used by the `#[ignore]`d Tet10 convergence tests; they are user-installed
  tools on PATH, never linked.

## 4. Verdict

The implemented controls are substantial and tested at the unit/integration
level (extension-host refusal and fuzz gates, HTTP auth/framing tests, path
scoping, budgets, atomic persistence, constant-time token compare, sealed
targets). No critical finding was identified in this review. The main gaps
are operational/documentation-level: no TLS (by design, documented), no
automated advisory scan (SR-5), and no fuzzing beyond hand-written gates
(SR-6). This audit does not certify absence of vulnerabilities.
