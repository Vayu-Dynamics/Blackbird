# Verification and Validation Status (CAD/CAE programme)

Date: 2026-12-24/25. Base commit `44c835c`; work uncommitted. This document
summarises how each programme module is verified today and what is explicitly
not verified. Detailed measured test counts are in `VERIFICATION_STATUS.md`.

## Status legend

`design-only` < `prototype` < `implemented` < `compiled` <
`automated-test-passed` < `independently-verified` < `release-ready`.

No item below is claimed beyond `automated-test-passed` unless stated.

## What is verified by automated tests

| Area | Module | Evidence | Label |
|---|---|---|---|
| Kernel protocol, mock, cache, external plan | `cad/kernel/*` | 35 mock/protocol tests; tool-gated FreeCAD smoke skips when absent | `automated-test-passed` (mock) |
| Parametric document / feature tree / topology names | `cad/document.rs` | unit tests: round-trip/hash, schema/field refusal, closed primitives exact volume/bounds, suppress/rollback, undo/redo, design-only refusal, dependency cycle, parameter edit recompute, transform | `automated-test-passed` |
| Advanced sketch constraints/profile | `cad/sketch_advanced.rs` | solver convergence, rank/free DOF/over-constraint, constraint kinds, profile loop/hole validation | `automated-test-passed` |
| Assembly mates / DOF / AABB / BOM / explode | `cad/assembly_document.rs` | 10 tests | `automated-test-passed` |
| Mesh policy / elements / identity / quality / Gmsh plan | `cad/mesh_pipeline.rs` | 8 tests incl. unsupported-element and refinement refusal | `automated-test-passed` (no real Gmsh run) |
| Exchange matrix / atomic save / recovery | `cad/exchange.rs` | 2 tests | `automated-test-passed` |
| Failure assessment / safety factors | `structures/failure.rs` | unit tests: criteria, missing strength refusal, provenance, display-vs-acceptance, composite refusal | `automated-test-passed` |
| Post-processing | `structures/postprocess.rs` | unit tests: deformation scale, averaging transparency (`None` for unconnected nodes), probes, bands | `automated-test-passed` |
| DOF / memory estimator | `structures/dof_estimator.rs` | unit tests incl. over-budget refusal | `automated-test-passed` |
| Material extension packet | `structures/material_v2.rs` | 3 tests: schema, provenance, in-range interpolation/extrapolation refusal, engineering->true/plastic pre-yield refusal | `automated-test-passed` |
| Workspace descriptors/state | `ui/cad_workspace.rs` | 2 tests; `blackbird-ui` compiles and existing lib tests pass | `automated-test-passed` (headless) |
| Existing structures gates | `structures/verify.rs` | pre-existing 28-gate suite unchanged | `automated-test-passed` |

Measured on this host (Windows MSVC via `ct-e.cmd`):
- `blackbird-cad`: 197 lib passed, 8 integration passed, clippy clean.
- `blackbird-structures`: 143 lib passed, 4 integration passed, clippy clean.
- `blackbird-ui --lib`: 210 passed; `cargo check --bin blackbird-ui` passes;
  lib clippy clean.

Re-run with:
```powershell
$ct = 'C:\Users\DELL\AppData\Local\Temp\opencode\ct-e.cmd'
& $ct test -p blackbird-cad --offline --locked -j 2
& $ct clippy -p blackbird-cad --all-targets --offline --locked -j 2 -- -D warnings
& $ct test -p blackbird-structures --offline --locked -j 2
& $ct clippy -p blackbird-structures --all-targets --offline --locked -j 2 -- -D warnings
& $ct test -p blackbird-ui --lib --offline --locked -j 2
```

## What is NOT independently verified

- Real external FreeCAD (`freecadcmd`) exact-geometry operations, Gmsh volume
  meshing from the new policy planner, and CalculiX comparison: tools absent on
  this host; no independent result exists.
- Exact B-rep booleans/fillets/shells, B-rep interference and exact mass
  properties: not produced; only the kernel seam (mock/plan) exists.
- GUI CAD/CAE workspace rendering, visual appearance, pixel comparisons: not
  built/verified; no windowing/GPU verification attempted for this layer.
- Full M9 benchmark suite, large-model timing/memory, security fuzzing, and a
  full `verify`/CI rerun: not executed in this pass.
- The broader material catalogue: not populated (no traceable source data).

## Honesty rules applied

- A gate is only "passed" when a test ran and reported success; skipped
  external-tool checks are named as skipped, never green.
- A failed feature/mesh/design-only operation is refused by name, never
  silently substituted or downgraded.
- Display bands are not acceptance criteria; safety-factor verdicts require an
  explicit `required_safety_factor`.
- Pre-yield engineering->true conversion, temperature extrapolation, missing
  material strength and missing external tools all error actionably.
