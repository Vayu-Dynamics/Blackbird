# Blackbird CAD/CAE Programme — Verification and Status Matrix

Date: 2026-12-24. Branch `main`, base `44c835c` with uncommitted additive work.
No commit, push or publish has been performed (rule 15).

## Labels used

`design-only` < `prototype` < `implemented` < `compiled` <
`automated-test-passed` < `independently-verified` < `release-ready`.

No item below claims SolidWorks/CATIA/ANSYS parity. External tools
(`freecadcmd`, `gmsh`, `ccx`) are absent on this host, so real-tool
integration paths are compiled and unit-tested behind explicit tool-gated
skips, never marked independently verified.

## Milestone status

| Milestone | Implementation | Measured checks on this host | Status |
|---|---|---|---|
| M0 Audits/ADR | docs/cad baseline audits, ADR-0001 backend-neutral kernel + external FreeCAD worker | documents written | implemented |
| M1 Geometry kernel | `blackbird-cad::kernel/*` protocol, mock + external FreeCAD worker, cache | 35 kernel tests passed; FreeCAD smoke skipped (tool absent) | automated-test-passed (mock); external backend compiled, not run |
| M2 Document/feature graph/sketcher | `document.rs`, `sketch_advanced.rs`, feature graph, persistent naming, undo/redo, sketch constraints | `blackbird-cad` full suite 195 lib + 8 integration passed; clippy `-D warnings` clean | automated-test-passed |
| M3 Assemblies/mates | `assembly_document.rs`: hierarchy, rigid transforms, 14 mate kinds, dense Gauss-Newton/min-norm solver, DOF/rank/over-constraint, AABB interference, BOM, display explode | 10 assembly tests passed inside full cad suite | automated-test-passed |
| M4 CAD→mesh pipeline | `mesh_pipeline.rs`: element support matrix, refuses Tet10/Hex20/Wedge6/Pyramid5; policy validation; `bb-mesh-identity/1` face/node tags round-trip; quality report formulas; Gmsh plan + actionable missing-tool error; entity resolution reports unattached by name | 8 mesh_pipeline tests passed; full cad suite + clippy clean | automated-test-passed (policy/identity/quality); real Gmsh execution not run (absent) |
| M5 CAE expansion | `blackbird-structures`: `failure.rs` (von Mises yield, max principal, Mohr-Coulomb, composite wrapper with allowable provenance), `dof_estimator.rs` (named memory/DOF refusal), `postprocess.rs` (real/scale/auto deformation, elemental vs nodal-averaged transparency, node/element probes, display bands separate from acceptance) | 140 lib + 4 integration tests passed; clippy `-D warnings` clean; existing 28-gate baseline unaffected | automated-test-passed |
| M6 Material schema extension | `material_v2.rs`: separate `bb-material-ext/1` packet with per-property provenance, temperature tables interpolating only in range and refusing extrapolation, engineering→true/plastic conversion with pre-yield refusal; existing `0.1.0` loader unchanged | tests included in structures suite (run below) | automated-test-passed (additive schema); Workbench UI panel not yet wired to egui |
| M7 Exchange/persistence | `blackbird-cad::exchange`: exact-vs-tessellated format matrix, preserved/dropped metadata report, explicit-units refusal, atomic write with `.bak` recovery, corrupt file refusal (primary corrupt refused; explicit backup recovery reported; both corrupt is unrecoverable) | tests included in cad suite (run below) | automated-test-passed (report/persistence layer); STEP AP242 exact import/export remains external-kernel gated and not run |
| M8 UI workspaces | `blackbird-ui::cad_workspace`: seven workspace descriptors (Part Design, Surface Design, Assembly, Materials, Simulation Setup, Structural Results, Mesh Inspection), status labels, serializable state round-trip, validation; no solver logic in UI | module tests run below; egui panel wiring and screenshot probes not performed | implemented (headless model); UI panels partially wired |
| M9 Verification/release | this status matrix + measured suite results + honest limitations | final commands recorded below | automated-test-passed for implemented modules; release-ready NOT claimed |

## Known limitations and open items (honest)

- **External tools absent**: `freecadcmd`, `gmsh`, and `ccx` were not on PATH.
  External FreeCAD kernel execution, Gmsh STEP→MSH execution, real STEP
  AP242/AP214 exact round-trip, and CalculiX independent verification are
  **compiled/planned but not run-proven** on this host. Missing tools return
  actionable errors; tests gate on presence.
- **Surface design** stays `design-only` and refuses by name; no silent mesh
  approximation.
- **Higher-order elements** (`Tet10`, `Hex20`, `Wedge6`, `Pyramid5`) are
  refused by name because no structural formulation exists in the workspace.
- **Local mesh refinements / curvature fields** in the STEP→MSH one-command
  slice are refused by name rather than dropped.
- **Material Workbench** backend data model exists (`material_v2.rs`), but a
  dedicated egui Workbench panel is not fully wired; Materials status is
  `implemented` for the schema/provenance layer.
- **M8 UI panels**: workspace state/descriptors are implemented and tested
  headlessly; dedicated rendered workspace panels and UI probes were not
  verified in this pass. No pixel oracle is claimed.
- **M9 benchmarks**: full 13-benchmark suite, large-model timings, peak memory
  measurements, security fuzzing sweep, and CI verification were not completed
  in this pass; fields not measured are left unclaimed.
- Existing caveats from the main project remain: S2/S3/S4 accuracy gates RED,
  no TLS on MCP/HTTP, no RustSec scan, no coverage-guided fuzzing, pre-existing
  `cargo fmt` debt, and several ignored long tests.
- Rule 15: nothing has been committed, pushed or published.

## How to re-run the measured checks

```powershell
# Windows wrapper used on the Dell host
$ct = 'C:\Users\DELL\AppData\Local\Temp\opencode\ct-e.cmd'
& $ct test -p blackbird-cad --offline --locked -j 2
& $ct clippy -p blackbird-cad --all-targets --offline --locked -j 2 -- -D warnings
& $ct test -p blackbird-structures --offline --locked -j 2
& $ct clippy -p blackbird-structures --all-targets --offline --locked -j 2 -- -D warnings
& $ct test -p blackbird-ui --lib --offline --locked -j 2 cad_workspace::
```

## Milestone 4/5/6/7 API entry points

- `blackbird_cad::mesh_pipeline::{element_support_matrix, MeshPolicy, plan_gmsh_step_mesh, run_gmsh_plan, MeshIdentity, assess_mesh_quality, resolve_entity_map}`
- `blackbird_structures::{assess_failure, FailurePolicy, FailureCriterion, isotropic_allowables, estimate_structural_dofs, build_postprocess_view, probe_node, probe_element, apply_deformation_scale}`
- `blackbird_structures::material_v2::{MaterialExtension, TemperatureTable, engineering_to_true_plastic}`
- `blackbird_cad::exchange::{format_support_matrix, plan_exchange, atomic_write_bytes, load_json_with_recovery, save_json_atomic}`
- `blackbird_ui::cad_workspace::{WorkspaceId, workspace_descriptors, WorkspaceState}`

## Exact-workflow phase (2026-12-24)

Measured on this host with Python 3.11 + `cadquery-ocp 7.9.3.1` + `gmsh 5.0.0`
(child processes only; `freecadcmd` and `ccx` absent).

| Item | Status | Evidence |
|---|---|---|
| Exact kernel protocol + OCCT worker | run-proven | `kernel_integration` 4/4 passed: extrude volume/6 faces, pocket+fillet, persistent-name loss, cancellation |
| Exact document recompute + rollback | run-proven | `exact_workflow` rollback test passed; invalid feature leaves document unchanged |
| Boolean union/cut/intersect | run-proven | `exact_workflow::boolean_operations_run_through_the_exact_kernel` passed with analytic volume checks |
| Gmsh STEP -> Tet4 volume mesh | run-proven | 1301 Tet4 at 4 mm, 2880 at 2.5 mm; mesh validation passed |
| CAD face -> mesh node-set map | run-proven | 7/7 faces bound on plate-with-hole model; workflow refuses unresolved names |
| Material -> solver | run-proven | Al 7075-T6 and Steel 4130 runs; displacement ratio matched E ratio within 5 % |
| Linear static + equilibrium + FoS | run-proven | max U 6.429531e-6 m, max VM 3.585368e6 Pa, FoS 140.292; equilibrium gate passed |
| Save/reload engineering config | run-proven | document hash equal; material, mesh, BCs, analysis record preserved |
| Existing analytical gates | automated-test-passed | `verify::phase0_and_phase1_gates_pass` passed (7.89 s) |
| Independent CalculiX comparison | not run | `ccx` absent; no claim |
| Interactive sketcher / GUI workspaces / live result contours | incomplete | not wired or visually verified in this phase |
| Mesh convergence workflow | incomplete | only two-level element-count/result comparison measured, no plot or convergence claim |

Suite result after the change: `cargo test --package blackbird-cad --package
blackbird-structures --offline --locked` exited 0 with 0 failed and 0 ignored
(199 cad lib, 145 structures lib, all integration tests including 4 exact
workflow tests). `check --workspace --all-targets` exited 0; clippy workspace
run exited 0 with the style warning fixed afterwards and rechecked.

See `IMPLEMENTATION_REPORT.md`, `VALIDATION_REPORT.md` and
`KNOWN_LIMITATIONS.md` for the full evidence and remaining gaps.
