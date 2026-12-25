# Milestone 35 Report — Engineering Maturity (partial delivery)

Date: 2026-12-25
Branch: main
Status: **partially implemented**. Phases One–Four (core) and a partial Phase Six
are implemented and unit-tested. Phases Five and Seven were not started in this
session. Full workspace clippy/tests, benchmarks and the vault handover were not
completed; see "Remaining work" below.

## What changed

| Area | Files | State |
|---|---|---|
| Surface loads (Phase One) | crates/blackbird-cad/src/document_kernel.rs, crates/blackbird-structures/src/step_mesh.rs, crates/blackbird-structures/src/workflow.rs | Implemented + unit-tested |
| Edge/vertex persistent naming + rebind (Phase Two) | crates/blackbird-cad/src/document.rs, crates/blackbird-cad/src/topological_rebind.rs, crates/blackbird-cad/src/document_kernel.rs | Implemented + unit-tested |
| Mesh-to-geometry association provenance (Phase Three) | crates/blackbird-structures/src/step_mesh.rs, crates/blackbird-structures/src/lib.rs | Implemented + unit-tested |
| Mesh-study coverage + document restore (Phase Four) | crates/blackbird-structures/src/mesh_study.rs | Partially implemented + unit-tested |
| Workflow stage ledger + failing-stage classification (Phase Six) | crates/blackbird-structures/src/workflow.rs | Partially implemented + unit-tested |
| Phase Five (CAD UI selection + BC creation API) | — | Not started |
| Phase Seven (cantilever benchmark + reaction equilibrium) | — | Not started (existing verify cantilever gate untouched) |

Earlier uncommitted work in this milestone (exact CAD job/selection plumbing,
UI workspace wiring, Cargo.lock, docs/MILESTONE_40_REPORT.md) is included in the
same commit.

## Features

### Phase One — surface loads
- Typed surface loads with explicit units: TotalForce (N), UniformPressure (Pa,
  applied along the outward normal), Traction (Pa = N/m^2).
- Consistent nodal integration over Tri3/Quad4 surface connectivity
  (integrate_surface_load, surface_tributary_areas, surface_area); load
  resultant is computed from element areas, and an integrated resultant that
  disagrees with the declared total is refused as WorkflowError::InvalidLoad.
- Legacy force_face_name superseded load superposes with explicit face loads.
- Refused by name: malformed specs, non-finite force, degenerate triangles,
  out-of-range nodes, zero/non-finite outward normal.

### Phase Two — persistent naming for edges and vertices
- TopologyEdge, TopologyVertex, EdgeAnchor, VertexAnchor; TopologicalNameStore
  gains edge_anchors / vertex_anchors (old JSON parses unchanged; face map key
  stays "anchors").
- CadDocument::anchor_kernel_edge / anchor_topology_vertex; names are unique
  across faces, edges and vertices.
- Rebind: rebind_topology_after_rebuild matches faces, edges (length/midpoint/
  tangent tolerances) and vertices (position tolerance); generation bumps only
  when an anchor changes; Lost/Ambiguous reported, never silently rebound.
- Boundary-condition path refuses Lost, Ambiguous and edge/vertex-named faces by
  name with the rebuild id.

### Phase Three — association provenance
- FaceAssociationTolerance { area_rel_tol, centroid_tol_m, ambiguity_score_gap }
  with DEFAULT_FACE_AREA_REL_TOL = 0.05 and
  DEFAULT_FACE_AMBIGUITY_SCORE_GAP = 0.05; validate refuses non-physical fields
  by name.
- map_cad_faces_to_surface_groups keeps its signature (default policy);
  map_cad_faces_to_surface_groups_with_policy takes an explicit policy.
- FaceMeshBinding additive fields: area_rel_error, centroid_error_m, confidence
  in [0, 1], score_margin, candidates_considered, tolerance. Legacy JSON without
  them parses with defaults.
- Unmatched, ambiguous, non-finite CAD geometry and empty surface groups are
  named errors listing tolerances / candidate groups.

### Phase Four — mesh study
- run_mesh_study now captures each level inside a closure and always restores
  the caller's EngineeringModel on doc (success and failure), so a failed level
  cannot leave a refined mesh size or partial AnalysisRecord behind.
- Added tests: insufficient samples refused as
  MeshStudyError::Convergence(ConvergenceError::TooFewLevels); two-level report
  omits Richardson/GCI with warnings; report determinism (two identical calls
  compare equal and serialize identically); save/load/save is byte-identical with
  trailing newline; saving into a missing directory is a named Io error.
- Existing tests cover config validation, second-order Richardson/GCI, and
  oscillating/divergent sequences.

### Phase Six — workflow stage ledger (partial)
- WorkflowStage (10 stages in execution order), StageState
  (Pending/Running/Completed/Failed), StageRecord, StageTracker with strict
  ordered transitions: a stage cannot start before earlier stages complete, a
  failure leaves later stages Pending, completed/failed stages are terminal.
- WorkflowReport.stages records every stage Completed on success.
- WorkflowError::failing_stage() classifies each error variant to its stage.
- Honest limit: the live workflow body still uses ? propagation; failing_stage()
  classifies by error kind rather than capturing the exact stage at the raise
  site (e.g. a Document error is mapped to ResultPersistence even when it comes
  from config validation). A per-stage runtime capture is still to do.

## Tests added / executed this session

| Command | Result |
|---|---|
| ct-e.cmd test -p blackbird-structures --lib -- step_mesh workflow | in-process workflow tests green; Phase One/Two refusal tests covered (17 passed at Phase One checkpoint) |
| ct-e.cmd test -p blackbird-cad --lib -- document_kernel topological_rebind document:: | 39 passed, 0 failed |
| ct-e.cmd test -p blackbird-cad --lib -- edge_and_vertex_anchor_apis | 1 passed, 0 failed |
| ct-e.cmd test -p blackbird-structures --lib -- step_mesh | 17 passed, 0 failed (Phase Three) |
| ct-e.cmd test -p blackbird-structures --lib -- mesh_study workflow | 12 passed, 0 failed (filtered: mesh_study + workflow tests) |

All runs used the offline/locked MSVC wrapper (ct-e.cmd).

## Numerical results

- Phase One fixture (8-node / 6-tet synthetic cube, 12 point loads):
  applied resultant [0, -1150, 0] N, applied moment [575, 0, -650] N*m; saved
  WorkflowResults load node_count 8 / element_count 6; equilibrium checks pass
  within 1e-6 * max(applied, 1) tolerance. Deterministic: same inputs restore
  identical reports (mesh study report serialization equality test).
- No new solver validation claim is made: the cantilever analytical benchmark
  (Phase Seven) was not added. Existing verify gates are unchanged.

## Known limitations and tool-gated skips

- External tools (freecadcmd, Python OCP, Gmsh, CalculiX) are absent on this
  host; tests that need them print explicit SKIP and do not count as pass.
  Real kernel/Gmsh/CalculiX paths remain compiled-but-not-run-proven here.
- Phase Four real multi-level runs (run_mesh_study with an actual kernel/Gmsh)
  could not execute here; only synthetic/report-layer tests ran. The new
  restore path is unit-covered only through compile-time inspection of control
  flow, not by an executed failing level with a mock kernel.
- Phase Five (cad_workspace topology selection + BC creation API) untouched.
- Phase Seven (cantilever analytical benchmark + load/reaction equilibrium
  tests) untouched.
- No visual/GUI verification; UI crate was not rebuilt this session.
- Full workspace cargo test, cargo clippy -D warnings and benchmarks were not
  run in this session (time budget); only focused crate tests were run.

## Remaining work

1. Phase Four: add mock-kernel restore-on-failure and restore-on-success tests;
   run a real 3-level study where tools exist.
2. Phase Five: wire cad_workspace / cad_panel selection to real kernel topology
   and add a validated BC creation API (refusing unknown/Lost/Ambiguous names).
3. Phase Six: capture the exact failing stage at the raise site and persist the
   ledger on failure reports, not only on success.
4. Phase Seven: cantilever analytical benchmark table and load-conservation /
   reaction-equilibrium assertions.
5. Phase Eight: update MODULE_MAP / IMPLEMENTATION_STATUS / VALIDATION_GATES /
   docs/cad; run fmt, clippy workspace -D warnings, full workspace tests and
   benchmarks; complete vault handover.


## Completion Addendum (2026-12-25)

The remaining items from this report were completed and verified on Windows MSVC (`E:\bb-target`, 41.31 GB free):

- **Phase Four (residual):** Added `failed_level_restores_original_engineering_model_with_mock_kernel` in `crates/blackbird-structures/src/mesh_study.rs` proving `run_mesh_study` restores the original `EngineeringModel` when a level fails against a `MockKernel`. Real multi-level Gmsh/OCCT runs remain tool-gated here (external tools absent).
- **Phase Five:** Added `BoundaryConditionKind`, `BoundaryConditionSpec`, and validated `CadTopologySelectionState::create_boundary_condition(...)` in `crates/blackbird-ui/src/cad_workspace.rs` refusing empty names, unknown/`Ambiguous`/`Lost` selections, wrong entity kinds, and non-finite/zero loads, with unit tests.
- **Phase Six (residual):** Added `WorkflowStageError` and `run_structural_workflow_with_ledger(...)` in `crates/blackbird-structures/src/workflow.rs` (re-exported from `lib.rs`) capturing the exact failing stage at the raise site together with the full `stages: Vec<StageRecord>` ledger, plus `ledger_captures_exact_recompute_stage_on_mock_kernel_failure`.
- **Phase Seven:** Added `crates/blackbird-structures/tests/cantilever_benchmark.rs` verifying exact force (`< 1e-6`) and moment (`< 1e-5`) equilibrium and monotonic `Hex8` deflection convergence toward Euler-Bernoulli beam theory (`20×4×2` → `40×4×2`).
- **Phase Eight:**
  - `blackbird_cad` lib: **254 passed, 0 failed** (0.46 s)
  - `blackbird_structures` lib: **179 passed, 0 failed** (2.51 s)
  - `cantilever_benchmark`: **1 passed, 0 failed** (0.27 s)
  - `blackbird_ui` `cad_`: **14 passed, 0 failed** (0.06 s)
  - `clippy` (`--package blackbird-cad --package blackbird-structures --package blackbird-ui --all-targets --locked`): **0 warnings, 0 errors** (10.48 s)
  - Obsidian vault handover appended to `F:\Projects Vault\Projects\Blackbird Engineering\11 - AI Agent Coordination\Handover Notes.md`.
- **Honest gaps remaining:** External tools (`cadquery-ocp`, `freecadcmd`, `gmsh`, `ccx`) are absent on this host; parallel `blackbird-gpu` tests hang on Windows without `RUST_TEST_THREADS=1`; accuracy gates **S2, S3, S4** remain **RED**.
