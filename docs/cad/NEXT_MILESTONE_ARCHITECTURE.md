# Next Milestone Architecture — Interactive Parametric CAD + Verified Structural CAE Workbench

- Date: 2026-12-25
- Baseline: `eb793d6` (`main`), plus the M0 fixes listed in
  `NEXT_MILESTONE_DEFECTS.md`
- Scope: the connections between the interactive sketcher, the exact geometry
  kernel, the parametric document, the Gmsh volume-mesh worker and the
  structural CAE pipeline. For each connection: what exists (file, API, types),
  what is missing, the risks, and the tests that pin it.
- Evidence basis: source inspection only. `freecadcmd`, Python OCP
  (`cadquery-ocp`), the `gmsh` Python module and CalculiX (`ccx`) are **not
  installed on this host**; every real-tool path below is `compiled`, not
  run-proven here. Mock-backend and pure-Rust paths are
  `automated-test-passed`.

Milestone order is fixed: M0 (audit + correctness fixes) → M1 (interactive
parametric sketcher that produces exact-kernel wire profiles) → M2 (viewport,
selection, persistent topological naming) → M3+ as listed in §7. Nothing in
M2+ starts until M1 passes its tests and is committed.

---

## 1. Purpose

The workbench needs one chain that is correct end to end:

```text
Sketch geometry + constraints (+ plane)
        │  solver + profile validation
        ▼
Structured closed profile (loops, outer/hole, curves)
        │  sketch -> WireSegment conversion (M1)
        ▼
CadOperation::ExtrudeWire / PocketWireAt  (blackbird-cad::document)
        │  document_kernel::recompute_exact
        ▼
bb-geom/1 request  ──►  external worker (OCCT via Python / FreeCAD)   [external]
        │
        ▼
Exact B-rep/STEP + topology (KernelTopology, faces, areas, centroids)
        │  anchor topological names (persistent face names)
        ▼
STEP on disk  ──►  Gmsh volume mesh worker (`bb-mesh/1`, external)   [external]
        │  Tet4 volume + Tri3 surface groups + node sets
        ▼
Face identity binding → consistent Tri3 nodal loads → linear static solve
        │
        ▼
Recovery (`StructResults`, force + moment sums) → equilibrium checks
        │
        ▼
Failure/safety factor (allowables with provenance) → results.json → UI
```

Every arrow is a contract with a named owner. The sections below map each
arrow to its code.

---

## 2. Connection dependency map (summary)

| ID | Connection | Owner crate / file | State before M1 | Milestone |
|---|---|---|---|---|
| C1 | Sketch geometry + constraint model + LM solver | `blackbird-cad::sketch_advanced` | built, automated-test-passed | M1 extends |
| C2 | Sketch plane attachment (XY/XZ/YZ/custom/face) + local→world transform | — (new in `sketch_advanced`) | missing | M1 |
| C3 | Sketch editor session: tools, selection, undo/redo, snapping, constraint CRUD, diagnostics | — (new `sketch_editor.rs`) | missing | M1 |
| C4 | Profile validation → structured closed profile (loops, holes, defects) | `sketch_advanced::validate_profile` | lines only; no arcs/circles/defect codes | M1 extends |
| C5 | Structured profile → `WireSegment` → `ExtrudeWire`/`PocketWireAt` | `document.rs`, `document_kernel.rs` | wire operations built; no sketch bridge | M1 |
| C6 | Exact kernel dispatch + health/capabilities + cancel/timeout | `kernel/*`, `document_kernel::recompute_exact` | built; mock tested, real tool skipped | M1 uses, M2 extends |
| C7 | Parametric document, feature tree, topological naming, recompute | `document.rs`, `document_kernel.rs`, `feature_tree.rs` | built, automated-test-passed | M2 target |
| C8 | CAD viewport, picking, selection, sketch panel | `blackbird-ui::workbench`, `cad_workspace` | legacy sketch only; no new sketch UI | M1 (sketch panel), M2 (viewport) |
| C9 | STEP → Gmsh volume mesh with cancel/timeout | `blackbird-structures::step_mesh`, `scripts/bb_gmsh_worker.py` | M0 added cancellation/timeout | M4 |
| C10 | Face identity binding + consistent Tri3 nodal load integration | `step_mesh.rs`, `workflow.rs` | M0 fixed equal splitting | M4 |
| C11 | Static solve + recovery + force/moment equilibrium checks | `recover.rs`, `workflow.rs`, `solve.rs`, `assemble.rs` | M0 added moment sums + check | M5 |
| C12 | Failure/safety factor, postprocess, saved results | `failure.rs`, `postprocess.rs`, `workflow.rs`, `bracket_results.rs` | built, automated-test-passed | M5 |
| C13 | Multi-level mesh convergence (GCI) | `convergence.rs` | library + 5 tests only; not wired | M5 |
| C14 | Analytical benchmarks + independent CalculiX comparison | `verify.rs`, `tests/exact_workflow.rs` | analytical gates exist; CalculiX absent | M5/M8 |
| C15 | Materials database + provenance | `material.rs`, `material_v2.rs`, `materials/*.json` | built, automated-test-passed | M6 |
| C16 | UI workbench + results viewer + probes | `blackbird-ui/*`, `tests/exact_workflow.rs` style | partial; no sketch editor panel | M1, M8 |

---

## 3. Connections in detail

### C1 — Sketch geometry, constraints and solver

- Existing implementation / source: `crates/blackbird-cad/src/sketch_advanced.rs`
  (legacy point/7-constraint `sketch.rs` stays unchanged; the UI's old
  `Sketch2d` use in `workbench.rs` is additive-legacy).
- Public API / types:
  - `SketchProfile { points: Vec<AdvPoint>, lines: Vec<LineRef>, circles:
    Vec<SketchCircle>, arcs: Vec<SketchArc>, ellipses: Vec<SketchEllipse>,
    splines: Vec<SketchSpline>, constraints: Vec<AdvancedConstraint> }`;
    `#[serde(deny_unknown_fields)]`.
  - `AdvancedConstraint` (20 kinds: coincident, horizontal, vertical,
    parallel, perpendicular, collinear, tangent_line_circle, concentric,
    equal_radius, equal_length, symmetric, midpoint, point_on_line,
    distance_x, distance_y, distance, radius, diameter, angle, fixed),
    `kind_name()`, `row_count()`.
  - `SketchProfile::validate() -> Result<(), AdvSketchError>`;
    `solve(max_iters, tol) -> Result<AdvSolveReport, AdvSketchError>`;
    `validate_profile() -> Result<ProfileReport, AdvSketchError>`;
    `constraint_kinds()`.
  - `AdvSolveReport { converged, iterations, variables, equations, rank,
    free_dofs, redundant_equations, fully_constrained, over_constrained,
    status }`.
  - `AdvSketchError` names bad ids/values, `DidNotConverge`, `Stalled`,
    `OpenProfile`, `DegenerateLoop`, `BadSpline`, `NegativeRadius`.
- Missing functionality (M1): plane attachment (C2), construction flag on
  entities, stable constraint wrapper (id, referenced geometry, parameters,
  validity, error message), explicit `SolverFailure` status, deterministic
  reports with per-constraint diagnostics, and richer profile validation (C4).
- Risks:
  - `SketchProfile` uses `deny_unknown_fields`; new fields must be
    `#[serde(default)]` so existing JSON and hashes keep loading.
  - Solver non-convergence today is split between an `Err(Stalled)` and an
    `Ok(report{converged=false})`; M1 must give callers one diagnostic path
    while keeping failures loud.
  - Rank-based under/over-constrained classification must not report
    "fully constrained" when a redundant row exists (already checked by
    `redundant > 0`).
- Tests: inline `sketch_advanced.rs` tests cover a fully constrained rectangle,
  under/over-constrained, inconsistent, tolerance refusal, profile loops/holes.
  `blackbird-cad` lib suite must stay green after each M1 change.

### C2 — Sketch plane attachment (M1, new)

- Existing implementation / source: none. Every `SketchProfile` point is a
  2-D `(x, y)` in the sketch's local frame; the exact wire path extrudes along
  +Z from the XY plane.
- Public API / types (to add in `sketch_advanced.rs`):
  - `SketchPlane { kind, origin_m, normal, x_axis, y_axis }` (or equivalent)
    with constructors `xy()`, `xz()`, `yz()`, custom orthonormal pair, and face
    attachment data (persistent face name / kernel face id) that resolves
    through the existing topological-name layer (`document.rs`
    `TopologicalNameStore`), not a raw kernel index.
  - `SketchPlane::local_to_world([f64; 2]) -> [f64; 3]`,
    `world_to_local`, and a validation that the frame is orthonormal
    (unit, orthogonal axes; otherwise named error).
- Missing functionality: all of it, plus serialization with `#[serde(default)]`
  (default = XY at origin) and tests for round-trip and frame validity.
- Risks: a face-bound plane is only as stable as the persistent face name;
  unresolved attachment must refuse by name rather than silently fall back to
  XY. Non-planar or degenerate custom frames must refuse. The kernel protocol
  currently extrudes a wire in the sketch XY plane along +Z — a plane-bound
  sketch for exact extrusion must either be transformed into that frame or be
  refused by name until M2 adds plane transforms to the wire operation. (M1
  acceptance uses the XY plane for exact extrusion; other planes are stored,
  displayed and validated, and the exact-extrude conversion states its limit
  explicitly.)
- Tests: plane frame validation, local→world round-trip, save/reopen preserving
  the plane, refusal of a malformed frame.

### C3 — Sketch editor session (M1, new module)

- Existing implementation / source: none; `sketch_advanced.rs` is a pure data
  model + solver. UI workbench still contains the legacy projection sketch.
- Public API / types (new `crates/blackbird-cad/src/sketch_editor.rs`,
  exported as `pub mod sketch_editor`): a thin editor over `SketchProfile`
  (single model, not a second sketch type) owning:
  - tool state (line, rectangle, circle, arc, polyline, construction toggle);
  - selection set (`Vec<EntityRef>`) and multi-select/delete;
  - undo/redo snapshot stack (`Vec<SketchProfile>` + cursor), bounded and
    refusing nothing silently;
  - add/delete/edit constraint with stable ids, referenced geometry ids,
    parameters, validity state and error message per constraint;
  - snapping with screen-space tolerance (endpoint, midpoint, centre, line
    intersection, auto-coincidence) returning a visible snap indicator; H/V
    inference;
  - dimension editing (by constraint id) that re-solves;
  - `diagnose() -> SketchDiagnostics` with explicit status mapping
    under-constrained / fully-constrained / over-constrained / inconsistent /
    solver-failure;
  - profile validation through C4 and exact-wire extraction through C5;
  - JSON save/load through the existing `SketchProfile` serde contract.
- Missing functionality: all of it.
- Risks: snapping must be deterministic (stable ordering of candidate targets,
  explicit tie-break by squared distance then id); auto-constraints must be
  visible and removable; deleting geometry must remove or refuse dangling
  constraints by name; undo/redo must not change the document hash on a
  round-trip. Everything lives in the library so the egui panel holds no
  sketch logic.
- Tests: one operation test per tool and workflow step (rectangle →
  dimensions → constraints → circle+diameter → second contour → invalid profile
  detect/fix → save/reopen identical → wire extraction), undo/redo, snapping
  targets, H/V inference, constraint validity/errors, solver statuses.

### C4 — Profile validation → structured closed profile

- Existing implementation / source: `SketchProfile::validate_profile` in
  `sketch_advanced.rs` builds an undirected graph over `lines` only, requires
  degree 2, traces loops, computes signed shoelace area, and classifies
  nesting parity (`outer` / `hole`) using `point_in_polygon`. `ProfileReport {
  closed, loops, outer_loops, hole_loops, segments }`, `ProfileLoop { points,
  signed_area_m2, nesting_depth, kind }`, `LOOP_AREA_MIN_M2 = 1e-12`.
- Missing functionality (M1):
  - include circles and arcs in closure/loop tracing (a lone closed circle is
    a valid outer loop; arcs connect at endpoints);
  - exclude construction geometry from the closed profile;
  - refuse and report: zero-length lines, duplicate entities, open wires
    (with the dangling point and degree), self-intersecting segments, invalid
    arcs (non-positive/inconsistent radius, zero sweep, full-turn arc, arc
    whose endpoints do not match centre/radius), overlapping duplicate
    contours, non-finite coordinates, non-planar plane frames;
  - structured output naming each loop with ordered curve descriptors (line
    or arc/circle with parameters) and orientation (signed area) so the exact
    bridge does not have to re-derive geometry;
  - multiple outer loops and inner holes classified by nesting depth.
- Risks: tolerance policy must be explicit (named constant, metres) and
  documented; arcs need deterministic conversion to `WireSegment::Arc`
  (degrees CCW from +X); a self-intersection check over many segments is
  O(n²) but sketches are small; refusing duplicates must not reject two loops
  that merely touch at a shared point unless that makes a non-manifold wire.
- Tests: each defect code with a minimal fixture; nested hole classification;
  rectangle+circle profile; construction geometry ignored; invalid arc.

### C5 — Structured profile → exact wire → exact extrude

- Existing implementation / source:
  - `crates/blackbird-cad/src/document.rs`: `document::WireSegment::{Line,
    Arc, Circle}`, `MAX_WIRE_SEGMENTS = 256`, `validate_wire_segments(feature,
    field, segments)` (closure tolerance `WIRE_CLOSURE_TOL_M = 1e-6`, lone
    circle only, arc sweep strictly (0,360), finite positive radii, closed
    loop);
    `CadOperation::ExtrudeWire { segments, depth_m, symmetric }` and
    `CadOperation::PocketWireAt { segments, depth_m, through_all }`; both are
    `SupportLevel::DesignOnly` for the pure-Rust preview and are evaluated by
    the exact kernel through `recompute_exact`.
  - `crates/blackbird-cad/src/kernel/protocol.rs`:
    `protocol::WireSegment` and `validate_wire_segments(field, segments)`
    (same rules, `MAX_WIRE_SEGMENTS = 256`);
    `GeometryOperation::ExtrudeWire` / `PocketWireAt`.
  - `crates/blackbird-cad/src/document_kernel.rs`: `kernel_wire_segments`
    converts document segments to protocol segments; `recompute_exact` maps
    supported operations to `GeometryOperation` and refuses others by name.
  - `crates/blackbird-cad/src/kernel/occt.rs`: `occt_driver_script`,
    `occt_capabilities`, worker protocol line-based JSON request/response.
- Missing functionality (M1): the bridge from a validated sketch profile to
  `Vec<document::WireSegment>` + an `ExtrudeWire` `CadOperation`, with:
  - line loops and circles mapped exactly;
  - arcs mapped from centre/start/end/radius to CCW `start_deg`/`end_deg`;
  - construction geometry excluded;
  - a named refusal for anything the exact wire contract does not support
    (multiple outer loops / holes, arcs not representable, >256 segments, a
    profile with only construction geometry, a non-XY plane for the current
    wire operation) — never a silent subset.
- Risks: duplicate validation exists in `document.rs` and `protocol.rs`; keep
  both rules in sync and add a test that a sketch bridge output passes the
  document validator. Multi-loop/hole extrusion is **not** in the kernel
  contract today, so the bridge must refuse it by name and record it as a
  limitation (M2 may extend the protocol).
- Tests: rectangle → four `Line` segments; circle → one `Circle`; slot
  (two lines + two arcs) → exact segment list; closed wire passes
  `document::validate_wire_segments`; multi-loop/hole profile refuses by name;
  non-XY plane refuses by name; OCCT-gated end-to-end sketch→extrude test
  prints an explicit `SKIP` when no worker is available and never counts a
  skip as a pass.

### C6 — Exact kernel dispatch

- Existing implementation / source: `crates/blackbird-cad/src/kernel/`
  (`mod.rs` trait `GeometryKernel`, `protocol.rs`, `error.rs`, `external.rs`
  process runner with temp workspace, cancel token and timeout,
  `freecad.rs` `freecadcmd` adapter, `occt.rs` Python OCP adapter,
  `mock.rs` deterministic mock, `cache.rs` tessellation cache).
  `discover_external_kernel`, `ExternalKernelConfig`, `MockKernel`,
  `GeometryKernel::{info, probe, execute}`.
- Missing functionality: none for M1; M1 consumes `recompute_exact`.
- Risks: real workers absent on this host; tests must stay mock-based or
  tool-gated. Workers are GPL/LGPL external processes only — never linked.
  Cancellation/timeout already flows through `CancelToken` and
  `RequestLimits.timeout_ms`.
- Tests: `blackbird-cad` kernel unit tests (protocol serde, mock backend,
  timeout/cancel, unavailable executable) and
  `tests/kernel_integration.rs` tool-gated.

### C7 — Parametric document, feature tree, topological naming

- Existing implementation / source: `document.rs` (`CadDocument`, Parts,
  `CadFeature`, `SupportLevel::{Implemented, DesignOnly}`, parameter map,
  undo/redo, rollback, suppression, `document_hash()`, `save_json/load_json`,
  `TopologicalNameStore`, `NameResolution`, `recompute` preview),
  `document_kernel.rs` (`recompute_exact`, `ExactRecomputeReport`,
  `TopologyFace`, `anchor_exact_face_by_id`, `EngineeringModel`,
  `StructuralSetup`, `AnalysisRecord`), `feature_tree.rs`.
- Missing functionality: M2 viewport/selection wiring, persistent naming
  across more edit types, sketch feature storage in the document (M1 adds the
  sketch model and wire bridge; attaching the sketch as a document feature can
  be additive in M2 or M1 if small).
- Risks: do not change preview vs exact split; exact operations stay
  `DesignOnly` for the pure-Rust preview and refuse by name; old documents
  must keep loading (`#[serde(default)]` for additive fields).
- Tests: existing `document` and `document_kernel` tests; `scene_hashes`
  unaffected by CAD-only additions; exact round-trip tests are tool-gated.

### C8 — UI sketch panel

- Existing implementation / source: `crates/blackbird-ui/src/workbench.rs`
  contains a legacy `Sketch2d` projection panel; `cad_workspace.rs` is a
  headless workspace model; `lib.rs` exports modules. egui/eframe 0.38.
- Missing functionality (M1): new `crates/blackbird-ui/src/sketch_view.rs`
  rendering a `SketchEditor`: toolbar (select / line / rectangle / circle /
  arc / polyline / construction), grid + origin + axes, geometry with
  selection highlight and snap indicator, constraint symbols/list, entity
  tree, diagnostics panel, solver status, dimension editing, undo/redo and
  save/open buttons, exact-extrude button invoking the existing exact path
  via the library (no simulation logic in the UI). Headless tests drive the
  library session the panel renders; egui UI is not pixel-verified headless.
- Risks: egui API version drift; keep UI code thin and behind pure state
  methods so unit tests do not need a windowing session.
- Tests: `sketch_editor` workflow tests in `blackbird-cad`; a headless
  "GUI-driven" test in `blackbird-ui` that constructs the view state, feeds
  the same commands the buttons issue, and asserts the resulting profile and
  wire; existing UI lib/bin tests stay green.

### C9 — STEP → Gmsh volume mesh (M0 fixed)

- Existing implementation / source:
  `crates/blackbird-structures/src/step_mesh.rs`:
  `generate_volume_mesh_from_step` (wrapper),
  `generate_volume_mesh_from_step_cancellable(input_step, out_msh,
  global_size_m, min_size_m, max_size_m, cancel, timeout)`,
  `DEFAULT_MESH_TIMEOUT = 600 s`, `wait_for_worker`, `StepVolumeMesh { mesh,
  gmsh_version, surface_groups, surface_triangles, msh_path }`,
  `MeshError::{GmshCancelled, GmshTimeout, GmshUnavailable, GmshFailed,
  MshParse, InvalidMesh, Io}`; worker `scripts/bb_gmsh_worker.py` speaking
  `bb-mesh/1` through request/response files.
- M0 fix: previously `Command::output()` blocked forever with no cancel and no
  timeout.
- Missing functionality: external Gmsh execution is unverified on this host.
- Risks: killing the worker on cancel/timeout must reap the child (tested);
  a response file may be left behind; `surface_triangles` requires Tri3
  elements with valid node indices (validated in `tri3_tributary_areas`).
- Tests: `worker_timeout_and_cancel_are_named_and_reap_the_child`,
  `missing_step_is_a_named_io_error_before_any_process`, existing
  `step_mesh` tests. Real meshing is gated by `exact_workflow_end_to_end`.

### C10 — Face binding and consistent nodal loads (M0 fixed)

- Existing implementation / source:
  `workflow.rs::run_structural_workflow(doc, part_id, kernel, out_dir,
  materials_dir, cancel) -> Result<WorkflowReport, WorkflowError>`;
  `step_mesh::{tri3_tributary_areas, uniform_face_nodal_forces,
  map_cad_faces_to_surface_groups, FaceMeshBinding}`.
- M0 fix: a uniform force over a face now gets consistent linear-triangle
  weights `A/3` per vertex (tributary area / total area × total force), and
  the integrated sum is checked against the requested total before the solve;
  a zero or non-finite direction is refused with `BadLoadDirection`.
- Missing functionality: pressure loads from CAD faces through the same
  mapping exist for solver-scene faces (`FacePressureLoad`) but not yet bound
  through the new workflow; true integrated pressure over a face can reuse the
  same tributary weights (M4/M5).
- Risks: face mapping relies on matching area centroid to Gmsh surface group
  (`map_cad_faces_to_surface_groups` refuses ambiguous matches). Tributary
  integration requires the Tri3 group to cover the whole boundary face.
- Tests: `tri3_load_integration_is_area_weighted_and_sums_to_the_total_force`
  (unequal triangles, resultant moment matches integral x̄·Fy and is shown
  different from equal splitting); `empty_and_degenerate_load_triangles_are_refused_by_name`.

### C11 — Solve, recovery and equilibrium

- Existing implementation / source: `solve.rs`, `assemble.rs`, `element.rs`,
  `recover.rs` (`run_struct_scene`, `StructScene`, `StructResults`,
  `ElementStressResult`, `LoadPathSummary`, `StructRunOutput`, `StructReceipt`),
  `preflight.rs`; `workflow.rs` step 5 equilibrium validation.
- M0 fix: `StructResults` gains `reaction_moment_sum_nm` and
  `applied_load_moment_sum_nm` (both `#[serde(default)]`), computed about the
  origin from `r × F` plus rotational slots for 6-DOF nodes; the workflow
  refuses `NotInMomentEquilibrium` in addition to `NotInEquilibrium`.
- Missing functionality: `recover.rs` cantilever unit test asserts moment
  balance; a full workflow-level equilibrium test requires the external
  mesher (tool-gated). Analytical beam/bar gates exist in `verify.rs`
  (`cantilever_beam` δ = PL³/3EI within 1 %, `simply_supported_beam`
  δ = PL³/48EI within 1 %, ten-bar truss, Euler buckling, thermal bar, large
  deflection Mattiasson).
- Risks: moment tolerance is `1e-6 * max(|applied moment|, |applied force|, 1)`;
  forces in N and moments in N·m compared against a floor of 1 — that is a
  named modelling choice documented in code; zero-load scenes must not fail.
  Old saved results without moment fields load as zeros, which is honest
  ("not recorded"), not a wrong moment.
- Tests: `recover.rs` cantilever test (force and moment residuals `< 1e-6`);
  `verify` structures group; `tests/exact_workflow.rs` tool-gated.

### C12 — Failure, postprocess and saved results

- Existing implementation / source: `failure.rs` (`FailureCriterion`,
  `FailurePolicy`, `SafetyFactorBand`, `FailureAssessment`, `FailureReport`,
  `isotropic_allowables`, `von_mises_pa`, `principal_stresses_pa`,
  `assess_failure`, `assess_laminate_failure`), `postprocess.rs`,
  `workflow.rs` (`WorkflowResults`, `WORKFLOW_RESULTS_SCHEMA =
  "bb-workflow-results/1"`, `load`/`save`, `BracketModel`,
  `build_bracket_document`), `bracket_results.rs` in the UI.
- Missing functionality: nothing P0. Broken criteria/allowable provenance are
  already named.
- Risks: `WorkflowResults` schema must stay compatible; any new field needs
  `#[serde(default)]`.
- Tests: `failure` unit tests, `postprocess` tests, workflow results
  round-trip.

### C13 — Mesh convergence

- Existing implementation / source: `convergence.rs`:
  `ConvergenceSample { label, element_count, node_count, max_displacement_m,
  max_von_mises_pa }`, `ConvergenceStatus::{Converged, NotConverged}`,
  `ConvergenceReport { criterion_percent, levels, finest_label,
  displacement_change_percent, stress_change_percent,
  observed_order_displacement, observed_order_stress,
  displacement_status, stress_status, status, note }`
  (per-quantity statuses judge only their own quantity; `status` requires
  both),
  `assess_convergence(&[ConvergenceSample], criterion_percent)`;
  5 unit tests.
- Missing: automation that runs the same workflow at ≥3 mesh sizes and feeds
  the report (needs the external kernel + Gmsh or a code-built mesh path) and
  a `verify` gate. Status label: `automated-test-passed` for the assessment
  library only; the end-to-end convergence study is **not run**.
- Risks: GCI estimates from two/three grids are only meaningful with
  sufficient refinement ratio; the report already exposes observed order and
  labels status rather than claiming convergence.

### C14 — Analytical benchmarks and CalculiX

- Existing implementation / source: `verify.rs` gate list includes
  `ten_bar_truss`, `cantilever_beam`, `simply_supported_beam`,
  `plate_with_hole`, `cantilever_modal_modes`, `plate_buckling`,
  `euler_column_buckling`, thermal bar gates, `large_deflection_cantilever`
  (Mattiasson reference), etc.; `tests/exact_workflow.rs` has
  `gmsh_python_available()` and explicit `SKIP` messages.
- Missing: no CalculiX (`ccx`) comparison harness and no installed `ccx` on
  this host; independent solver comparisons remain open (M5/M8). Never claim
  validated against CalculiX until measured on a tool-present host.
- Risks: adding external comparisons must keep skipped tests explicit and
  never turn a skip into a pass.

### C15 — Materials

- Existing implementation / source: `material.rs` (six baseline records,
  `load_material`, `require_isotropic_elastic`, `require_strength`),
  `material_v2.rs` (`bb-material-ext/1`), `materials/*.json`.
- Risks: no fabricated property values; temperature tables stay refused.
- Tests: material unit tests (all baseline materials validate with sources).

### C16 — UI, workbench and probes

- Existing implementation / source: `blackbird-ui` modules; egui 0.38;
  headless probe pattern (`--phase3-probe`, `--extensions-probe`), tests in
  `crates/blackbird-ui/src/*.rs`.
- M1 addition: `sketch_view.rs` with a state-driven panel and headless
  workflow test. No GPU dependency; the UI remains optional (headless builds
  exclude `blackbird-ui`).
- Risks: pixel verification is not available headless; tests assert state
  transitions and library results, PNG probes remain for human inspection.

---

## 4. Contracts and invariants that must not change

1. **Units**: metres, radians, newtons, Pascals; angles in the kernel wire
   protocol are degrees CCW from +X; sketch constraint angles are degrees.
2. **Sketch model is singular**: `SketchProfile` remains the one
   geometry/constraint model; new editor state references it, never duplicates
   geometry.
3. **Fail loudly**: unknown fields refused by serde `deny_unknown_fields`;
   unsupported profile shapes for exact extrusion refused by name; unresolved
   face names/planes refused by name; external tool absent → named
   `Unavailable` or explicit test `SKIP`.
4. **Unmodded/existing hashes**: additive fields carry `#[serde(default)]`
   (or `skip_serializing_if`), and default values reproduce old JSON.
5. **Concurrency budgets**: `PersistentJobQueue` / `max_concurrent_gpu_jobs`
   stay for solver jobs; the RTX 3050 6 GB governor is a CFD/GPU bound and
   does **not** gate CPU geometry or the CPU structural baseline.
6. **External tools**: FreeCAD (`freecadcmd`), Python OCP, Gmsh and CalculiX
   are child processes only (GPL/LGPL boundary). Never link or vendor them.
7. **No new kernel crate dependencies** without licence review and the
   do-not-take list check.
8. **Honest labels**: `design-only` / `built` / `compiled` / `run-proven` /
   `automated-test-passed` / `independently-verified`; a test skipped for a
   missing tool never counts as passing.

---

## 5. Build, hardware and cancellation

- Windows builds go through `scripts/cargo-msvc.ps1` (MSVC env, clears MinGW
  `CC`/`CXX`). This session uses the wrapper
  `C:\Users\DELL\AppData\Local\Temp\opencode\ct-e.cmd` with
  `CARGO_TARGET_DIR=E:\bb-target`; run commands with `--offline --locked -j 2`.
- Target hardware: Dell G15 5530, i5-13450HX, 24 GB RAM, RTX 3050 Laptop
  6 GB. CPU geometry and the structural solver are the reliable baseline; GPU
  is optional. Keep solver asset budgets bounded; `dof_estimator.rs` exists
  for pre-solve DOF/memory estimates.
- Cancellation: `blackbird-core::cancel::CancelToken::{new, never, cancel,
  is_cancelled}` flows through `run_structural_workflow`, the exact-kernel
  runner and (since M0) the Gmsh mesher.
- UI thread: long kernel/mesh/solve calls must not block the UI; the sketch
  panel only solves the small 2-D sketch synchronously and hands the exact
  extrude to the existing cancellable path (M2 wires background jobs).

---

## 6. External-tool availability and evidence

| Tool | State on this host | Effect |
|---|---|---|
| Python + OCP / `freecadcmd` | absent | exact kernel test paths print `SKIP`; mock backend covers protocol/plumbing |
| Gmsh Python module | absent | volume-meshing tests print `SKIP`; `step_mesh` pure logic tested |
| CalculiX `ccx` | absent | no independent comparison executed; not claimed |
| Display / windowing | not used for tests | egui panels verified via headless state tests only |

---

## 7. Milestone sequencing and exit criteria

| Milestone | Content | Exit criteria before the next starts |
|---|---|---|
| **M0** | P0 correctness fixes (C9, C10, C11) + this architecture map + defect register | structures lib tests green (153+), clippy clean, docs written, committed |
| **M1** | Sketch plane, construction geometry, structured profile validation, sketch editor session (tools/selection/undo/snapping/constraints/diagnostics), exact-wire bridge, egui sketch view, workflow tests | `blackbird-cad` + `blackbird-ui` tests and clippy green; sketch→rectangle→dims→circle→second contour→fix→save/reopen→exact wire workflow passes headless; OCCT-gated test prints explicit `SKIP`; committed |
| **M2** | Viewport picking/selection, sketch feature in document, persistent topological naming across rebuilds, background exact jobs | not started until M1 is committed |
| **M3** | Assemblies/mates expansion | — |
| **M4** | Gmsh lifecycle, face identity, mesh quality, convergence wiring | real-tool tests gated and labelled |
| **M5** | Consistent pressure loads, automated multi-level convergence + GCI gate, failure/safety factor, CalculiX comparison harness and analytical benchmarks | measured results or explicit skips |
| **M6–M9** | Materials, full GUI bracket workflow/results viewer/persistence, reliability/CI, docs/release | per the programme roadmap |

Nothing on this path changes the guaranteed CFD/aircraft/vehicle behaviour;
those suites must remain green at every commit.
