# Next Milestone Defect Register

- Date: 2026-12-25
- Baseline: `eb793d6` (`main`)
- Scope: defects found during the M0 audit of the sketch → exact kernel →
  Gmsh → structural CAE chain, plus the correctness gaps the M1 sketcher
  must close.
- Severity:
  - **P0** — wrong physics/geometry, or a blocked/cancelled operation that
    can hang the process. Fix before any feature work.
  - **P1** — major missing function on the milestone path, or unverified
    critical path.
  - **P2** — robustness / compatibility / maintainability defect.
  - **P3** — documentation or cosmetic.
- Evidence basis: source inspection and local tests run on this host.
  External tools (`freecadcmd`, Python OCP, Gmsh, CalculiX) are absent, so
  paths that require them are `compiled`, not run-proven here.

---

## P0 — fixed in M0

### P0-1 — Uniform face load split equally across face nodes (inconsistent nodal loads)

| Field | Detail |
|---|---|
| Severity | P0 |
| Module | `blackbird-structures` |
| Location | `crates/blackbird-structures/src/workflow.rs`, `run_structural_workflow`, face force load block; `step_mesh.rs` `StepVolumeMesh` |
| Repro | Performed a face load with `total_force / node_count` at each node of a Gmsh face node set. With unequal triangle incidence (typical of any unstructured surface mesh), the load resultant sits at the node average instead of the face centroid and injects a spurious moment. For the two-triangle fixture in the regression test, the y-load resultant moment about z is −10·(7/4) = −17.5 N·m instead of the exact −10·(5/3) = −16.667 N·m. |
| Root cause | Face loads were distributed as `total / n` per node; node density is unrelated to tributary area. |
| Fix | Record Tri3 connectivity per Gmsh physical surface group in `StepVolumeMesh::surface_triangles`. Added `step_mesh::tri3_tributary_areas` and `uniform_face_nodal_forces`: each triangle gives `A/3` to each vertex, and the normalized weight multiplies the requested total force. The workflow now integrates through these helpers and checks that the integrated sum equals the requested total within `1e-9 · max(|F|, 1)` before solving; empty triangle sets, out-of-range indices, degenerate triangles and zero total area are refused by name as `MeshError::InvalidMesh`. |
| Regression test | `step_mesh::tests::tri3_load_integration_is_area_weighted_and_sums_to_the_total_force` (unequal triangle areas 1.0 and 1.5 m²; asserts tributary areas, force sum, analytic resultant moment, and that equal splitting is not used); `step_mesh::tests::empty_and_degenerate_load_triangles_are_refused_by_name`. |
| Acceptance | Helpers: automated-test-passed (structures lib suite 153 passed). Full workflow path: external-tool-gated (`tests/exact_workflow.rs`); prints explicit SKIP without an exact kernel worker and Gmsh. |

### P0-2 — Reaction moment equilibrium not computed or checked

| Field | Detail |
|---|---|
| Severity | P0 |
| Module | `blackbird-structures` (`recover.rs`, `thermal.rs`, `workflow.rs`) |
| Location | `StructResults` in `recover.rs`; equilibrium validation step 5 in `workflow.rs` |
| Repro | A solve whose net force balances (`ΣR + ΣF = 0`) but whose moment about the origin does not (wrong load distribution, couple not reacted) passed the only equilibrium check. A face-load distribution error like P0-1 would not have been caught. |
| Root cause | Only `reaction_sum_n` and `applied_load_sum_n` existed and were compared; rotational reaction/load DOFs and `r × F` were never summed. |
| Fix | Added `StructResults::reaction_moment_sum_nm` and `StructResults::applied_load_moment_sum_nm` (`#[serde(default)]` so pre-M0 saved results load with zero "not recorded" values). Recovery sums `r × F` over translational reactions/loads plus the three rotational slots for 6-DOF nodes; thermal recovery computes the equivalent fields. `run_structural_workflow` now refuses with `WorkflowError::NotInMomentEquilibrium { residual, reaction, applied, tolerance }` when the moment residual exceeds `1e-6 · max(|applied moment|, |applied force|, 1)`; a non-finite or zero load direction is refused as `BadLoadDirection`. |
| Regression test | `recover.rs` cantilever test extended: reaction and applied force balance and full moment residual `|R_m + M_applied| < 1e-6` with `applied_load_moment_sum_nm[1] > 0` for the tip load; `StructResults` fixtures in `postprocess.rs` and `tests/cad_cae_workflow.rs` updated. |
| Acceptance | Structures lib suite 153 passed, 0 failed. Workflow-level check is exercised only through the tool-gated end-to-end workflow on this host. |

### P0-3 — Gmsh worker blocked forever; no cancellation or timeout

| Field | Detail |
|---|---|
| Severity | P0 |
| Module | `blackbird-structures` (`mesh.rs`, `step_mesh.rs`, `workflow.rs`) |
| Location | `generate_volume_mesh_from_step` (previously `Command::output()`), `run_structural_workflow` mesher call |
| Repro | A hung worker (broken OCC import, pathological refinement, killed subprocess) blocked the calling thread indefinitely and ignored the workflow's `CancelToken`. |
| Root cause | Synchronous `Command::output()` with no child polling, no cancel check, no wall-clock bound. |
| Fix | Added `generate_volume_mesh_from_step_cancellable(input_step, out_msh, global_size_m, min_size_m, max_size_m, cancel, timeout)`; spawns the worker with null stdio, polls `try_wait` every 10 ms, checks `cancel.is_cancelled()` and an optional timeout (`DEFAULT_MESH_TIMEOUT = 600 s`), and on either stops the child with `kill()` + `wait()` before returning named `MeshError::GmshCancelled { path }` or `MeshError::GmshTimeout { path, timeout_s }`. The old `generate_volume_mesh_from_step` wraps it with `CancelToken::never()` and the default timeout; `run_structural_workflow` passes its own token and the default timeout. |
| Regression test | `step_mesh::tests::worker_timeout_and_cancel_are_named_and_reap_the_child` (spawns a sleeping OS process; asserts a named timeout within < 3 s for an 80 ms limit and that `try_wait` shows the child reaped; then asserts pre-cancelled token yields `GmshCancelled` and reaps). |
| Acceptance | Test passed in the structures lib suite. Real Gmsh path remains unverified on this host (tool absent). |

---

## P1 — open, required on the milestone path

### P1-1 — `SketchProfile` has no plane attachment or local→world transform

| Field | Detail |
|---|---|
| Severity | P1 |
| Module | `blackbird-cad` / `sketch_advanced.rs` |
| Location | `SketchProfile` struct; all sketch geometry is XY-only |
| Repro | A sketch cannot state that it lies on XZ, YZ, a custom orthonormal frame, or a persistent CAD face; local→world mapping does not exist. |
| Root cause | Model was written as a 2-D XY profile model only. |
| Fix (planned M1) | Add `#[serde(default)]` plane field (`SketchPlane`: XY/XZ/YZ/custom/face with origin + orthonormal axes; face plane references a persistent topological name, never a raw kernel face id); constructors, validation, `local_to_world` / `world_to_local`; save/reopen round-trip. |
| Regression test (planned) | Frame validation (refuses non-orthonormal/zero axes), round-trip transform, serde default keeps old sketches XY, face-name resolution refusal. |
| Acceptance | All plane unit tests pass; exact-extrude bridge refuses non-XY planes by name until M2 extends the wire protocol. |

### P1-2 — No construction geometry; profile validation ignores circles/arcs and construction state

| Field | Detail |
|---|---|
| Severity | P1 |
| Module | `blackbird-cad` / `sketch_advanced.rs` |
| Location | `SketchProfile`, `validate_profile` |
| Repro | Construction geometry cannot be marked; `validate_profile` walks `self.lines` only, so a sketch with only a circle fails as having no loops, and an arc/circle contour is invisible; construction lines are treated as profile edges. |
| Root cause | Profile validator only implemented line-loop tracing. |
| Fix (planned M1) | Add `construction: bool` (`#[serde(default)]`) to sketch entities; exclude construction from the closed profile; include circles and arcs in loop tracing (lone circle = valid closed outer loop; arcs connect at endpoints). |
| Regression test (planned) | Rectangle + construction diagonal validates as one outer loop; lone circle validates as one outer loop; circle with construction circle ignores the construction one; arcs join lines into a closed loop. |
| Acceptance | Profile tests pass; construction entities preserved across save/reopen. |

### P1-3 — Profile validation misses defect classes and gives no structured curves

| Field | Detail |
|---|---|
| Severity | P1 |
| Module | `blackbird-cad` / `sketch_advanced.rs` |
| Location | `validate_profile`, `ProfileReport`, `ProfileLoop` |
| Repro | Zero-length lines, duplicate entities, self-intersecting outlines, overlapping contours, invalid arcs (non-positive or inconsistent radius, zero/full-turn sweep or endpoints off the circle), and non-planar frame data are not detected; `ProfileLoop` stores only point ids (no ordered curve list), and `point_in_polygon` nesting probes the loop's first vertex, which can misclassify contours that touch. |
| Root cause | Validator traces topology and shoelace area only. |
| Fix (planned M1) | Structured validation with stable issue codes covering: open wires (dangling point + degree), zero-length line, duplicate geometry, self-intersection (with the two segment indices), invalid arc, overlapping contours, invalid/non-finite values, non-planar plane; loops carry ordered curve descriptors and orientation; nesting handled for touching/overlapping contours. |
| Regression test (planned) | One minimal fixture per issue code; nested rectangle-with-circle hole classification; rectangle plus inner circle; multiple outer loops. |
| Acceptance | Each defect returns its named error; valid profiles produce the structured loop/curve report. |

### P1-4 — Constraint metadata and explicit solver-failure status missing

| Field | Detail |
|---|---|
| Severity | P1 |
| Module | `blackbird-cad` / `sketch_advanced.rs` |
| Location | `SketchProfile.constraints: Vec<AdvancedConstraint>`; `AdvSolveReport.status`; `AdvSketchError::{Stalled, DidNotConverge}` |
| Repro | Constraints have no stable id, referenced-geometry description, parameter view, validity state or error message; UI cannot address a constraint by id. Non-convergence is split: stalling returns `Err(Stalled)`, iteration exhaustion returns `Ok(report { converged: false, status: "inconsistent" })`; there is no separate `solver-failure` status as required by M1. |
| Root cause | Constraints stored as bare enum values; solver error paths grew independently. |
| Fix (planned M1) | Keep `AdvancedConstraint` as the parameter payload and add an identified wrapper (stable id, referenced geometry ids, parameters, `valid: bool`, `error: Option<String>`); update solver/refs so dangling geometry is reported per constraint by id; status set explicitly gains `solver-failure` (numerical failure such as stall/singular Jacobian) distinct from `inconsistent` (residual cannot reach tolerance); report carries per-constraint diagnostics; `solve` remains deterministic. |
| Regression test (planned) | Stable ids persist through save/reopen; delete geometry marks/refuses dangling constraints with the id named; over-constrained redundant row reported; inconsistent fixture (e.g. contradictory distances) → `inconsistent`; forced numeric failure → `solver-failure`; under/fully constrained statuses unchanged. |
| Acceptance | All status tests pass; editor diagnostics list matches solver report. |

### P1-5 — No sketch → exact wire bridge; kernel wire contract limits undocumented in sketch space

| Field | Detail |
|---|---|
| Severity | P1 |
| Module | `blackbird-cad` (`document.rs`, `document_kernel.rs`, `kernel/protocol.rs`, `sketch_advanced.rs`) |
| Location | `document::WireSegment`, `validate_wire_segments`, `CadOperation::ExtrudeWire` / `PocketWireAt`, `protocol::validate_wire_segments` |
| Repro | A validated sketch profile cannot be turned into `CadOperation::ExtrudeWire`; nothing converts sketch geometry to `document::WireSegment`. The exact contract allows `MAX_WIRE_SEGMENTS = 256`, closure tolerance `1e-6 m`, a lone `Circle` only (lone line/arc refused), arc sweep strictly between 0° and 360°, and two duplicate validators (`document.rs` and `protocol.rs`) that can drift. Multi-loop/hole extrusion is not supported by the kernel operation. |
| Root cause | Sketch model and exact wire operations were developed separately; no bridge existed. |
| Fix (planned M1) | Add `SketchProfile::exact_wire_segments()` (or editor method) producing XY-plane segments for a single validated outer loop (line loop, arc mix, or lone circle) and an `extrude_wire_operation(depth_m, symmetric)` helper; named refusal for multi-loop/hole profiles (listing loop kinds and stating the exact kernel supports one closed wire), non-XY plane, >256 segments, closed arcs/full circles mixed with lines, or invalid profile. Add a test that bridge output passes both validators. |
| Regression test (planned) | Rectangle → 4 lines; circle → 1 circle; slot → lines + 2 arcs with computed CCW degrees; bridge refuses multi-loop + hole and non-XY plane by name; output passes `document::validate_wire_segments`; OCCT-gated end-to-end test extrudes and checks a positive-volume solid, printing explicit SKIP when no worker exists. |
| Acceptance | Non-external tests pass; tool-gated test prints SKIP and never counts as pass on this host. |

### P1-6 — No interactive sketch editor or egui sketch view

| Field | Detail |
|---|---|
| Severity | P1 |
| Module | `blackbird-cad` (new editor session), `blackbird-ui` (new `sketch_view.rs`) |
| Location | `sketch_advanced.rs` (model only); `workbench.rs` still builds the legacy `Sketch2d` triangle for its panel |
| Repro | There are no drawing tools (line/rectangle/circle/arc/polyline/construction), selection/multi-select/delete, undo/redo, snapping (endpoint/midpoint/centre/intersection/auto-coincidence with visible indicator), H/V inference, dimension editing, constraint add/delete, entity tree, constraint list or diagnostics panel for the advanced sketch model. |
| Root cause | Milestone 1 of the earlier programme built the solver/model only; the interactive layer was never written. |
| Fix (planned M1) | New library editor `sketch_editor.rs` over `SketchProfile` (tool state, selection, undo/redo snapshots, constraint CRUD with stable ids, snapping with screen-space tolerance, inference, dimension edit, diagnostics, profile validation, exact-wire extraction, JSON save/reopen). New egui panel `sketch_view.rs` rendering grid/origin/axes, geometry, selection, snap indicator, constraint symbols/list, entity tree, diagnostics and solver status; toolbar issues the same editor commands as the tests. No simulation logic in the UI. |
| Regression test (planned) | Operation tests per tool; workflow test new sketch → rectangle → width/height dims → constraints → circle+diameter → second contour → invalid profile detect/fix → save/reopen preserving geometry+constraints → extract wire/extrude; headless UI test drives view state with the same command methods. |
| Acceptance | `blackbird-cad` sketch tests, `blackbird-ui` tests and clippy pass; GUI visual check is unverified headless and labelled `automated-test-passed` (headless). |

### P1-7 — Mesh convergence assessment not wired into the workflow or verify gates

| Field | Detail |
|---|---|
| Severity | P1 |
| Module | `blackbird-structures` / `convergence.rs` |
| Location | `assess_convergence`; no caller outside its unit tests; `verify.rs` has no convergence gate |
| Repro | `ConvergenceSample` / `ConvergenceReport` exist and are unit-tested, but no automated multi-level study runs the same case on ≥3 mesh sizes and feeds the results. |
| Root cause | Assessment library landed without a workflow runner or gate. |
| Fix (planned M4/M5) | Add a convergence runner (requires the external kernel + Gmsh or a code-built mesh path) that runs the same bracket/cantilever at ≥3 sizes, records element/node counts and results, calls `assess_convergence`, and adds a `verify` gate; report GCI/observed order honestly. |
| Regression test (planned) | Tool-gated multi-level study printing explicit SKIP without tools, plus a pure logic gate over stored levels. |
| Acceptance | Gate listed in `verify` and measured on a tool-present host; until then convergence workflow stays `built` (library), not run-proven. |

### P1-8 — Independent CalculiX comparisons not built or executed

| Field | Detail |
|---|---|
| Severity | P1 |
| Module | verification / benchmarks |
| Location | `crates/blackbird-structures/src/verify.rs`, `tests/exact_workflow.rs` |
| Repro | No `ccx` (CalculiX) harness exists; `ccx` is absent on this host. Existing gates compare against analytical references (`cantilever_beam` PL³/3EI 1 %, `simply_supported_beam` PL³/48EI 1 %, ten-bar truss, Euler buckling, thermal bar, Mattiasson large deflection). |
| Root cause | Independent solver comparison is a later programme deliverable. |
| Fix (planned M5/M8) | Add a `ccx` external-process harness (GPL external child only, never linked) that writes a CalculiX deck for the benchmark cases, parses results, compares displacements/stresses/reactions with named tolerances, and an explicit tool-availability gate that prints SKIP when `ccx` is missing. Add analytical bar/beam benchmark coverage where thinner than the existing gates. |
| Regression test (planned) | Tool-gated comparison test; skips explicitly on hosts without `ccx`; never counted as pass. |
| Acceptance | Measured comparison table on a host with CalculiX; stated as independently-verified only after that run. |

### P1-9 — Workflow equilibrium regression is only reachable with external tools

| Field | Detail |
|---|---|
| Severity | P1 |
| Module | `blackbird-structures` / workflow tests |
| Location | `tests/exact_workflow.rs` (`exact_bracket_workflow_end_to_end`) |
| Repro | The consistent-load and moment-equilibrium checks live in `run_structural_workflow`, whose test path needs an exact kernel worker + Gmsh; on this host it prints SKIP. Only helper-level and recovery-level tests run locally. |
| Root cause | Workflow requires real exact geometry and meshing. |
| Fix (planned M5) | Add a mesh-fixture path (in-memory `StepVolumeMesh` or code-built solid) that lets the workflow load-integration and equilibrium stages be exercised in-process without claiming exact-kernel coverage; keep the external end-to-end test gated. |
| Regression test (planned) | In-process workflow test with a synthetic Tri3 face and unequal node incidence asserting consistent load, moment sum and equilibrium refusal when the face is tampered. |
| Acceptance | In-process workflow test passes locally; external test remains explicit SKIP without tools. |

### P1-10 — Real exact-kernel, Gmsh and CalculiX paths unverified on this host

| Field | Detail |
|---|---|
| Severity | P1 |
| Module | environment / verification |
| Location | `kernel/occt.rs`, `kernel/freecad.rs`, `scripts/bb_gmsh_worker.py`, `tests/exact_workflow.rs` |
| Repro | `freecadcmd`, Python OCP, `gmsh` Python module, `ccx` are not installed; tool-gated tests print SKIP. |
| Root cause | Host lacks GPL/LGPL external tools; project rule forbids linking them. |
| Fix | No code fix; run the gated suites on a tool-present host (or CI image) and record the results. Install guidance is in `scripts/setup-external-tools.ps1`. |
| Regression test | Existing gated tests stay explicit about skipping. |
| Acceptance | A recorded tool-present run before claiming `independently-verified` or real-kernel run-proven. |

---

## P2 — robustness / compatibility / maintainability

### P2-1 — Saved results compatibility after adding moment fields

| Field | Detail |
|---|---|
| Severity | P2 |
| Module | `blackbird-structures` / `recover.rs` |
| Location | `StructResults::{reaction_moment_sum_nm, applied_load_moment_sum_nm}` |
| Repro | Without `#[serde(default)]`, a pre-M0 `results.json` (no moment keys) fails to deserialize. |
| Root cause | Additive fields on a persisted struct. |
| Fix | Fixed in M0: both fields carry `#[serde(default)]`; old files load with zero values, meaning "not recorded". Schema tag stays `bb-workflow-results/1`. |
| Regression test | Add a deserialization test in M1/M5 with a legacy-shaped JSON fixture. |
| Acceptance | Legacy JSON loads; a fresh run populates moments. |

### P2-2 — Two independent wire validators can drift

| Field | Detail |
|---|---|
| Severity | P2 |
| Module | `blackbird-cad` (`document.rs`, `kernel/protocol.rs`) |
| Location | `document::validate_wire_segments` and `protocol::validate_wire_segments` |
| Repro | Both implement the same limits (`MAX_WIRE_SEGMENTS = 256`, `1e-6` closure, lone circle, arc sweep rules) with different signatures; a rule change in one can silently diverge. |
| Root cause | Document and protocol layers each own a copy. |
| Fix (planned M1/M2) | Add a parity test feeding the same segment fixtures (valid rectangle, lone circle, lone line, zero-length, dead arc, full-turn arc, unclosed wire, >256 segments) to both validators and asserting both accept/refuse alike; then reduce duplication or document one as the authority. |
| Regression test (planned) | `wire_validator_parity` over the fixture set. |
| Acceptance | Both validators agree on all fixtures. |

### P2-3 — Loop nesting probe can misclassify touching contours

| Field | Detail |
|---|---|
| Severity | P2 |
| Module | `blackbird-cad` / `sketch_advanced.rs` |
| Location | `validate_profile` nesting classification (`point_in_polygon` on loop's first vertex) |
| Repro | An inner loop touching the outer loop boundary (shared point, duplicated edge, overlapping contour) can make the inside test ambiguous and nest incorrectly instead of being refused as overlapping. |
| Root cause | Point-in-polygon probe on a vertex that can lie on another contour. |
| Fix (planned M1) | Detect touching/overlapping duplicate contours explicitly and refuse them by name; test nesting with points strictly in the interior. |
| Regression test (planned) | Overlapping rectangle fixture refused; touching-loop fixture refused; clean nested hole classified correctly. |
| Acceptance | Named refusal; no ambiguous nesting. |

### P2-4 — Solver non-convergence contract split (also see P1-4)

| Field | Detail |
|---|---|
| Severity | P2 |
| Module | `blackbird-cad` / `sketch_advanced.rs` |
| Location | `SketchProfile::solve` (`Err(Stalled)` / `Err(DidNotConverge)` vs `Ok(report)` on iteration exhaustion) |
| Repro | Callers that expect a report on non-convergence can get an error instead, and vice versa; the editor cannot show one diagnostic shape for all failure modes. |
| Root cause | Incremental solver error handling. |
| Fix (planned M1) | Resolve together with P1-4: all failure modes return a deterministic report with explicit status and diagnostics, or a named error for invalid input — one documented contract. |
| Regression test (planned) | Stalled/inconsistent fixtures both surface status + message. |
| Acceptance | Editor handles every status without special-casing errors vs reports. |

### P2-5 — Calibration/hardening limits on exact wire closure

| Field | Detail |
|---|---|
| Severity | P2 |
| Module | `blackbird-cad` / wire bridge |
| Location | `WIRE_CLOSURE_TOL_M = 1e-6` (document and protocol) |
| Repro | A sketch drawn with snapping has coincident points normally; a solver tolerance looser than 1e-6 can leave a gap that the wire validator refuses. The bridge must either use the sketch's owned topology and tolerate only numerical noise or report the closure gap in metres. |
| Root cause | Two tolerances (solver convergence vs wire closure) live in different layers. |
| Fix (planned M1) | Validate closure in sketch space using the solver report and report the exact closure gap; convert to wire segments from shared point ids so endpoints are bit-identical. Add a test with solver tolerance 1e-9. |
| Regression test (planned) | Rectangle solved to 1e-9 extracts a wire that passes the 1e-6 closure check; an open polyline is refused by the profile validator before conversion. |
| Acceptance | No closed sketch produces an unclosed wire. |

---

## P3 — documentation / cosmetic

### P3-1 — `docs/cad/SKETCHER.md` documents the pre-M1 model

| Field | Detail |
|---|---|
| Severity | P3 |
| Module | docs |
| Location | `docs/cad/SKETCHER.md` ("Not implemented" says no interactive editor and no exact-kernel profile extraction) |
| Repro | After M1 lands, the doc would understate the implemented model unless updated. |
| Root cause | Doc written before M1. |
| Fix (planned M1) | Update `SKETCHER.md` (and `docs/cad/VERIFICATION_STATUS.md` / `IMPLEMENTATION_ROADMAP.md` where they describe sketch status) in the same M1 commit: planes, construction, editor, snapping, exact-wire bridge, tests, honest limits (multi-loop/hole extrusion refused, external paths skipped). |
| Regression test | Doc review in the M1 commit. |
| Acceptance | Docs match the code, status labels honest. |

### P3-2 — Architecture/defect register naming

| Field | Detail |
|---|---|
| Severity | P3 |
| Module | docs |
| Location | `docs/cad/NEXT_MILESTONE_ARCHITECTURE.md`, this file |
| Repro | Programme documents refer to "Milestones 0–9" with different numbering (`IMPLEMENTATION_ROADMAP.md`); the current milestone plan uses M0 = audit + correctness fixes, M1 = interactive sketcher. |
| Root cause | Two programme revisions. |
| Fix | These two files define the M0/M1 naming for the current increment; `IMPLEMENTATION_ROADMAP.md` notes the earlier programme. Cross-reference in M1 docs without rewriting history. |
| Regression test | n/a |
| Acceptance | No contradictory status claims. |
