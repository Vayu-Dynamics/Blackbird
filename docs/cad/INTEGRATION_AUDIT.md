# CAD/CAE Integration Audit

- Date: 2026-12-24
- Audit HEAD: `272ac81` (`main`) plus this working tree
- Scope: `blackbird-cad`, `blackbird-structures`, `blackbird-ui`, `blackbird-cli`
- Basis: direct source inspection at this HEAD and measurements run on this
  host. Earlier audit documents (`BASELINE_AUDIT.md`, `CAE_INTEGRATION_AUDIT.md`)
  were not trusted as the description of the current code.

Legend used below:
1 = implemented and functional (measured)
2 = implemented but not integrated
3 = partially implemented
4 = interface/abstraction only
5 = placeholder
6 = missing entirely

## 1. Connection matrix (before this phase's work)

| Subsystem | Status | Evidence |
|---|---:|---|
| Sketch constraint solver (`sketch.rs`, `sketch_advanced.rs`) | 1 | 199 cad unit tests pass; profile validation returns closed loops |
| Interactive sketcher (mouse draw, snapping, dimension edit, undo, profile -> kernel) | 6 | No editor widget exists; the UI Workbench builds a 3-point sketch from two spin boxes |
| Geometry kernel protocol (`kernel/protocol.rs`) | 3 | Versioned `bb-geom/1`, validation, output checks; ops limited to box/cylinder/boolean/fillet/chamfer/shell/tessellate/measure |
| External kernel runner (`kernel/external.rs`) | 1 | Per-request temp dir, timeout, cancel, exit-code and output validation, worker crash recovery |
| FreeCAD driver (`kernel/freecad.rs`) | 3 | Python driver for old op set only; no topology report; `freecadcmd` absent on this host |
| OCCT Python driver (`kernel/occt.rs`, new in this phase) | 1 (run-proven) | Real extrude, pocket, hole, cut/union/intersect, fillet, chamfer, transform, mirror, pattern, topology, tessellation |
| `CadDocument::recompute()` | 3 | Evaluated pure-Rust meshes via `FeatureTree`/primitive builders. It did **not** call the kernel |
| `CadDocument::recompute_exact()` (new) | 1 (run-proven) | Runs every feature through `bb-geom/1`, validates solid count/validity/volume/STEP, tessellates, hashes, resolves names |
| Persistent topological naming | 2 -> 1 for exact path | Geometry-anchored name store existed but was not fed by the kernel; exact recompute now resolves stored names against kernel faces and reports `Lost`/`Ambiguous` |
| Feature graph / dirty propagation / rollback | 3 | Stable ids, validation, suppression, rollback, undo/redo exist; recompute is whole-part (no downstream-only invalidation); failed exact op returns error and document stays unchanged |
| Sketcher profile -> exact solid | 3 -> 1 for lines/arcs/circles | Polygon extrude plus closed wire profiles of lines and circular arcs / single circles reach the kernel (`extrude_wire`, `pocket_wire`); ellipses and splines are not supported |
| Boolean union/cut/intersect | 2 -> 1 | Was refused as design-only in `recompute`; exact path executes them and unit/integration tests check volumes |
| Fillet / chamfer / shell | 3 -> 1 for fillet/chamfer | Exact driver runs them; no face/edge selection UI yet (all-edges default or explicit kernel edge ids in protocol) |
| Mirror / transform / pattern | 2 -> 1 for exact path | Transform was preview-only; mirror/pattern refused. Exact path executes transform/mirror/linear pattern |
| STEP export with identity | 2 | Native STEP writer is triangulated; exact path writes OCCT STEP (metre units) and reports face/edge topology |
| Gmsh volume meshing | 3 -> 1 (run-proven) | `plan_gmsh_step_mesh` only planned argv. New `step_mesh.rs` runs a Python Gmsh worker, creates one physical surface per OCCT face, parses MSH 2.2, keeps Tet4 volume, records node sets |
| CAD face -> mesh mapping | 2 -> 1 (run-proven) | `GeometrySignature` identity existed in `mesh_pipeline.rs` but was not produced from a real mesh; new mapping matches kernel face area/centroid to Gmsh surface groups and refuses unmatched/ambiguous faces |
| Material database (`materials/*.json`) | 1 | Six verified records (Al 6061-T6, Al 7075-T6, Steel 4130, Steel 4340, Ti-6Al-4V, CFRP UD); loader refuses missing properties |
| Material -> solver | 1 | `load_material` feeds `e_pa`, `nu`, `rho`, yield/ultimate into `assemble_static_system` and recovery; change-of-material test shows displacement scales with E |
| Boundary conditions on CAD faces | 2 -> 1 | Assembler places BCs on node ids; new workflow resolves persistent CAD face name -> kernel face -> Gmsh surface group -> node set, refuses unresolved names |
| Face pressure on Tet4 solid boundary | 3 | `FacePressureLoad` applies only to Tri3 shell elements; workflow uses nodal force distribution on the mapped face (documented) |
| Linear static solver + equilibrium | 1 | Tet4/Hex8/Tri3/Bar2/Beam2 assembly, sparse/dense solve, reaction sums; workflow rejects residual > 1e-6 of applied load |
| Failure assessment / FoS | 2 -> 1 | `failure.rs` existed but was not fed by a workflow; workflow feeds solver stresses + material allowables and checks FoS = yield / max von Mises |
| Postprocessing view model | 1 | `build_postprocess_view`, deformation scale, nodal averaging, probes, bands |
| Postprocessing in viewport with real contours | 3 | UI has a structural result view state but no verified live contour of new solution data; not visually checked this phase |
| Mesh convergence comparison | 6 | No comparison workflow/plot. This phase measured coarse vs fine runs by test assertion only |
| Document persistence | 3 -> 1 for engineering config | Unit/feature doc saved; material/mesh/BC/result record now persist in `CadDocument.engineering`; undo covers it |
| UI CAD/CAE workspaces | 3 | `cad_workspace.rs` has descriptors + state only; egui panels are partial and were not rebuilt this phase |
| External process setup/reproducibility | 6 -> 1 | `scripts/setup-external-tools.ps1` + `scripts/bb_gmsh_worker.py`; pinned gmsh 5.0.0, cadquery-ocp 7.9.3.1 |

## 2. Answers to the specific audit questions

- **Does `CadDocument::recompute()` invoke the actual geometry kernel?**
  Before: no. It evaluated FeatureTree mesh ops. After: `recompute()` remains a
  preview; `recompute_exact()` is the exact path and is what the workflow and
  integration tests call. The preview path is documented as non-exact.
- **Do feature operations produce genuine CAD geometry?**
  Through the OCCT worker: extrude, pocket, hole, boolean, fillet, chamfer,
  transform, mirror, pattern and shell use OCCT B-rep operations and return
  STEP plus a validity/topology report. The preview evaluator still produces
  triangulated approximations and is not used by the exact workflow.
- **Do persistent references survive recomputation?**
  Yes for unchanged geometric signatures: end faces of the test plate survive a
  through-hole recompute and resolve to the same kernel faces. Moved/changed
  faces are reported `Lost`; equal-score matches are `Ambiguous`.
- **Can the external FreeCAD worker execute real operations?**
  The FreeCAD driver supports the original operation set only. `freecadcmd` is
  absent on this host, so it was not executed. The Python OCCT worker is the
  runnable backend here and was executed for all exact tests.
- **Do generated STEP files preserve solid and face identity?**
  STEP is written by OCCT with metre units; each operation returns a topology
  report with face ids, surface type, area, centroid, normal, adjacent faces,
  and edge lengths/midpoints. Face identity is persisted by geometric anchors,
  not by STEP entity names.
- **Can Gmsh generate a valid volume mesh from generated geometry?**
  Yes, measured: the plate-with-hole STEP meshed into 1301 Tet4 elements at
  4 mm and 2880 at 2.5 mm; the mesh passed `StructMesh::validate`.
- **Can mesh entities map back to CAD faces?**
  Yes: Gmsh surface groups are matched to kernel faces by area and centre of
  mass; the test binds all 7 faces and refuses to guess.
- **Does material assignment reach the solver?** Yes.
- **Are boundary conditions applied to correct mesh entities?** Yes, through
  persistent face -> kernel face -> Gmsh surface -> node set; unresolved names
  are errors.
- **Do results reach the postprocessor?** The solver results and failure
  assessment are produced and saved. The egui viewport contour integration was
  not verified this phase.
- **Does the UI display actual computed result fields?** Not verified; the
  workspace model exists but the new workflow is not wired into egui panels.
- **Do undo/redo, save and reopen preserve the model and analysis config?**
  Document save/reload preserves features, parameters, topology anchors and
  the engineering block (material, mesh, BCs, last analysis). Undo/redo covers
  engineering-model changes. A full interactive reopen in the GUI was not run.

## 3. Missing connections / broken flow found (and fixed this phase)

1. Exact kernel was disconnected from the document: fixed by `recompute_exact`.
2. Protocol could not represent sketch extrusion, pockets, holes, transforms,
   mirrors, patterns or topology: added additive `bb-geom/1` operations and
   `KernelTopology`; old requests and old responses still parse.
3. No runnable external backend on this host: added OCCT Python driver and
   discovery.
4. No machine-readable output for face identity: added topology report.
5. Gmsh was only a command planner: added real worker, MSH parsing, Tet4
   volume extraction, face binding.
6. No BC/load path from CAD names to nodes: added workflow resolution.
7. Material/mesh/BC/results were not persisted with the document: added
   `EngineeringModel`, validated and undoable.
8. `postprocess` Elemental `averaging_note` no longer mentioned nodal
   averaging, failing an existing baseline test: wording restored.

## 4. Technical debt kept

- `CadDocument::recompute()` preview evaluator remains; callers that need exact
  geometry must call `recompute_exact`.
- Whole-part recompute (no dirty-only downstream invalidation).
- Face selection is by kernel topological ids; there is no GUI picker that
  translates a viewport click into a kernel face/edge id.
- FreeCAD driver is not extended to the new operations; it advertises them as
  false and refuses them by capability.
- STL display tessellation of filleted faces can report open seams from STL
  text precision; exact solid validity comes from the kernel topology.
- Linear pattern fuses all copies into one solid; no separate body list.
- Face pressure exists for shell Tri3 only; solid-boundary pressure is applied
  as equivalent nodal point loads.
- No units-conversion layer yet; all protocol and model values are SI metres,
  newtons, pascals.

## 5. External dependencies

| Tool | Role | Host state | Reproducible setup |
|---|---|---|---|
| `freecadcmd` (optional) | old `bb-geom/1` driver | absent | install FreeCAD; set `BLACKBIRD_FREECAD_CMD` |
| Python + `cadquery-ocp` 7.9.3.1 | exact OCCT worker | installed in temp venv during test | `scripts/setup-external-tools.ps1` |
| Python + `gmsh` 5.0.0 | STEP -> MSH worker | installed in temp venv during test | `scripts/setup-external-tools.ps1` |
| CalculiX (`ccx`) | independent solver comparison | absent | not executed; no claim made |

## 6. Implementation order used

1. Fix baseline postprocess regression.
2. Extend protocol additively; add OCCT driver and discovery.
3. Add exact document recompute + persistent-name resolution + rollback test.
4. Add engineering-model persistence.
5. Add Gmsh worker + STEP volume meshing + face mapping.
6. Add integrated structural workflow (material, BCs, solve, equilibrium,
   failure, save).
7. Add kernel and end-to-end tests; record results.
8. Document status and limitations.

## 7. Existing functionality reused (not rewritten)

- `sketch`/`sketch_advanced` solvers and profile validation.
- `kernel::external` runner (process isolation, timeout, cancellation, output
  validation) and the `bb-geom/1` envelope.
- `StructMesh` validation/parsing, Tet4 stiffness, assembly, linear solve,
  stress recovery, material loader, failure assessment, postprocess view.
- `TopologicalNameStore` anchoring/resolution.
- `blackbird-core` schema version and hashing helpers.
- UI workspace descriptors were left intact; not replaced.
