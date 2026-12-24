# Known Limitations

- Date: 2026-12-24 (updated for the exact-workflow phase)

## External tools

- `freecadcmd` is not installed on the validation host. The FreeCAD driver
  remains at the original operation set and declares the new capability flags
  false. The runnable exact backend here is Python with `cadquery-ocp`.
- The Python OCCT and Gmsh environments must be installed separately:
  `scripts/setup-external-tools.ps1` creates `.tools/venv`, or set
  `BLACKBIRD_PYTHON` / `BLACKBIRD_GMSH_PYTHON`. Missing tools produce named
  errors or explicit test skips; no mock substitutes for them.
- CalculiX (`ccx`) is absent, so no independent external solver comparison was
  executed. The validation report does not claim one.

## Geometry kernel and document

- `CadDocument::recompute()` is still a pure-Rust preview mesh evaluator.
  Exact geometry comes only from `recompute_exact()` through the external
  worker. Callers must choose the exact path for engineering work.
- Exact sketch wires support closed profiles of lines and circular arcs, and a
  single full circle (`ExtrudeWire` / `PocketWireAt`, protocol `extrude_wire` /
  `pocket_wire`). Ellipses and splines are not yet converted to exact wires.
  The pure-Rust preview evaluator refuses curved wires as design-only; they run
  only through `recompute_exact`. The FreeCAD driver declares the two new
  capabilities false.
- `revolve`, `loft`, `sweep`, `groove`, `slot`, `rib`, `draft`, and
  `sphere`/`cone`/`torus`/`wedge` have no `bb-geom/1` operation and are
  refused by name in `recompute_exact`.
- Pocket and hole are placed on the base solid's top (maximum Z) face; there
  is no general sketch-plane/face placement yet.
- Fillet/chamfer default to all edges when no kernel edge ids are given; there
  is no interactive edge picker.
- Shell removes no faces by default; opening-face selection exists only in the
  protocol, not in the UI.
- Boolean combines a base solid (first non-tool dependency or current solid)
  with the named tool feature's standalone solid. Multi-body boolean
  selection is not modelled.
- Linear pattern fuses copies into one solid; copies are not separate bodies.
- Recompute is whole-part; there is no downstream-only dirty propagation.
- Persistent names use area, centroid, normal, adjacency and feature id with
  tight tolerances. Faces whose area or centroid changes beyond tolerance are
  reported `Lost` and must be re-anchored. Face/edge identity from STEP entity
  names is not used.
- Display tessellation is STL from OCCT. For filleted/curved faces the STL
  text precision can leave small open seams; `EvaluatedShape.closed` reports
  this and the exact solid validity rests on the kernel topology report.

## Meshing and structural workflow

- The Gmsh worker creates one physical surface group per imported face and a
  single volume group. Local refinement, curvature sizing and boundary layers
  are not exposed by the worker.
- Higher-order elements (Tet10/Hex20/Wedge6/Pyramid5) and mixed-dimensional
  structural meshes are refused; the solver mesh is volume-only Tet4.
- Face matching between kernel faces and Gmsh surfaces uses area and centre of
  mass; two near-identical faces are refused as ambiguous and need a finer
  mesh or a different selection.
- Face pressure (`FacePressureLoad`) applies to shell Tri3 elements only. On a
  volume solid, the workflow converts a face force into equivalent nodal point
  loads.
- Gravity, centrifugal loads, prescribed non-zero displacement and symmetry
  presets are supported by the solver library but not yet exposed by the
  workflow's persisted setup.
- All values are SI (m, N, Pa, kg). There is no unit display/conversion layer
  or dimensional-type checker.
- The workflow's equilibrium gate tolerance is `1e-6 * max(applied, 1 N)`.

## Validation and postprocessing

- No mesh convergence plot or certified convergence check exists. Only a
  two-level element-count/result comparison was measured.
- The factor of safety is `yield / max von Mises` for isotropic yielding and
  is not proof of structural safety; singularities and mesh-dependent peaks
  are not automatically separated.
- Material record loading supports the checked-in isotropic records; the
  extended `material_v2` temperature/plasticity schema is not consumed by the
  linear static workflow.
- The postprocess view model exists, but live contours of the new workflow
  results in the egui viewport were not implemented or visually verified.

## UI

- The CAD/CAE workspace descriptors and state exist, but the new exact
  workflow, sketcher interactions (draw, snap, dimension edit, undo, pick),
  feature tree editing, material assignment, mesh quality report and result
  contours are not wired into functional egui panels in this phase.
- No screenshots were taken and no GUI interaction was checked.
