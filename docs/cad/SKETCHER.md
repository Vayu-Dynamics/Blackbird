# Sketcher — interactive parametric 2D profile model

Modules:
- `crates/blackbird-cad/src/sketch_advanced.rs` (model, plane, solver,
  validation, exact-wire bridge)
- `crates/blackbird-cad/src/sketch_editor.rs` (editor session)
- `crates/blackbird-ui/src/sketch_view.rs` (thin egui panel)

Status: `automated-test-passed` (headless: solver/profile/validation/editor
unit tests and the GUI-driven workflow test). The legacy point/7-constraint
`sketch.rs` remains unchanged. Exact-kernel sketch→extrude is `compiled` here:
the OCCT-gated test `sketch_profile_extrudes_to_exact_solid_through_editor_bridge`
prints an explicit `SKIP` when no exact worker is installed.

## Geometry model (`SketchProfile`)

- Points (`AdvPoint { x, y }`), lines (`LineRef = [usize; 2]` indexing points),
  construction lines (`construction_lines: Vec<LineRef>`), circles
  (`SketchCircle`), arcs (`SketchArc`, CCW start→end), ellipses
  (`SketchEllipse`), splines (`SketchSpline`), and
  `constraints: Vec<AdvancedConstraint>` with parallel stable
  `constraint_meta: Vec<ConstraintMeta>`.
- Construction flags (`construction: bool`, `#[serde(default)]`) on circles,
  arcs, ellipses and splines exclude them from the closed profile.
- `plane: SketchPlane` (`#[serde(default)]` = XY at origin) supports XY, XZ,
  YZ, custom orthonormal frames and face frames (persistent reference name +
  kernel face id/point/normal/x-axis). `local_to_world` / `world_to_local`
  transform between sketch-local 2D and world 3D; malformed, non-orthonormal
  or unreferenced face frames are refused by name.

## Constraint kinds (20, `AdvancedConstraint::kind_name`)

`coincident`, `horizontal`, `vertical`, `parallel`, `perpendicular`,
`collinear`, `tangent_line_circle` (unit vector row), `concentric`,
`equal_radius`, `equal_length`, `symmetric`, `midpoint`, `point_on_line`,
`distance_x`, `distance_y`, `distance`, `radius`, `diameter`, `angle`, `fixed`.

Stable ids: constraints added through the editor get an id in
`constraint_meta` (legacy profiles without metadata derive ids `index+1`);
`constraint_ids()` is the single id list. `row_count()` reports residuals per
constraint.

## Solver

- Levenberg-Marquardt with adaptive damping over the constraint residual rows
  (numeric Jacobian), returning `AdvSolveReport { converged, iterations,
  variables, equations, rank, free_dofs, redundant_equations,
  fully_constrained, over_constrained, status, diagnostics }`.
- `status` is one of `fully-constrained`, `under-constrained`,
  `over-constrained`, `inconsistent`, `solver-failure`:
  - `solver-failure`: a numerical stall (singular Jacobian / step not
    improving) — `solve()` returns `Ok(report)` with `status =
    "solver-failure"` and diagnostics, not an error;
  - `inconsistent`: iterations exhausted with a non-zero residual;
  - `over-constrained`: redundant equations exist alongside a satisfied solve;
  - `free_dofs = variables - rank`.
- `validate()` refuses invalid geometry/constraints (bad indices, non-finite
  values, degenerate lines/radii, invalid arcs, zero-length lines, duplicate
  entities) before solving. Per-constraint diagnostics are attached after
  solving (`ConstraintDiagnostic { id, kind, valid, message }`).

## Profile validation

- `validate_profile()` returns `ProfileReport { closed, loops, outer_loops,
  hole_loops, segments }`; each `ProfileLoop { points, curves, signed_area_m2,
  nesting_depth, kind }` where `curves` are ordered `ProfileCurve`
  descriptors (line / oriented arc / circle) and `kind` is `outer` (even
  nesting depth) or `hole` (odd depth).
- Validation walks lines, construction lines (excluded from the profile) and
  scored circle/arc contours, classifies nesting and reports named defects:
  open profile (with dangling point/degree), zero-length line, duplicate
  entity, self-intersection, overlapping contour, invalid arc, unsupported
  profile entity (non-construction ellipse/spline), non-finite values.
- Convergence alone is never treated as profile validity.

## Sketch editor session (`sketch_editor.rs`)

`SketchEditor` wraps one `SketchProfile` (the only geometry model) and owns:

- tools: Select, Line, Rectangle, Circle, Arc, Polyline + construction toggle;
- selection/multi-select (`EntityRef`) and delete (refuses geometry used by a
  constraint with `GeometryInUse` naming the constraint id, and geometry
  referenced by other geometry with `GeometryReferenced`);
- bounded undo/redo snapshot stacks (`UNDO_CAPACITY = 128`);
- snapping (screen-space tolerance): endpoint, midpoint, circle/arc centre,
  line-line intersection, auto-coincidence; deterministic ordering by pixel
  distance, kind rank, source index; `snap_indicator` holds the visible
  indicator;
- H/V inference (`HV_INFERENCE_ANGLE_DEG = 8`) adding visible auto
  constraints that snap the segment horizontal/vertical and can be deleted;
- constraint CRUD by stable id (add validates on a clone before mutating),
  `constraint_summaries()` for the list, `edit_dimension(id, value)` re-solves;
- `solve()` / `diagnose() -> SketchDiagnostics { status, status_label,
  converged, free_dofs, redundant_equations, constraints,
  invalid_constraints, profile }` with explicit statuses
  Under-constrained / Fully constrained / Over-constrained / Inconsistent /
  Solver failure;
- `exact_wire_segments()` and `extrude_operation(depth_m, symmetric)`;
- JSON save/load through the `SketchProfile` serde contract.

## Exact-wire bridge

- `SketchProfile::exact_wire_segments() -> Result<Vec<document::WireSegment>>`
  validates the structured profile and converts a single XY-plane outer loop:
  line loops, arc mixes and a lone circle (mapped to `WireSegment::Circle`),
  arcs converted to CCW `start_deg`/`end_deg`. Output is verified by
  `document::validate_wire_segments`.
- Named refusals (`ExactWireRefused`): multiple outer loops, holes, non-XY
  plane (the wire contract extrudes in the sketch XY plane along +Z; M2 may
  extend the protocol), >256 segments, clockwise-traversed arcs, invalid
  profile.
- `extrude_wire_operation(depth_m, symmetric)` refuses non-positive/non-finite
  depth with `BadValue`.

## UI sketch panel (`blackbird-ui::sketch_view`)

`SketchViewState` holds the editor plus the dimension/extrude buffers and
forwards every toolbar/canvas command to the library editor (no sketch logic
in the UI). It renders grid/origin/axes, geometry (construction in blue),
points, selection, snap indicator, entity tree, constraint list with dimension
edit, diagnostics/status and an exact-extrude button. Headless tests drive the
same state methods (`headless_gui_workflow_to_exact_wire`, etc.); UI pixels are
not verified headless.

## Not implemented (honest limits)

- Multi-loop/hole extrusion (the exact kernel operation accepts one closed
  wire) and non-XY-plane exact extrusion.
- Drag-with-constraints, constraint icons, ellipse/spline constraints beyond
  carried geometry, face-plane kernel resolution (face planes validate/store
  and refuse exact extrude by name).
- Real exact-kernel sketch→extrude is unverified on this host (worker absent;
  tool-gated test prints SKIP).