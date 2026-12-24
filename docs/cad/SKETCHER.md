# Sketcher — advanced 2D profile model

Module: `crates/blackbird-cad/src/sketch_advanced.rs`
Status: `automated-test-passed` (solver/profile/constraint tests). No
interactive sketch editor UI is wired in this pass; the pre-existing point/
7-constraint `sketch.rs` remains unchanged.

## Geometry model (`SketchProfile`)

- Points (`AdvPoint { x, y }`), lines (`LineRef = [usize; 2]` indexing points),
  circles (`SketchCircle`), arcs (`SketchArc`), ellipses (`SketchEllipse`),
  splines (`SketchSpline`), and `constraints: Vec<AdvancedConstraint>`.

## Constraint kinds (20, `AdvancedConstraint::kind_name`)

`coincident`, `horizontal`, `vertical`, `parallel`, `perpendicular`,
`collinear`, `tangent_line_circle` (unit vector row), `concentric`,
`equal_radius`, `equal_length`, `symmetric`, `midpoint`, `point_on_line`,
`distance_x`, `distance_y`, `distance`, `radius`, `diameter`, `angle`, `fixed`.

`row_count()` reports residuals per constraint (2 for coincidence-type rows,
1 for scalar rows) so DOF/rank diagnostics are explicit.

## Solver

- Levenberg-Marquardt with adaptive damping over the constraint residual rows
  (numeric Jacobian), returning `AdvSolveReport { converged, iterations,
  variables, equations, rank, free_dofs, redundant_equations,
  fully_constrained, over_constrained, status }`.
- `status` is one of `fully-constrained`, `under-constrained`,
  `over-constrained`, `inconsistent`; `free_dofs = variables - rank`.
- `validate()` refuses invalid geometry/constraints (bad indices, non-finite
  values, degenerate lines/radii) before solving.

## Profile validation

- `validate_profile()` returns `ProfileReport { closed, loops, outer_loops,
  hole_loops, segments }`; each `ProfileLoop { points, signed_area_m2,
  nesting_depth, kind }` where `kind` is `outer` (even nesting depth) or
  `hole` (odd depth).
- Validation checks closed wire topology and classifies nested loops as holes;
  convergence alone is never treated as profile validity.

## Not implemented

- Interactive sketch editing, snapping/grid, drag-with-constraints, constraint
  icons, ellipse/spline constraints beyond being carried geometry, and direct
  sketch->exact-kernel profile extraction (extrude consumes polygons via
  `CadOperation::Extrude`).
