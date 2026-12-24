# Known Limitations of the Additive CAD/CAE Layer

Date: 2026-12-24/25. Base commit `44c835c`; all programme files uncommitted.
This file lists what is genuinely absent or unproven so no status label is
inflated. Status definitions follow the programme: `design-only`,
`prototype`, `implemented`, `compiled`, `automated-test-passed`,
`independently-verified`, `release-ready`.

## External tools not exercised on this host

`freecadcmd`, `gmsh` and `ccx` were not on PATH during this work. Therefore:

- The `bb-geom/1` external FreeCAD worker (`kernel/external.rs`,
  `kernel/freecad.rs`) is tested through its protocol/mock/plan paths and a
  tool-gated smoke test that skips when `freecadcmd` is absent. **No real
  FreeCAD geometry operation or exact B-rep result was produced here.**
- Gmsh volume meshing from `MeshPolicy` (`mesh_pipeline.rs::run_gmsh_plan`)
  is planned and refusal-tested; no `.msh` was produced by this new slice.
- No CalculiX (`ccx`) cross-check exists.

## Exact CAD vs triangulated geometry

- In-repo feature evaluation (`document.rs`) produces closed triangulated
  solids (boxes/cylinders/spheres/cones/tori/wedges, extrude, transform,
  linear pattern) for parametric history, display and basic volume/bounds.
  This is **mesh geometry, not an exact B-rep solid kernel**, and is labelled
  as such (`EvaluatedShape.evaluator`).
- `Boolean` and the surface/revolve/loft/sweep/hole/cut/pocket/groove/slot/
  rib/draft/circular_pattern/mirror operations are `DesignOnly` and refused
  by name. A mesh boolean is never presented as an exact boolean.
- The document `recompute` is not wired to the external kernel.

## Sketcher

- Solver/profile logic is library-tested; there is no interactive sketch
  editor, snapping, drag, constraint icons or sketch-to-B-rep extrusion.
- Ellipses/splines are carried as geometry but do not expose their own
  constraints; profile loops are polygonal from points/lines.

## Assembly

- Mates solve rigid transforms (Gauss-Newton/minimum-norm, 14 mate kinds) with
  DOF/rank/over-constraint diagnostics. Interference is a transformed-AABB
  pre-screen, **not exact B-rep interference or clearance**.
- Explode is display-only. BOM mass stays `None` unless supplied by the caller
  (derived from mesh solid volume, not exact B-rep properties).
- No fastener model, no assembly animation, no dedicated Assembly UI panel.

## Materials

- The database still has the 6 existing records. The plan's broader catalogue
  was **not populated** because no traceable values were supplied; inventing
  values is prohibited.
- `material_v2` (`bb-material-ext/1`) adds provenance, temperature tables
  (in-range interpolation only; extrapolation refused) and engineering ->
  true/plastic conversion (pre-yield refused). These are **not yet consumed**
  by the structural solvers.
- Constitutive coverage is what already existed: linear isotropic/orthotropic
  elasticity, 1D bilinear plastic return mapping, uniaxial Neo-Hookean,
  penalty contact, CLT laminate criteria. No 3D multilinear/kinematic
  hardening driver, creep, or general 3D contact.

## Meshing

- Supported solver elements only: Bar2, Beam2, Tri3, Quad4, Tet4, Hex8
  (first order). Tet10/Hex20/Wedge6/Pyramid5 and order > 1 are refused by
  name.
- The one-command STEP->MSH Gmsh plan refuses local refinements, curvature
  angle and growth rate rather than dropping them.
- CAD-to-mesh identity (`bb-mesh-identity/1`) is an annotation packet; it does
  not yet write physical groups or identity tags into a `.msh`.

## Structural workbench / UI

- There is **no dedicated CAD/CAE egui workspace** in this pass.
  `blackbird-ui/src/cad_workspace.rs` provides descriptors and serializable
  view state only (no solver logic); the pre-existing `workspace.rs` shell is
  unchanged from HEAD.
- No GUI stress contour, probe overlay, analysis tree or mesh-inspection view
  was rendered or screenshot-verified. No pixel-level oracle exists.
- `failure.rs` / `postprocess.rs` / `dof_estimator.rs` are library APIs with
  unit tests; they are not on the CLI/MCP/scene-run path yet.

## Exchange

- `exchange.rs` reports the exact-vs-tessellated format support matrix and
  metadata preservation/drops, requires explicit units, and provides atomic
  save + backup recovery. It does not itself implement new exact STEP/B-rep
  writers; existing importers/exporters are unchanged.

## Broader workspace residuals (unchanged by this programme)

- S2/S3/S4 CFD accuracy gates remain NOT met; peak working-set memory is
  unmeasured; full M9 benchmark suite, large-model timing, security fuzzing
  and the full `verify`/CI rerun were not run in this pass.
- `docs/cad/` describes the CAD/CAE layer; root docs were not all rewritten
  for the programme (see `IMPLEMENTATION_ROADMAP.md` and
  `VERIFICATION_STATUS.md` for the measured state and re-run commands).

## Rule 15 / repository state

Nothing has been committed, pushed or published. All new files are in the
working tree only, pending explicit user permission.
