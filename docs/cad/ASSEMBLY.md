# Assembly Document and Mate Solver

Module: `crates/blackbird-cad/src/assembly_document.rs`
Schema: `ASSEMBLY_SCHEMA_VERSION = "0.1.0"`; limits
`MAX_SOLVER_VARIABLES = 256`, `MAX_SOLVER_EQUATIONS = 512`,
`SOLVER_MAX_ITERATIONS = 80`, `SOLVER_RESIDUAL_TOL = 1e-7`.
Status: `automated-test-passed` (10 module tests). Pre-existing
`mates.rs` and `assembly.rs` (aircraft) remain unchanged and are not replaced.

## Model

- `AssemblyDocument { name, components, mates, ... }` with deterministic
  serial IDs (`next_component_id`, `next_mate_id`).
- `AssemblyComponent`: references a part definition by name/path, has a local
  `RigidTransform` (translation metres + extrinsic X/Y/Z Euler degrees),
  `grounded` flag, visibility/suppression, optional material and mass/volume
  (missing values stay absent/`None`, never fabricated).
- Subassembly/hierarchy links are represented by parent references; a
  component instance references its definition rather than copying geometry.
- `add_component`, `add_mate(kind)`, `validate`, `solve`,
  `check_interference`, `bill_of_materials`, `exploded_view(distance_m)`.
- Save/load: `to_json_pretty`, `from_json_str`, `save_file`, `load_file`,
  `document_hash()` (SHA-256 of canonical JSON); future schema is refused.

## Mate kinds (14)

`Coincident`, `Concentric`, `Distance` (optional `MateLimit`), `Parallel`,
`Perpendicular`, `Tangent`, `Angle`, `Fixed`, `Symmetry`, `Width`, `Gear`
(ratio), `RackPinion`, `Screw` (pitch), `Universal`.

Each mate selects components and anchors/axes in local frames; `row_count()`
(`equation_count()`) gives the residual equations it contributes.

## Solver and diagnostics

- Dense Gauss-Newton/minimum-norm solve over 6 DOF per ungrounded component
  (translation + rotation vector), bounded by the named variable/equation
  limits; refuses a non-finite transform or an out-of-range component index.
- `MateSolveReport` carries residual, iterations, converged flag, remaining
  assembly DOFs, rank, and over-constraint/conflicting-mate diagnostics;
  unresolved/ungrounded state is reported, not hidden.
- The solver writes the solved transforms back into the document components;
  the report reflects the updated document state.

## Analysis tools

- `check_interference()`: transformed world-AABB overlap pre-screen
  (`InterferenceHit`); this is **not** exact B-rep interference.
- `bill_of_materials()`: rows with mass `Option<f64>`; missing mass stays
  `None`.
- `exploded_view(distance_m)`: display-only `ExplodedComponent` offsets; it
  does not modify geometry or saved transforms.
- Mass/volume in the assembly come from provided component data (mesh solid
  volume previously built by `blackbird-cad`), not yet from exact B-rep
  properties through the kernel seam.

## Not implemented

- B-rep exact interference/clearance (needs the external kernel), exact
  mass/inertia properties, animate explode, fastener representation, and the
  Assembly workspace egui UI.
