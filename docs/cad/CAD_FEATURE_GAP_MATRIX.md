# CAD Feature Gap Matrix

- Date: 2026-12-24
- Baseline: `44c835c` (`main`)
- Legend (plan Part 0 labels):
  - `design-only` — no working code
  - `prototype` — working code with narrow/partial scope, not a professional feature
  - `implemented` — working code at stated scope
  - `compiled` — builds but not behaviourally tested for this item
  - `automated-test-passed` — covered by in-repo tests/CI on the verified tip
  - `independently-verified` — validated against an independent tool/benchmark
  - `release-ready` — production-level within stated scope

This matrix compares the programme's target capability (Parts 1–12 of the
plan) with the actual repository at `44c835c`. Target wording is condensed
from the plan; current state is from source inspection (`BASELINE_AUDIT.md`).

---

## 1. Geometry representation and kernel

| Capability target | Current state | Label | Gap / milestone |
|---|---|---|---|
| Exact B-rep solid kernel (analytic surfaces, NURBS, tolerances, robust booleans) | None in-process. All geometry is triangle mesh. External `freecadcmd`/`gmsh` one-shot scripts in `step_brep.rs` | `design-only` (in-process) / `prototype` (external) | Backend-neutral kernel interface + FreeCAD worker — M1 |
| Mesh representation and validation | `ValidatedMesh`, `RawMesh`; finite checks, degenerate tris, watertight/manifold edges, positive volume, COM, validation JSON | `implemented` / `automated-test-passed` | Preserve; becomes tessellation/validation layer under kernel |
| Parametric document model (`Document`/`Part`/`Body`/`Component`/`Feature`/`Sketch`/`Datum`/`Shape`/`Tessellation`/`Assembly`/`Material`/`SimEntity`) | No document model; scene JSON + `FeatureTree` + aircraft assembly JSON | `design-only` | Document graph, UUIDs, serialization — M1/M2 |
| Persistent feature history (recompute, rollback, suppress, delete, undo) | `FeatureTree` ordered list with `id` and `suppressed`; no dependency graph, rollback bar, undo or recompute engine | `prototype` | Full document feature graph — M2 |
| Stable topological naming across rebuilds | None; no face/edge/vertex identity | `design-only` | Persistent naming layer — M2 |
| Tessellation cache and level-of-detail | None; `render_mesh_png`/inspection ad hoc | `design-only` | Tessellation cache keyed by shape hash — M1/M2 |
| Preserve source geometry on edits | External edit rewrites STEP from source file; no history/source preservation in a document | `prototype` | Source shape retention + feature graph — M2 |
| Geometry identity/hash for provenance | Mesh hashing/validation; no kernel shape hash | `design-only` | Shape hash + kernel version provenance — M1 |

## 2. Formats and exchange

| Capability target | Current state | Label | Gap / milestone |
|---|---|---|---|
| STEP AP242/AP214/AP203 import | Native reader is tessellated (PLANE, CYLINDRICAL_SURFACE only; others rejected). External `import_step_external` via `freecadcmd`/`gmsh` converts to STL; header validation rejects CATIA | `prototype` | Exact STEP import/export via kernel backend — M1/M7 |
| STEP AP242/AP214/AP203 export | Native writer emits triangulated AP214 (`ADVANCED_FACE` per triangle); external export script writes part STLs to STEP via FreeCAD | `prototype` | Exact STEP AP242/214/203 writer via kernel — M1/M7 |
| IGES | Absent | `design-only` | Add via kernel if FreeCAD backend exposes it — M7 |
| STL / OBJ / 3MF / PLY / GLB / glTF | Read: STL, PLY, OBJ, 3MF, GLB/glTF 2.0 (PBR factors, alphaMode, transforms); write: STL, GLB | `implemented` / `automated-test-passed` | Keep; add unit/assembly metadata preservation where applicable |
| Gmsh `.msh` v2 | Read, write via external Gmsh (`generate_mesh`, `generate_box_geo`); no v4/binary | `implemented` (external tool absent on audit host) | Keep; exact CAD→mesh identity — M4 |
| VTK legacy / VTU | Legacy VTK output in structures gates; `.vtu` writer/reader in `blackbird-ui/src/vtu.rs` | `implemented` | Keep/standardize export — M7 |
| Assembly exchange (hierarchy, instances, mates) | No CAD assembly document or exchange; `mates.rs` is part-instance mates only; `assembly.rs` is aircraft builder | `design-only` | Assembly model/exchange via kernel — M3 |
| PMI / colours / materials / metadata through STEP | Only GLB PBR factors/alpha; STEP has no PMI/colour/material metadata path | `design-only` | Metadata mapping via kernel and material workbench — M3/M6/M7 |
| Units contract | Mesh CLI requires `--units`; STEP uses file's `LENGTH_UNIT`; no guessing | `implemented` | Preserve in kernel/document (SI metres internally) |

## 3. Sketcher

| Capability target | Current state | Label | Gap / milestone |
|---|---|---|---|
| 2D sketch entities: lines, arcs, circles, ellipses, splines, points, construction geometry | Only points (`SketchPoint`); no curves/construction flag | `design-only` (curves) / `prototype` (points) | Full entity model + construction geometry — M2 |
| Constraints (~20): coincident, horizontal, vertical, parallel, perpendicular, equal, tangent, concentric, symmetric, midpoint, point-on-curve, distance (X/Y/aligned), radius, diameter, angle, fixed, collinear, equal-radius, etc. | 7: `Coincident`, `Distance`, `Horizontal`, `Vertical`, `Parallel`, `Perpendicular`, `EqualLength` | `prototype` | Add remaining constraints, validation, over/under-constraint diagnostics — M2 |
| Constraint solver, DOF/rank reporting | Levenberg–Marquardt; `SketchSolveReport{converged, iterations, final_residual, free_dofs}` with `free_dofs = n_vars - rank(J)` | `implemented` (narrow) | Extend solver to curves/arcs; keep rank/DOF reporting; tests — M2 |
| Sketch edit/UI | No sketch editor UI; CLI `cad sketch` exists (scope to inspect) | `prototype` | Sketcher UI in Part Design — M8 |
| Sketch → feature profiles (extrude/revolve/sweep/loft) | `ExtrudeProfile` takes convex XY polygon directly; no sketch-driven features | `prototype` | Profile extraction from sketch loops/holes — M2 |

## 4. Feature operations

| Capability target | Current state | Label | Gap / milestone |
|---|---|---|---|
| ~30 core solid features: extrude (blind/symmetric/up-to), revolve, sweep, loft, pocket/cut, hole, fillet, chamfer, shell, draft, rib, groove, slot, thread, mirror, linear/circular pattern, boolean union/cut/intersect, scale, transform/move, primitives (box/cylinder/sphere/cone/torus/wedge), datum planes/axes/points | Mesh `FeatureOp` 8: `ExtrudeBox`, `ExtrudeProfile` (convex polygon), `Loft` (equal-point rings), `RevolveCylinder` (fixed cylinder), `Fillet`, `Chamfer`, `Shell`, `LinearPattern`. External B-rep `BrepEditOp` 5: `Fillet`, `Chamfer`, `Shell`, `BooleanUnion`, `BooleanCut` | `prototype` | B-rep feature set behind kernel protocol — M2; feature UIs — M8 |
| Surface design (extrude/revolve/sweep/loft surfaces, trim/extend/offset/fill/knit/sew) | None | `design-only` | Surface features — M2/M8 |
| Feature validity/error reporting | Mesh ops return `Result`; external scripts may fail; no per-feature diagnostic tree | `prototype` | Named feature diagnostics + recompute report — M2 |
| Pattern/transform/scale | `LinearPattern` only (mesh) | `prototype` | Mirror, circular pattern, transforms in document — M2 |
| Boolean operations robustly in exact geometry | Only external `BooleanUnion`/`BooleanCut` single-shot on STEP via FreeCAD; no intersection | `prototype` | Kernel booleans union/cut/intersect — M2 |

## 5. Assemblies

| Capability target | Current state | Label | Gap / milestone |
|---|---|---|---|
| Component hierarchy / instances / subassemblies | `PartInstance` exists in `mates.rs`; aircraft assembly has named components; no general hierarchy document | `prototype` | Assembly document model — M3 |
| ~14 mate types (coincident, concentric, distance, parallel, perpendicular, tangent, angle, fixed, gear, rack-pinion, screw, width, symmetry, etc.) | 3: `CoincidentX`, `ConcentricYZ`, `DistanceZ` | `prototype` | Full mate set, mate solver, DOF reporting — M3 |
| Interference detection | `solve_mates_and_check_interference` -> `InterferencePair` | `implemented` (narrow) | General B-rep interference — M3 |
| DOF analysis / motion | No DOF/motion study | `design-only` | Mate DOF solver and basic kinematics — M3 |
| Exploded views / BOM / mass properties | No explode; vehicle/aircraft build reports mass/CG from mesh solid volume | `design-only` (explode/BOM) / `prototype` (mass) | Explode, BOM, B-rep mass properties — M3 |
| Assembly UI | None | `design-only` | Assembly workbench — M8 |

## 6. Selection, materials, simulation binding

| Capability target | Current state | Label | Gap / milestone |
|---|---|---|---|
| Face/edge/vertex selection & named selections | Named selections target Gmsh physical group or aircraft component only (CLI `selection list/add/remove`, MCP `selection.list`) | `prototype` | Topological entity selection with persistent IDs — M2/M4 |
| Material assignment to faces/parts | `material_assignments` bind selection -> material; applied in `aircraft build` and echoed by `mesh generate` | `implemented` (at selection scope) | Face/part assignment via persistent IDs — M4/M6 |
| Face-bound pressures / constraints | Structures loads are point/distributed beam/face pressure/gravity/centrifugal/mapped aero pressure on solver entities; no CAD face identity | `design-only` | CAD face → SimEntity mapping — M4 |
| Mesh-to-CAD-face traceability | Physical-group names only in `MeshReceipt` | `design-only` | Face-tagged meshing and mapping — M4 |
| CAD → structural element derivation | None; manual/JSON mesh scenes; `generate_volume_mesh` from surface | `design-only` | CAD body → solid/beam/shell mesh policy — M4 |

## 7. Engineering materials

Full detail in `MATERIAL_MODEL_AUDIT.md`. Summary:

| Capability target | Current state | Label | Gap / milestone |
|---|---|---|---|
| Material DB categories (metals, composites, polymers, ...) | 6 JSON files: 5 isotropic metals + 1 orthotropic composite; no subdirectories | `prototype` | Broaden DB, schema dir/categories, validation — M6 |
| Per-property provenance/metadata | Single `source` string (plus `elongation_source`); no per-property source/uncertainty | `prototype` | Per-property provenance schema — M6 |
| Temperature-dependent property tables with no extrapolation | Single `references_k` + shift (`at_temperature`); no tables | `prototype` | Temperature tables, interpolation/refusal — M6 |
| Stress–strain curves, true/plastic conversion | Ramberg–Osgood `StressStrainCurve` from material/numbers; 0.2% offset; no user tabulated curves or true/plastic conversion | `prototype` | Curve input, hardening models, conversion utilities — M6 |
| Material Workbench UI | Materials window exists in `main.rs` (list/log/swatch); no provenance/curve/temperature editing | `prototype` | Material Workbench — M6/M8 |

## 8. UI and workflows

| Capability target | Current state | Label | Gap / milestone |
|---|---|---|---|
| Workspaces: Part Design, Surface Design, Assembly, Materials, Simulation Setup, Structural Results, Mesh Inspection | 6 workspaces: Model, Mesh, Setup, Solve, Results, Agent; separate Materials window | `prototype` | New CAD/CAE workspaces without breaking existing shell — M8 |
| Sketch editor, feature tree editor, assembly workbench | Absent | `design-only` | M8 |
| Simulation setup (face-bound BCs, loads) | Setup workspace + structural scene JSON/CLI; no interactive face-pick setup | `prototype` | M8 with M4 |
| Structural results (deformation scale, averaging transparency, probe, safety factors) | Generic Results workspace (contours/probes/saved runs); no structural-specific deformation/scale/bands evidenced | `design-only` (structural-specific) / `prototype` (generic) | Postprocessor — M5/M8 |
| Mesh inspection (quality metrics, face identity) | Mesh workspace hint: sizing, quality and named selections; `MeshValidationReport` exists; no full quality dashboard evidenced | `prototype` | Full quality metrics + CAD identity — M4/M8 |
| Workflows A–E (plan Part 15) | Not present as guided workflows | `design-only` | M8/M9 after underlying features |

## 9. Existing capabilities that must be preserved (do not regress)

- Mesh intake/validation/repair across STL, PLY, OBJ, 3MF, GLB/glTF, STEP.
- Parametric `cad build wing|fuselage|nacelle|rocket` and aircraft/vehicle
  builders, mass/CG/bbox gates, GLB PBR export, drawings, scenario builders.
- Aircraft assembly solve path (`run_scene`, VLM/propwash/structures), rigid
  bodies, scripting, extensions, persistence, MCP, daemon, remote worker.
- Structural FEA suite and its 28 verification gates.
- Existing CLI commands and JSON output shapes (additive changes only).

## 10. Scoreboard (programme requirements vs current state)

- **Implemented/automated-test-passed now**: mesh validation & formats,
  mesh-only feature tree (8), point/7-constraint sketch solver, 3 mates +
  interference, parametric aircraft/vehicle builders, GLB PBR, 6 materials,
  6 structural element kinds, 28 structural gates, 6-workspace GUI shell,
  CLI breadth.
- **Prototype with material gaps**: external STEP/B-rep bridge (single-shot,
  no worker/protocol/timeout), native tessellated STEP, material schema,
  meshing via external Gmsh, results display.
- **Absent (`design-only`)**: exact B-rep kernel, document/feature graph,
  persistent topological naming, full sketcher, surface design, full
  assembly workbench, CAD-face traceability, quadratic/wedge/pyramid/shell
  elements, temperature/provenance material DB, failure/safety-factor
  engine, structural postprocessor, professional CAD/CAE workspaces,
  workflows A–E, IGES, independent verification against commercial/alternative
  solvers.

Milestone mapping and sequencing are in `IMPLEMENTATION_ROADMAP.md`.

---

## 11. Additive programme status (2026-12-24, uncommitted worktree on `44c835c`)

The matrix above describes the baseline at `44c835c`. The programme's
additive modules have since landed in this worktree; measured evidence is in
`VERIFICATION_STATUS.md`. In short:

- **M1 geometry kernel**: `blackbird-cad::kernel/*` — backend-neutral
  `GeometryKernel`, `bb-geom/1` protocol, external FreeCAD worker, mock
  backend, cache. Mock-tested (35 tests); external backend `compiled` and
  **not run-proven** (`freecadcmd` absent on this host). In-process exact
  B-rep kernel remains `design-only`; still no SolidWorks/CATIA parity.
- **M2 document/feature graph/sketcher**: `document.rs`,
  `sketch_advanced.rs`; feature imports, document serial IDs, recompute,
  persistent naming, undo/redo, sketch constraints — `automated-test-passed`.
  Surface design remains `design-only` and refuses by name.
- **M3 assemblies/mates**: `assembly_document.rs` — hierarchy, transforms,
  14 mate kinds, Gauss–Newton/min-norm solver, DOF/rank/over-constraint,
  AABB interference pre-screen, BOM with missing mass `None`, display-only
  explode — `automated-test-passed` (AABB pre-screen only; exact B-rep
  interference not available without the external kernel).
- **M4 CAD→mesh**: `mesh_pipeline.rs` — supported element matrix, named
  refusal for Tet10/Hex20/Wedge6/Pyramid5, `bb-mesh-identity/1` face/node
  tags, quality report, Gmsh plan, entity resolution reporting unattached
  entities by name — `automated-test-passed` for policy/identity/quality;
  real Gmsh execution `compiled`, not run (`gmsh` absent).
- **M5 CAE expansion**: `blackbird-structures::{failure, dof_estimator,
  postprocess}` — failure/safety-factor engine with allowable provenance,
  DOF/memory estimator with named refusal, postprocessor with
  elemental/nodal-averaged transparency, probes and display bands separated
  from acceptance — `automated-test-passed`; independent-solver comparison
  not performed (`ccx` absent).
- **M6 material schema extension**: `material_v2.rs` — additive
  `bb-material-ext/1` packet (provenance, temperature tables with
  extrapolation refusal, engineering→true/plastic conversion) beside the
  unchanged `0.1.0` loader — `automated-test-passed` (schema); existing DB
  entries were not broadened with new material data (no fabricated values),
  and the Workbench UI is not yet wired to the extension.
- **M7 exchange/persistence**: `exchange.rs` — capability matrix separating
  exact STEP from tessellated formats, preserved/dropped metadata report,
  explicit-units refusal, atomic save with `.bak` and explicit recovery —
  `automated-test-passed`; exact STEP AP242/214/203 through the kernel
  remains tool-gated and not run; IGES remains `design-only`.
- **M8 UI workspaces**: `blackbird-ui::cad_workspace` — seven workspace
  descriptors with honest status labels and serializable state —
  `implemented` headless, `automated-test-passed`; rendered egui workspace
  panels, screenshot probes and workflows A–E are **not** wired in this pass.
- **M9 verification/release**: `VERIFICATION_STATUS.md` measured matrix
  (`blackbird-cad` 197+8, `blackbird-structures` 143+4, `blackbird-ui
  workspace::` 2, clippy clean). Full 13-benchmark suite, large-model
  timings/memory, fuzzing sweep and post-change CI are not completed;
  `release-ready` is not claimed. Nothing committed, pushed or published
  (rule 15).
