# Baseline Audit — Project Blackbird CAD/CAE Programme

- Date: 2026-12-24
- Branch: `main`
- Audit HEAD: `44c835c` (workspace clean apart from two untracked teammate files
  `NEXT_STEPS_2026-12-22.md`, `UI_UX_DESIGN_PROMPT_2026-12-22.md`, which are not
  part of this programme)
- Scope: `blackbird-cad`, `blackbird-structures`, relevant `blackbird-core`,
  `blackbird-ui`, CLI, `materials/`, and `docs/`
- Status labels used in this programme (plan Part 0): `design-only` /
  `prototype` / `implemented` / `compiled` / `automated-test-passed` /
  `independently-verified` / `release-ready`. Where the project's own labels
  differ (`built`, `run-proven`), both are stated once and then the plan label
  is used for programme tracking.

**Evidence basis.** Every statement below comes from source at `44c835c`
(file/line inspection) or from previously recorded CI evidence for the
code-bearing tip `c100435` (run `51624699571`, completed success). External
tools were checked on this host and **none** were found on PATH
(`freecadcmd`, `FreeCAD`, `gmsh`, `CalculiX`, `ccx`). No geometry or meshing
behaviour involving those tools was executed in this audit, so statements about
what an external tool can do are **design/analysis claims**, not measured
results.

---

## 1. Repository and build baseline

| Item | State |
|---|---|
| Rust toolchain | `1.98.1`, pinned in `rust-toolchain.toml`, `clippy` + `rustfmt` components |
| Workspace | 21 crates (`blackbird-*`), resolver 2, edition 2021, version 0.1.0 |
| Windows build | wrapper `scripts/cargo-msvc.ps1` / `ct-e.cmd` (clears MinGW `CC`/`CXX`) |
| CI | `.github/workflows/ci.yml`; all 20 required jobs passed for `c100435`; gated `mod-lifecycle` skipped by design |
| Formatting | `cargo fmt` gate deferred (TC-1, 180 files diverge) — known debt |
| External executables on PATH | `freecadcmd` NOT FOUND, `FreeCAD` NOT FOUND, `gmsh` NOT FOUND, `CalculiX` NOT FOUND, `ccx` NOT FOUND |
| Geometry kernel crates in Cargo.toml | none (`truck`, `fornjot`, `opencascade`, `occt`, `csgrs`, `manifold`, `parry` absent; `fornjot`, `occt-sys`, `opencascade-rs` are also on the do-not-take list) |

`blackbird-cad` dependencies: `blackbird-core`, `serde`, `serde_json`, `sha2`,
`stl_io`, `thiserror`, `tracing`, `miniz_oxide` (3MF inflate). No B-rep kernel
is linked.

---

## 2. CAD subsystem inventory (`crates/blackbird-cad/src`)

| File | Lines | What it actually is |
|---|---|---|
| `lib.rs` | 4518 | Mesh intake + validation (STL, PLY, OBJ, 3MF, GLB/glTF, STEP), repair (`--repair`), parametric builders (wing, fuselage, nacelle, rocket), units handling, `CadError` |
| `assembly.rs` | 1284 | **Aircraft** parametric assembly (`AircraftAssembly`, `build_aircraft`): wing/fuselage/nacelle/engine components, STL + `aircraft.build.json`. Not a general CAD assembly |
| `feature_tree.rs` | 1590 | Mesh-based `FeatureTree` / `FeatureNode` / `FeatureOp`, 8 ops, signed volume |
| `gltf.rs` | 538 | Pure-Rust glTF 2.0 / GLB reader (`parse_gltf`, `parse_gltf_with_materials`), PBR factors and `alphaMode` |
| `inspect_render.rs` | 405 | `inspect_mesh`, `render_mesh_png`, `MeshInspection`, `RenderOptions` |
| `mates.rs` | 720 | `PartInstance`, `AssemblyMate` (3 variants), `solve_mates_and_check_interference`, sheet-metal flat length, orthographic SVG |
| `sketch.rs` | 662 | `Sketch2d`, `SketchPoint`, `SketchConstraint` (7 variants), Levenberg–Marquardt solver, `SketchSolveReport` |
| `step.rs` | 1760 | Native STEP AP214 (`AUTOMOTIVE_DESIGN`) writer and reader. Writes a **triangulated** solid B-rep (`ADVANCED_FACE` per triangle over `PLANE`, shared `LINE` edges); reader triangulates `PLANE` and tessellates `CYLINDRICAL_SURFACE`; other surfaces rejected by name; units from file |
| `step_brep.rs` | 650 | External-process STEP import (`import_step_external`), export (`export_step_external`), B-rep edits (`edit_brep_external`) via `freecadcmd` or `gmsh`; scripts are generated per call |
| `vehicles.rs` | 4293 | Detailed parametric vehicle builders (drone, airplane, blueprint airplane), mass/CG/bbox, appearance lookup, GLB export with PBR, three-view drawing, optional STEP via external FreeCAD |

### 2.1 Existing mesh and format pipeline

- Mandatory validation runs on every loaded mesh: finite coordinates,
  degenerate triangles, watertight/manifold edges, positive volume, centre of
  mass; validation report written as `<name>.validation.json`.
- Formats read: STL, PLY (ASCII + binary), OBJ, 3MF (stored + deflate, build
  transforms), GLB/glTF 2.0, STEP (native tessellated reader, plus external
  FreeCAD conversion in `step_brep`). Formats written: STL, GLB, STEP
  (native triangulated AP214, and external FreeCAD AP214/AP242 scripts).
- Units: never guessed; CLI requires `--units`; STEP uses the length unit
  declared in the file.
- No IGES reader/writer, no exact NURBS/spline surface modelling, no B-rep
  boolean/fillet in-process.

### 2.2 External-process pattern that already exists

`step_brep.rs` runs `freecadcmd` / `gmsh` as child processes through
`std::process::Command`, generating a Python script or CLI arguments with
single-quoted string escaping (`py_string_literal`). It validates the STEP
header (`ISO-10303-21;`), refuses CATIA files with instructions to export
STEP AP242, records the schema token (`AP242`/`AP214`/`AP203`/`STEP`), and
supports B-rep edit ops: `Fillet`, `Chamfer`, `Shell`, `BooleanUnion`,
`BooleanCut`. What it does **not** have: a persistent worker, a JSON request/
response protocol, capability probe, in-flight cancellation, job timeouts, or
a geometry-cache/tessellation-cache layer. Each call is a fresh process.

---

## 3. Structures subsystem inventory (`crates/blackbird-structures/src`)

| File | Lines | What it does |
|---|---|---|
| `material.rs` | 1078 | `MaterialRecord` schema 0.1.0 load/list, temperature shift, appearance |
| `constitutive.rs` | 728 | Ramberg–Osgood `StressStrainCurve`, `StressStrainPoint`, `CurveBranch` (Elastic / StrainHardening), `from_material`, `from_numbers` |
| `mesh.rs` | 1174 | `StructMesh`, `ElementRecord`, `ElementKind` (Bar2, Beam2, Tri3, Quad4, Tet4, Hex8), validation, `generate_hex8_box`, Gmsh `.msh` v2 import (`parse_gmsh_msh2`, `load_gmsh_msh2`), `generate_box_geo`, `generate_mesh` via external Gmsh, `MeshReceipt` |
| `volmesh.rs` | 335 | `generate_volume_mesh(surface, h)` and `generate_volume_mesh_from_file` (in-tree volume mesh of a surface) |
| `element.rs` | 1490 | Element stiffness/mass/load formulations for the six element families |
| `assemble.rs` | 1047 | Global assembly, DOF mapping, constraints |
| `solve.rs` | 599 | Linear static solve (`faer`), iterative CG/eigen paths |
| `recover.rs` | 535 | `StructScene`, `StructResults`, `StructReceipt`, `run_struct_scene`, result recovery |
| `preflight.rs` | 824 | Structural preflight blockers (BCs, loads, materials, sections, rank tests) |
| `thermal.rs` | 1278 | Steady heat conduction and thermal stress paths |
| `buckling.rs` | 420 | Euler column and plate buckling eigen paths |
| `fatigue.rs` | 463 | S–N life |
| `fracture.rs` | 346 | Centre-crack stress intensity |
| `nonlinear.rs` | 471 | 1D bilinear isotropic-hardening von Mises return mapping, Neo-Hookean uniaxial, node-to-surface Coulomb penalty contact, large-deflection cantilever |
| `explicit.rs` | 411 | Explicit dynamics gates (sphere drop Hertz, Taylor impact rod, DEM wall, DPM Stokes) |
| `composites.rs` | 617 | Classical laminate theory (0/90s CLT) and 2D composite strength criteria |
| `dynamics.rs` | 845 | SDOF harmonic/transmissibility, base excitation, PSD/Miles, transient free decay, Newmark-β |
| `particles.rs` | 393 | DEM / DPM helpers |
| `optimize.rs` | 544 | SIMP topology and sizing |
| `verify.rs` | 1894 | 28 named verification gates and `run_structures_verification` |

Structural verification gates present in `verify.rs` (all exposed through
`run_structures_verification`; CI verify group `structures`):

ten-bar truss, cantilever beam, simply supported beam, plate with hole, Lamé
cylinder, solid patch test, cantilever modal modes, free bar thermal
expansion, constrained bar thermal stress, steady 1D conduction, Euler column
buckling, plate buckling, fatigue S–N life, fracture centre-crack K_I,
large-deflection cantilever, elastic-perfectly-plastic bar, Neo-Hookean
uniaxial, composite 0/90s CLT, SDOF harmonic and transmissibility, cantilever
base excitation, SDOF random PSD Miles, transient free decay, sphere-drop
Hertz, Taylor impact rod, DEM wall contact, DPM Stokes trajectory, SIMP MBB
topology, cantilever sizing and VTK.

---

## 4. UI subsystem baseline (`crates/blackbird-ui/src`)

- `workspace.rs`: `Workspace` enum has **six** tabs — `Model`, `Mesh`,
  `Setup`, `Solve`, `Results`, `Agent`. Hints: Model = "Geometry, outliner
  and inspector", Mesh = "Sizing, quality and named selections", Setup =
  "Physics, solver settings, accuracy tier", Solve = "Run control, residuals
  and governor meters", Results = "Contours, probes and saved-run receipts",
  Agent = "Agent session, tool calls and script console".
- Main shell (`main.rs`, 8655 lines) hosts the viewport, materials window,
  solve panel, inspector panel, design/theme settings, versioning and remote
  panels, extensions manager, rigid view, run-file loader.
- There is **no** Part Design workbench, **no** Surface Design workbench, **no**
  Assembly workbench, **no** dedicated Structural Results workbench, and **no**
  sketch editor or feature-tree editor evidenced in the source inventory.
- The viewport draws validated meshes, data fields, streamlines, slices,
  terrain, assemblies, rigid bodies and mod overlays. It holds no simulation
  logic (project rule) and there is no CAD face picking / feature selection.

---

## 5. CLI baseline

CAD/aircraft/mesh commands: `cad validate`, `cad build <wing|fuselage|nacelle|rocket>`,
`cad import-step`, `cad edit`, `cad sketch`, `cad feature-tree`, `cad mates`,
`aircraft build|list|test`, `vehicle <drone|airplane|blueprint-airplane>`,
`scenario <drone-gust|airplane-taxi|quarter-car-bump|motor-esc>`,
`mesh generate|info|validate`, `selection list|add|remove`.

Structural commands: `struct validate|run|modal|thermal|buckling|fatigue|fracture|optimize|nonlinear|explicit|composite`.

All output is JSON on stdout; progress/logs on stderr. There is no `kernel`
or `geometry` command group and no `doc` (parametric document) command group.

---

## 6. Materials baseline (`materials/`)

Six material JSON files, schema `0.1.0`:

| File | Category | Elastic data | Strength data |
|---|---|---|---|
| `al_6061_t6.json` | isotropic metal | isotropic | isotropic |
| `al_7075_t6.json` | isotropic metal | isotropic | isotropic |
| `steel_4130.json` | isotropic metal | isotropic | isotropic |
| `steel_4340.json` | isotropic metal | isotropic | isotropic |
| `ti_6al_4v.json` | isotropic metal | isotropic | isotropic |
| `cfrp_ud.json` | orthotropic composite | orthotropic (E1, E2, G12, nu12) | orthotropic (Xt, Xc, Yt, Yc, S12) |

`MaterialRecord` fields: `schema_version`, `name`, `category`, `source`,
`rho_kg_m3`, optional `elastic`, `orthotropic_elastic`, `strength`,
`orthotropic_strength`, `thermal`, `references_k`, `sn_curve`, `weakness`,
`appearance`. Full detail and gaps are in `MATERIAL_MODEL_AUDIT.md`.

---

## 7. Direct answers to the 15 audit questions

**Q1. Does the CAD subsystem operate on exact B-rep solids, triangle meshes,
or external processes?**
All in-process geometry is triangle-mesh based. The native STEP reader/writer
produces/consumes a triangulated solid B-rep (planar faces and cylindrical
faces approximated by 15° segments); it is not an exact analytic/NURBS kernel.
Exact B-rep work is delegated to external processes (`freecadcmd`, `gmsh`)
through generated scripts with no persistent interface. **Label: implemented
(mesh), prototype (external B-rep bridge).**

**Q2. Which formats are supported and do they preserve geometry, assemblies
and metadata?**
Read: STL, PLY, OBJ, 3MF (stored/deflate, build transforms), GLB/glTF 2.0
(node transforms, PBR material factors, alpha mode), STEP (native tessellated
and external FreeCAD). Written: STL, GLB (PBR), native triangulated STEP
AP214, external FreeCAD STEP, Gmsh `.msh` v2, legacy VTK. Assemblies and
metadata are not preserved through the mesh formats; neither IGES nor a
full assembly/PMI exchange exists. **Label: implemented (mesh formats),
prototype (STEP/assemblies).**

**Q3. What sketch constraints are implemented?**
`Sketch2d` holds points and constraints; `SketchConstraint` has 7 variants:
`Coincident`, `Distance`, `Horizontal`, `Vertical`, `Parallel`,
`Perpendicular`, `EqualLength`. The solver is Levenberg–Marquardt with
`free_dofs = n_vars - rank(J)` and reports convergence, iterations and final
residual. There are no lines/arcs/circles/ellipses/splines, no
tangent/concentric/symmetric/midpoint/radius/diameter/angle/fixed/construction
constraints. **Label: implemented (narrow prototype), not a professional
sketcher.**

**Q4. Is there persistent feature history?**
`FeatureTree`/`FeatureNode{id, suppressed, op}` is a serializable ordered list
of 8 mesh operations (`ExtrudeBox`, `ExtrudeProfile`, `Loft`,
`RevolveCylinder`, `Fillet`, `Chamfer`, `Shell`, `LinearPattern`) with a
suppressed flag and signed-volume evaluation. There is no dependency graph,
no rollback, no persistent UUID document model, no recompute/undo semantics
for features, and no solid-body feature history on imported geometry.
**Label: prototype.**

**Q5. Is topological naming stable?**
No. There is no persistent naming of faces, edges, vertices or loops. Mesh
feature ops act on whole meshes; named selections target Gmsh physical groups
or aircraft components only. External B-rep edits are regenerated from the
source STEP file each call and cannot reference named faces. **Label:
design-only (absent).**

**Q6. Can an imported solid be edited parametrically?**
Partially and non-parametrically: `cad import-step` converts via external
`freecadcmd`/`gmsh` to a validated mesh; `cad edit` runs one of five B-rep
ops (`Fillet`, `Chamfer`, `Shell`, `BooleanUnion`, `BooleanCut`) on a STEP
file through `freecadcmd`, writing a new STEP. There is no import of an
editable feature tree, no persistent feature references, and no history of
edits. **Label: prototype (external, single-shot).**

**Q7. Are materials, pressures and constraints bound to CAD faces?**
Material assignments bind to named selections whose targets are a Gmsh
physical group or an aircraft component; there is no face-level selection.
Structural constraints are node/DOF based and loads are point, distributed
beam, face pressure, gravity, centrifugal and mapped aero pressure on
solver-mesh entities. No CAD face identity is carried into the structural
model. **Label: design-only (CAD-face binding absent).**

**Q8. Is there mesh-to-CAD-face traceability?**
Only at the level of Gmsh physical-group names echoed in `MeshReceipt`.
There is no mapping from a mesh node/element/face back to a CAD face, edge
or feature. **Label: design-only (absent).**

**Q9. Which structural element types can be generated from CAD?**
Supported element kinds: `Bar2`, `Beam2`, `Tri3`, `Quad4`, `Tet4`, `Hex8`.
No `Tet10`, `Hex20`, wedge, pyramid, shell-specific element or quadratic
element exists. Volume meshing from a surface is in-tree
(`generate_volume_mesh`) and via Gmsh `.msh` v2 (external, `gmsh` not
installed here). There is no CAD-to-structural-element derivation (no
automatic beam/shell extraction, no CAD face → shell mapping). **Label:
implemented (6 linear element kinds); gap for quadratic/wedge/pyramid/shell
and CAD derivation.**

**Q10. Do material properties enter the constitutive model?**
Yes for the subset present: `MaterialRecord` elastic properties feed
`IsotropicElastic`/`OrthotropicElastic`; `constitutive.rs` builds a
Ramberg–Osgood `StressStrainCurve` from the material record or from numbers;
nonlinear.rs implements 1D bilinear isotropic hardening using yield data;
composites.rs consumes lamina orthotropic elastic and strength properties.
Temperature handling is a single reference-temperature shift, not property
tables; no multilinear curve input, no kinematic hardening, no
temperature-dependent properties. **Label: implemented (subset).**

**Q11. Which analysis methods are validated, and to what level?**
28 structural verification gates exist (listed in §3) covering linear
static, modal, thermal, buckling, fatigue, fracture, nonlinear, explicit,
composite CLT, dynamics, particles, SIMP topology/sizing and VTK export.
They are automated-test-passed through `run_structures_verification` in CI.
They are **not** independently verified against commercial solvers in this
repository (no CalculiX/ANSYS comparison exists); `CalculiX`/`ccx` is not
installed here. CFD-side S2/S3/S4 accuracy gates remain RED (recorded in
`docs/VALIDATION_GATES.md`). **Label: automated-test-passed (in-repo
benchmarks); independently-verified NOT established.**

**Q12. What is CLI-only versus GUI-exposed?**
All CAD import/export/repair/build, sketch solve, feature tree, mates,
STEP external import/edit, meshing, material loading and every structural
analysis (`struct ...`) are reachable from the CLI. The GUI exposes Model,
Mesh, Setup, Solve, Results and Agent workspaces, a Materials window, the
viewport and several panels (solve, inspector, versioning, remote,
extensions, rigid, run files), but no feature-tree editor, no sketcher UI,
no assembly workbench, no structural setup/results workbench tailored to
CAD faces. **Label: implemented (CLI-complete for current features), GUI
partial.**

**Q13. Are there incomplete or misleading labels in docs/code?**
Known honesty risks found in this audit:
- The native `step.rs` reader/writer is described as "STEP AP214 ... Open
  CASCADE AP214 solid-BREP shape" in its header; it is a **triangulated**
  representation with planar/cylindrical tessellation, not an exact B-rep
  kernel. Code comments do say "triangulates", but summaries that say "STEP
  support" without "tessellated" would overstate it.
- "features" in `feature_tree.rs` are mesh operations, not parametric
  B-rep features.
- "assembly" in `assembly.rs` means the aircraft builder, not a CAD
  assembly document; `mates.rs` is the only general mate model and has 3
  mate types.
- `docs/STRUCTURES.md` describes the module set correctly but does not
  distinguish which methods are benchmarked only against theory versus
  independently verified.
- External-tool features (`cad import-step`, `cad edit`, `mesh generate`,
  `vehicle --step`) are hard-failing on this host because `freecadcmd` and
  `gmsh` are not installed; the error messages were not re-run in this
  audit, but the README/AGENTS note names them as external processes.
- `blackbird ui` visual verification is headless/screenshot-probe only; no
  pixel oracle (already documented).

**Q14. What external dependencies does the programme already assume, and
are they present?**
`freecadcmd` (FreeCAD, external process only, GPL/LGPL boundary respected),
`gmsh` (external process, GPL boundary respected), Python 3 for fixtures,
optional `CalculiX`/`ccx` for independent validation. On this host all were
absent. `blackbird-cad` has no linked kernel. The project's do-not-take crate
list bans `occt-sys`, `opencascade-rs`, `fornjot`, and other kernel crates;
the programme must keep exact geometry behind external processes or a
separately built helper executable.

**Q15. What verification/provenance evidence exists for the baseline?**
CI run `51624699571` for code-bearing tip `c100435` finished `success` on
2026-12-24 with all 20 required jobs green (tests on both OS × six groups,
clippy, verify, alpha package on Windows/Linux, release gate summary; gated
mod-lifecycle skipped by design). The 28 structures gates are wired into the
`verify` group `structures`. No geometry-kernel provenance record exists
because no persistent kernel interface exists yet. External-tool behaviour
is untested on this host. **Label of overall baseline: implemented and
automated-test-passed for existing scope; not a CAD kernel; not a professional
CAD/CAE program yet.**

---

## 8. Summary of baseline strengths to preserve

- Honest fail-loud error model (`CadError`, `MeshError`, `MaterialError`,
  `SceneRunError`) with named fields/refusals; no silent unit or geometry
  guess.
- Mandatory mesh validation and validation reports; units are explicit.
- Clean dependency direction (library-first; CLI/UI are adapters).
- External-tool boundary already prototyped for FreeCAD/Gmsh without
  linking GPL/LGPL code.
- Substantial structural FEA core with 28 benchmark gates and documented
  limits.
- Deterministic hashing/receipts/provenance discipline and a working CI gate.
- Multiple mesh formats, glTF PBR reading, parametric vehicle/aircraft
  builders that must keep working.

## 9. Summary of the gap to the programme

The programme asks for a professional parametric CAD modeller with exact
B-rep geometry, persistent document/feature graph with stable topological
naming, a full sketcher, assemblies/mates, a CAD-to-mesh pipeline with
identity, a materials database with per-property provenance and temperature/
stress-strain data, structural/CAE workbenches, failure/safety-factor
postprocessing, exchange formats, and verification benchmarks. The current
repository has mesh geometry, mesh-level features, a 7-constraint point
sketcher, 3 mates, 6 material records, 6 element kinds, 28 structural gates,
and a 6-workspace GUI. The architecture decision and staged plan are in
`GEOMETRY_KERNEL_EVALUATION.md`, `CAD_FEATURE_GAP_MATRIX.md`,
`CAE_INTEGRATION_AUDIT.md`, `MATERIAL_MODEL_AUDIT.md` and
`IMPLEMENTATION_ROADMAP.md`.
