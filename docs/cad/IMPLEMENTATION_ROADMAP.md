# CAD/CAE Programme — Implementation Roadmap

- Date: 2026-12-24
- Baseline: `44c835c` (`main`)
- Source plan: "BLACKBIRD — PROFESSIONAL CAD / 3D MODELLING / INTEGRATED CAE
  ENGINEERING PROGRAM" (Parts 0–19, Milestones 0–9)
- Rule 15 of the plan: **no commit, push or publish without explicit user
  permission.** No file added by this programme has been committed.

This roadmap translates the programme's milestones into concrete,
dependency-ordered work packages that fit the existing workspace. Milestone 0
is complete (this audit set); Milestones 1–9 are **implemented in additive
modules and measured on the Dell host as recorded in
`VERIFICATION_STATUS.md`** — except where an item depends on external tools
(`freecadcmd`, `gmsh`, `ccx`) absent from this host, or on UI panel wiring
not performed in this pass. Nothing is claimed `release-ready` or at
SolidWorks/CATIA/ANSYS parity. Each milestone must end with a measured
report before the next begins, per the plan's reporting protocol.

### Measured status (2026-12-24, uncommitted worktree on base `44c835c`)

| Milestone | State | Label |
|---|---|---|
| M0 audits/ADR | six docs under `docs/cad/` | written |
| M1 kernel interface + external FreeCAD worker + mock | `blackbird-cad::kernel/*`; 35 kernel tests pass; real-tool smoke skipped (tool absent) | `automated-test-passed` (mock); external backend `compiled`, not run |
| M2 document, feature graph, topological naming, sketcher | `document.rs`, `sketch_advanced.rs` | `automated-test-passed` |
| M3 assemblies/mates | `assembly_document.rs` (10 tests) | `automated-test-passed` |
| M4 CAD→mesh pipeline | `mesh_pipeline.rs` (8 tests); real Gmsh execution not run | `automated-test-passed` (policy/identity/quality); Gmsh path `compiled` |
| M5 CAE expansion | `failure.rs`, `dof_estimator.rs`, `postprocess.rs` in `blackbird-structures` | `automated-test-passed` |
| M6 material schema extension | `material_v2.rs` (`bb-material-ext/1`) | `automated-test-passed` (schema); Workbench egui panel not wired |
| M7 exchange/persistence | `exchange.rs` (2 tests) | `automated-test-passed` (report/persistence); exact STEP import/export remains external-kernel gated |
| M8 UI workspace model | `blackbird-ui::cad_workspace` (2 tests) | `implemented` (headless model); egui panels/probes not wired |
| M9 verification/release | `VERIFICATION_STATUS.md` | `automated-test-passed` for implemented modules; full benchmarks/timings/CI not completed; `release-ready` NOT claimed |

Measured commands: `blackbird-cad` 197 lib + 8 integration passed, clippy
`-D warnings` clean; `blackbird-structures` 143 lib + 4 integration passed,
clippy clean; `blackbird-ui --lib cad_workspace::` 2 passed, clippy clean.

---

## Milestone 0 — Audits and architecture decision (DONE)

| Deliverable | File | State |
|---|---|---|
| Repository baseline audit + answers to the 15 audit questions | `docs/cad/BASELINE_AUDIT.md` | written |
| Geometry kernel evaluation and ADR | `docs/cad/GEOMETRY_KERNEL_EVALUATION.md` | written (proposed decision: backend-neutral kernel interface + external FreeCAD process; OCCT helper as fallback; Gmsh for volume meshing) |
| CAD feature gap matrix | `docs/cad/CAD_FEATURE_GAP_MATRIX.md` | written |
| CAE integration audit | `docs/cad/CAE_INTEGRATION_AUDIT.md` | written |
| Material model audit | `docs/cad/MATERIAL_MODEL_AUDIT.md` | written |
| Implementation roadmap | `docs/cad/IMPLEMENTATION_ROADMAP.md` | this file |

Evidence limits stated in the audits: no code changed; external tools
(`freecadcmd`, `gmsh`, `CalculiX`/`ccx`) are **not installed on the audit
host**, so no external-tool behaviour was executed during Milestone 0. CI
status for the code-bearing tip `c100435` is recorded green; `44c835c` is
docs-only.

---

## Coordination constraints for every milestone

1. **Preserve existing behaviour**: CFD solvers, structures, rigid bodies,
   aircraft/vehicle builders, persistence, extensions, MCP, daemon, remote
   worker, CLI JSON shapes and existing gate hashes must not regress.
   Additive changes only unless a plan item explicitly replaces something.
2. **Language/stack**: Rust in existing crates; no new kernel crate
   dependencies without licence review and the do-not-take list check.
   GPL/LGPL tools stay external processes only (never link/vendor/copy).
3. **Honest labels**: use `design-only` / `prototype` / `implemented` /
   `compiled` / `automated-test-passed` / `independently-verified` /
   `release-ready`; distinguish test evidence from design claims; never
   fabricate material values or test results; do not claim SolidWorks/CATIA/
   ANSYS parity.
4. **Fail loudly**: no silent geometry downgrade (B-rep→mesh), no dropped
   unsupported faces/materials, no extrapolated property tables, no guessed
   units, no fabricated numbers. Missing external tools must error with
   actionable install guidance.
5. **Preserve source geometry on edits**; maintain provenance (kernel name/
   version, hashes, document/feature IDs, material sources).
6. **Units**: SI metres/radians/Pa internally; units explicit at boundaries.
7. **Performance targets**: operations that can be slow (kernel calls,
   meshing, solves) must be cancellable and not block the UI thread once a
   UI exists; memory/DOF estimates before large allocation.
8. **Testing**: unit tests for protocol/geometry validation with a mock
   backend; real-tool integration tests gated on tool availability and
   clearly labelled; extend the existing `verify` gate groups additively.
   Never weaken existing tests/gates.
9. **Docs**: update `AGENTS.md` and relevant docs when commands, limits or
   statuses change. Do not silently change existing doc claims without
   correcting them.
10. **Windows/Linux**: build via the Windows MSVC wrapper; keep Linux CI
    green; use LF endings for `.rs` and docs, CRLF for `.ps1`.

### Prerequisite for Milestones 1–4 execution

Install FreeCAD (providing `freecadcmd`) and Gmsh 4.12.1 on the development
host (and/or add a CI job image that has them). Until installed, Milestone 1
code can be built and mock-tested, but real geometry execution cannot be
claimed. No download/install was attempted in Milestone 0.

---

## Milestone 1 — Exact geometry foundation (kernel interface + FreeCAD backend)

**Goal:** a replaceable, backend-neutral geometry kernel interface, versioned
JSON protocol, external FreeCAD backend, health/capability probe, temp-dir
isolation, timeout/cancel, output validation, and tessellation cache — with
no existing behaviour changed.

Planned files:

- `crates/blackbird-cad/src/kernel/mod.rs` — `GeometryKernel` trait,
  `KernelInfo`, `KernelCapabilities`, operation enums/trait methods
  (`capabilities`, `health`, `make_primitive`, `extrude_sketch`, `revolve`,
  `boolean`, `fillet`, `chamfer`, `shell`, `tessellate`, `step_import`,
  `step_export`, `measure`; subset as needed for this milestone).
- `kernel/protocol.rs` — `"protocol": "bb-geom/1"` request/response serde
  types, limits, errors.
- `kernel/error.rs` — `KernelError` with `Unavailable { executable, hint }`,
  `Unsupported { operation, detail }`, `Timeout`, `Cancelled`,
  `InvalidOutput`, `Protocol`, `Backend`.
- `kernel/external.rs` — process runner: temp dir per request, cleanup,
  timeout, cancellation token, output size limits, validation of any returned
  mesh using existing `ValidatedMesh` rules; record backend version/provenance.
- `kernel/freecad.rs` — capability probe and generated Python scripts for the
  FreeCAD backend; structured parameter file; fixed script templates.
- `kernel/mock.rs` — deterministic test backend (no external tools) to test
  protocol, errors, timeout/cancel and validation paths.

Tests:

- Protocol serde round-trip, unknown-field refusal, schema version refusal.
- Mock backend: success, `Unsupported`, `Timeout`, cancellation, oversized
  output, invalid tessellation (non-watertight/degenerate) refused by name.
- Missing executable produces `Unavailable` naming the executable and hint.
- Tool-gated tests: when `freecadcmd` is present, create box/cylinder, boolean,
  tessellate and validate; skipped with an explicit skip record otherwise.
- Existing workspace tests/clippy unaffected.

Exit criteria: commands work on mock backend; real-tool tests either pass on a
tool-present host or are explicitly skipped/marked unverified; no new Cargo
dependencies; `cargo test -p blackbird-cad` green; docs updated.

---

## Milestone 2 — Parametric document, feature graph, topological naming, sketcher

**Goal:** a true parametric CAD document backed by the kernel.

Planned:

- `blackbird-cad::document` (or `cad::doc`): persistent `Document`, `Part`,
  `Body`, `Component`, `Feature`, `Sketch`, `Datum`, `ShapeRef`,
  `Tessellation`, `MaterialRef`, `SimEntityRef`; stable UUIDs; versioned JSON
  serialization; document hash; recompute engine with dependency graph,
  rollback state, suppress/delete, undo/redo on the document layer (not UI).
- **Persistent topological naming**: naming layer stores geometric anchors
  (e.g. adjacent-face signatures, curve/surface parameters, feature history
  references) so a face/edge keeps its identity across rebuilds; never
  expose raw kernel indices as stable IDs. Unknown anchor resolution must
  fail loudly or report "topology changed" — never silently bind to a
  different face.
- **Sketcher upgrade**: entities for point/line/arc/circle/ellipse/spline
  (as available through kernel), construction geometry, ~20 constraints
  (coincident, horizontal, vertical, parallel, perpendicular, tangent,
  concentric, equal, symmetric, midpoint, point-on-line/curve, distance
  X/Y/aligned, radius, diameter, angle, fixed, collinear, equal-radius,
  etc.), over/under-constrained diagnostics, DOF reporting, validation of
  sketch loops (closed profile, hole classification).
- Core features (~30 where the kernel supports them): extrude (blind/
  symmetric/up-to), revolve, sweep, loft, cut/pocket, hole, fillet, chamfer,
  shell, draft, rib, groove, slot, mirror, linear/circular pattern, boolean
  union/cut/intersect, transform/scale, primitives (box/cylinder/sphere/
  cone/torus/wedge), datum planes/axes/points; advanced surface features
  (extrude/revolve/sweep/loft surface, trim/extend/offset/fill/knit/sew)
  only when properly supported, otherwise refuse by name with `design-only`
  status in docs.
- Tessellation cache keyed by shape identity + tolerance; display mesh must
  never be written back as the source shape (mesh vs B-rep distinction).

Exit criteria: document round-trip preserves IDs/hashes; recompute produces
expected geometry; naming survives documented edits and reports changes;
sketch solver tests for all constraints/over/under-constrained cases; feature
gates on tool-present host; existing mesh feature tree left working
(additive deprecation path documented, not removed).

---

## Milestone 3 — Assemblies and mates

**Goal:** professional assembly document and mate solver.

Planned:

- Assembly hierarchy: components, instances, subassemblies, transforms,
  grounding, BOM-ready naming/metadata; exact B-rep mass/volume/inertia where
  available (mesh volume only as a labelled fallback, never silently).
- ~14 mate types: coincident, concentric, distance, parallel, perpendicular,
  tangent, angle, fixed/grounded, symmetry, width, gear, rack-and-pinion,
  screw, universal/cardan (or the plan's list as specified), with limits
  where applicable.
- Mate solver with DOF reporting, over-constrained detection, interference
  checks on B-rep (existing `mates.rs` interference as reference).
- Exploded views (display transforms only, not saved as geometry unless
  explicitly stated).
- Exchange through STEP assemblies (as supported by backend) and GLB
  display export; metadata preserved where format allows.

Exit criteria: assembly round-trip, mate constraints solved on test fixtures,
interference/DOF reports, no regressions in aircraft assembly/vehicle paths.

---

## Milestone 4 — CAD-to-mesh pipeline and traceability

**Goal:** exact shape → named faces/edges → volume/surface mesh with identity
preserved and Gmsh support.

Planned:

- Meshing interface: define mesh policy (element family, size fields, order,
  local refinements) over document shapes; call Gmsh external process (msh2
  today; add other formats only if parsed/validated) or in-tree generators.
- Element support matrix: only elements the structural solver actually has
  formulations for (`Bar2`, `Beam2`, `Tri3`, `Quad4`, `Tet4`, `Hex8` today);
  adding `Tet10`/`Hex20`/wedge/pyramid/shell requires matching solver
  formulations and tests — otherwise refuse by name.
- **CAD→mesh identity**: tag mesh boundary faces/nodes with persistent CAD
  face/edge IDs; round-trip in mesh artifacts; material/BC selection by named
  face resolves through these IDs.
- Mesh quality metrics (aspect ratio, Jacobian/volume, skewness for supported
  types; define formulas and thresholds) and quality report; mesh inspection
  data for UI/CLI.
- Simulation entity map: named selections and material assignments resolved
  to document faces/parts, carried to solver scene; unattached entities
  reported by name.

Exit criteria: meshing test fixtures produce valid meshes with exact face
identity; unsupported element requests refused; quality report tested;
existing `mesh generate/info/validate` behaviour preserved.

---

## Milestone 5 — Structural analysis expansion, failure/safety factor, postprocessor

**Goal:** close the CAE gaps of `CAE_INTEGRATION_AUDIT.md`.

Planned:

- Solver couplings for new material models (temperature-dependent elastic/
  thermal, multilinear isotropic/kinematic plasticity, stress–strain curves)
  where implemented and verified; explicitly refuse unimplemented laws.
- Failure & safety-factor engine: von Mises yield FoS, brittle criteria
  (max principal stress / Mohr–Coulomb where specified), composite criteria
  (existing Max Stress/Max Strain/Tsai-Wu/Hashin 2D plus any newly
  verified), display bands vs acceptance policy separated and labelled;
  every allowable traces to a material property with provenance.
- Contact expansion (within verified scope) and clear refusal for
  unimplemented contact; do not advertise general contact until tested.
- Results/postprocessor: deformation scale controls, averaging transparency
  (nodal vs element, extrapolation policy), probe, safety-factor bands,
  consistent CLI JSON and UI display from the same result model.
- Performance: DOF/memory estimator with named refusal, cancellable
  structural runs using existing `CancelToken` plumbing, background
  execution path through daemon without blocking UI.
- Independent verification where a second solver/analytical reference is
  available; otherwise label in-repo benchmark-only.

Exit criteria: new gates automated-test-passed; existing 28 gates still
pass; any independent comparison recorded with tool/version; no headline
presented beyond evidence.

---

## Milestone 6 — Engineering material database and Material Workbench

**Goal:** the plan's material model.

Planned:

- Schema evolution (keep loading schema `0.1.0`): per-property provenance
  objects (source citation, standard/table, notes, optional uncertainty),
  category schema, optional temperature tables, optional stress–strain curves,
  plastic hardening/fracture/thermal data.
- Loader/validator refuses unknown/invalid fields by name; temperature
  lookup interpolates only inside table range and refuses extrapolation;
  missing reference temperature refuses shift; curves provide engineering↔
  true/plastic conversion with documented assumptions.
- Broaden DB with cited materials across metals/composites/polymers only with
  real sources; no fabricated entries. Validate every record.
- Material Workbench UI: search/filter by category, show physical vs
  appearance separation, provenance, units, curves, temperature tables,
  validation state; no simulation logic in UI.
- Wire new fields into constitutive paths and receipts (material hash/
  schema provenance).

Exit criteria: schema round-trip/migration tests; temperature extrapolation
refusal test; curve conversion identities; material validation over all
records; Workbench renders and is covered by existing UI probe style.

---

## Milestone 7 — Formats, exchange and persistence

**Goal:** professional exchange as supported by the chosen kernel backend.

Planned:

- STEP AP242/AP214/AP203 exact import/export through kernel (native
  tessellated writer retained only as legacy path, clearly labelled); IGES
  if backend supports it and tests validate.
- STL/OBJ/3MF/GLB display/tessellation export; MSH v2 (and more only if
  parsed/validated); VTU/VTK result export documented; no silent unit
  conversion.
- Preserve names/colours/materials/assembly structure where format supports;
  record what was dropped in the import/export report.
- Project/document persistence: atomic save/recovery pattern reused for CAD
  documents; backups; versioned schema and migration; provenance hash.

Exit criteria: fixture round-trips for every supported format with explicit
supported/lost metadata list; corrupt file refused by name; existing scene
hashes unchanged.

---

## Milestone 8 — UI workspaces and workflows

**Goal:** bring the new capabilities to the GUI without moving logic into it.

Planned workspaces (additive, keeping existing Model/Mesh/Setup/Solve/
Results/Agent): Part Design (sketch + feature tree + document outliner),
Surface Design, Assembly (tree, mates, DOF, interference, explode), Materials
(Workbench), Simulation Setup (CAD tree → material → BC/load → mesh policy),
Structural Results (deformation, contours, probe, bands, receipt),
Mesh Inspection (quality, face identity, selections).
Workflows A–E from the plan as guided paths once underlying features exist.
All actions call library/CLI-equivalent APIs; no solver logic in UI; every
workspace reachable headlessly where practical and covered by probes/tests.

Exit criteria: probes/screenshots per existing UI evidence pattern (no pixel
oracle claim); workspace state round-trips; no UI thread block for long
kernel/mesh/solve operations (background handles + cancel).

---

## Milestone 9 — Verification, performance, hardening, release readiness

**Goal:** measured evidence for the whole programme.

Planned:

- Verification benchmark suite: all 13 plan benchmarks that apply plus mesh
  convergence studies, independent comparisons (e.g. CalculiX where
  installed, analytical where available), with tolerance and provenance.
- Performance: large-model timings and memory measurements on the Dell host;
  document measured numbers (and `null` where unmeasured, never fabricated).
- Security/robustness: malformed protocol/STEP/mesh/material fuzzing cases,
  path handling, process limits; no silent acceptance.
- Docs: final status matrix with plan labels per feature, known limitations
  (e.g. no SolidWorks parity), install requirements for FreeCAD/Gmsh.
- Release packaging consideration: kernel external-tool prerequisites in
  alpha quickstart; optional CI tool-present job if available.

Exit criteria: full `verify` + CI green including new gates; status report
with honest labels; user approval for any commit/push (rule 15).

---

## Milestone dependency chain

```text
M0 audits/ADR (done)
  └─ M1 kernel interface + FreeCAD backend + mock
       ├─ M2 document/feature graph/naming/sketcher
       │    ├─ M3 assemblies/mates
       │    └─ M4 CAD→mesh identity + Gmsh
       │         └─ M5 CAE expansion + failure/safety/post
       │              └─ M6 materials DB + Workbench (can start after M1/M2 in parallel on schema)
       ├─ M7 formats/exchange (depends on M1, M3)
       └─ M8 UI workspaces (depends on M2–M6 features as they land)
            └─ M9 verification/release (after all)
```

---

## Reporting protocol at the end of each milestone

1. State what was implemented (files/commands/APIs) and what did not change.
2. List checks actually run on this host with results (unit tests, clippy,
   `verify`, manual/CLI probes) and explicitly state what could not be run
   (e.g. FreeCAD/Gmsh absent) — never infer.
3. Give honest status labels per feature and update the gap matrix/roadmap.
4. Name remaining risks/limitations and the proposed next milestone.
5. **Do not commit, push or publish** without explicit user permission
   (plan rule 15); if permission is granted, follow the repository's commit
   conventions and leave unrelated untracked files untouched.

## Immediate next step

Milestones 1–9 additive modules are implemented and measured as above; see
`VERIFICATION_STATUS.md` for the measured matrix, honest limitations and
re-run commands. Remaining work is not more scaffolding but verification and
wiring:

1. Install FreeCAD (`freecadcmd`), Gmsh 4.12.1 and CalculiX (`ccx`) on a
   host and run the tool-gated tests (M1 external backend, M4 Gmsh, M7 exact
   STEP round-trip, M5 independent comparison); until then those paths stay
   `compiled` / `not run-proven`.
2. Wire M8 workspace descriptors into real egui panels and add the usual
   probe screenshots (no pixel oracle claimed).
3. Wire the M6 material extension into the Material Workbench UI.
4. Run the broader M9 benchmark/timing/security passes and the full
   `verify` + CI on a committed tree.
5. Rule 15: **await explicit user permission before any commit, push or
   publish.**
