# CAD/CAE Implementation Report

- Date: 2026-12-24
- Base: `272ac81` plus working-tree changes (not committed)
- Toolchain: Rust 1.98.1, Windows MSVC wrapper `scripts/cargo-msvc.ps1`
- External tools used: Python 3.11 + `cadquery-ocp 7.9.3.1` (OCCT) and
  `gmsh 5.0.0`, both through separate child processes. FreeCAD and CalculiX
  were absent and were not executed.

## 1. Files changed

| File | Change |
|---|---|
| `crates/blackbird-cad/src/kernel/protocol.rs` | Additive `bb-geom/1` operations: `ExtrudeProfile`, `Pocket`, `Hole`, `TransformSolid`, `MirrorSolid`, `LinearPatternSolid`; optional `edge_ids` on Fillet/Chamfer and `opening_face_ids` on Shell; capability flags; `KernelFace`, `KernelEdge`, `KernelTopology` and response `topology` with validation |
| `crates/blackbird-cad/src/kernel/occt.rs` (new) | Generated Python OCCT driver: exact solid operations, topology report, STL tessellation, metre-unit STEP read/write |
| `crates/blackbird-cad/src/kernel/external.rs` | `ExternalDriver` selection (FreeCAD/OCCT), `ExternalKernelConfig::occt_python`, `discover_external_kernel()` |
| `crates/blackbird-cad/src/kernel/mod.rs` | Export new types and discovery |
| `crates/blackbird-cad/src/kernel/freecad.rs` | New capability flags declared false (driver does not implement them) |
| `crates/blackbird-cad/src/kernel/mock.rs` | Echo new operations, topology `None` (mock never fakes geometry) |
| `crates/blackbird-cad/src/document.rs` | `CadOperation::PocketAt`, `HoleAt`; `CadDocument.engineering` persistence; `set_engineering_model`; `anchor_kernel_face`; undo snapshot includes engineering; validation |
| `crates/blackbird-cad/src/document_kernel.rs` (new) | `EngineeringModel`, `MeshSettings`, `StructuralSetup`, `AnalysisRecord`; `CadDocument::recompute_exact()`; persistent-name resolution against kernel topology; STEP + tessellation validation and hashing |
| `crates/blackbird-cad/src/lib.rs` | Module/export wiring |
| `crates/blackbird-structures/src/step_mesh.rs` (new) | External Gmsh worker invocation, MSH 2.2 parsing, volume-only Tet4 extraction, surface node sets, face -> surface-group mapping with refuse-on-ambiguity |
| `crates/blackbird-structures/src/workflow.rs` (new) | `run_structural_workflow`: exact CAD -> Gmsh -> material -> BC/load on mapped faces -> solve -> equilibrium gate -> failure/FoS -> results file -> document record |
| `crates/blackbird-structures/src/lib.rs` | Module/export wiring |
| `crates/blackbird-structures/src/postprocess.rs` | Elemental averaging note mentions that nodal averaging is off (fixes pre-existing failing test) |
| `crates/blackbird-cad/tests/kernel_integration.rs` (new) | Real-kernel tests: extrude, pocket+fillet, persistent-name loss, cancellation; explicit skip when no worker |
| `crates/blackbird-structures/tests/exact_workflow.rs` (new) | Full workflow test, failure rollback, unavailable kernel refusal, boolean union/cut/intersect with volume checks |
| `scripts/bb_gmsh_worker.py` (new) | External Gmsh STEP -> MSH worker with per-face physical surface groups |
| `scripts/setup-external-tools.ps1` (new) | Reproducible venv setup for pinned gmsh and cadquery-ocp |
| `.gitignore` | Ignore `/.tools/` |
| `docs/cad/*` | This report, integration audit, validation report, status and limitation updates |

## 2. Features implemented and integrated

- **Document -> exact kernel**: `CadDocument::recompute_exact` executes each
  active feature through `bb-geom/1` and validates: request, response,
  topology presence, `valid == true`, `solid_count > 0`, positive volume, STEP
  file exists, tessellation parses. It never falls back to the preview
  evaluator. On error the document is unchanged and the previous STEP stays.
- **Operations through OCCT**: prism extrude (optionally symmetric), pocket
  (blind/through, from top face), cylindrical hole, boolean union/cut/intersect,
  fillet, chamfer, shell, transform, mirror, linear pattern.
- **Persistent naming**: stored face anchors resolve against kernel faces by
  area, centroid, normal, adjacency and feature id; `Lost` and `Ambiguous`
  outcomes are reported; anchoring is by kernel face id, not list position.
- **Engineering persistence**: material name, mesh settings (Tet4 only),
  fixed faces, force face/direction/magnitude and last analysis record are
  stored in the document, validated and included in document hashing when
  present. Old documents without the field still load.
- **Gmsh volume meshing**: real STEP -> Tet4 volume mesh through an external
  process; surface Tri3 elements are converted to per-face node sets, so the
  solver mesh stays Tet4-only.
- **CAD face -> mesh binding**: matched by area and centre of mass; unmatched
  or equally good duplicate matches are errors.
- **Structural workflow**: resolves fixed/force faces to node sets, distributes
  the force as equivalent nodal loads, loads the material record, runs the
  linear static solver, rejects non-equilibrium, computes failure assessment
  and factor of safety, saves `results.json`, and writes the analysis record.
- **Tooling**: tool setup script; kernel discovery order
  `BLACKBIRD_FREECAD_CMD` -> `freecadcmd` -> `BLACKBIRD_PYTHON` ->
  `.tools/venv` -> `python`, each Python candidate checked with `import OCP`.

## 3. Features still incomplete or not integrated

- Interactive sketcher UI: no mouse drawing, snapping, constraint picking or
  sketch-to-kernel button; sketch solvers exist and work headlessly.
- GUI workspaces: the new workflow is not wired into egui panels; viewport
  contour display of live solver fields was not implemented or verified.
- Selection from the viewport to kernel face/edge ids is not implemented; only
  kernel id selection (protocol/test/library) exists.
- Fillet/chamfer/shell selection UI is absent; default is all edges (fillet,
  chamfer) and no opening faces (shell).
- Curved profiles of lines and circular arcs (and a single full circle) now
  reach the exact kernel as wires (`ExtrudeWire`, `PocketWireAt`; protocol
  `extrude_wire`, `pocket_wire`), with closure/radius/sweep validation in both
  the protocol and the document. Ellipses and splines are still unsupported;
  the pure-Rust preview evaluator refuses curved wires as design-only.
- Revolve, loft, sweep, slot, rib, draft, groove, sphere/cone/torus/wedge in
  `recompute_exact` report named unsupported-operation errors.
- Downstream-only (incremental) recomputation is not implemented.
- Independent solver comparison (CalculiX) was not run.
- Convergence workflow/plot not implemented; only measured element-count and
  result comparison in the test.
- Units module: everything is SI; no cm/mm/m display conversion or
  dimensional-error layer beyond finite/positive validation.
- Face pressure on Tet4 solid boundary is not directly supported by the
  assembler; the workflow applies an equivalent nodal force on the face.
- FreeCAD driver does not implement the new operations; it reports their
  capability flags as false.
- Assembly workspace and mate integration were not changed this phase.

## 4. Tests executed

All commands used the MSVC wrapper and `--offline --locked`.

| Command | Result |
|---|---|
| `test --package blackbird-cad --package blackbird-structures` (with env set) | exit 0: cad 199 lib tests, cad workflow 1, kernel integration 4, step roundtrip 8, structures 145 lib tests, cad_bridge 4, cad_cae_workflow 1, exact_workflow 4; 0 failed, 0 ignored |
| `test --package blackbird-cad --test kernel_integration` | 4 passed |
| `test --package blackbird-structures --test exact_workflow` | 4 passed; measured line in `VALIDATION_REPORT.md` |
| `test --package blackbird-structures --lib verify::` | 1 passed (all phase 0/1 verification gates) |
| `check --workspace --all-targets` | exit 0, no warnings |
| `clippy --workspace --all-targets --offline --locked` | exit 0; one style warning (`needless_late_init`) was fixed with a scoped allow; final rerun produced zero warnings |

Tests skipped by design inside the test binaries when the external tool is
absent: all exact-kernel and Gmsh tests print an explicit `SKIP ...` reason and
return. In this run the external tools were present, so they executed. The
`-- -D warnings` clippy form could not be passed through this PowerShell
wrapper (PowerShell binds `-D`), so clippy was run without the flag and its
output inspected for warnings.

## 5. Performance observations

Not benchmarked. The debug-build exact workflow test (multiple recomputes,
Gmsh meshing at 4 mm and 2.5 mm, two solver runs and dress-up checks) finished
in about 31 s. Each kernel operation spawns a Python process, which dominates
small-operation latency; no optimisation was attempted.

## 6. Known limitations

See `docs/cad/KNOWN_LIMITATIONS.md` for the full list, including tessellation
seam reporting, whole-part recompute, SI-only units, and missing GUI wiring.

## 7. Evidence

- Exact workflow test output (verbatim):
  `exact workflow measured: alu elem=1301 maxU=6.429531e-6 m maxVM=3.585368e6 Pa FoS=140.292; steel elem=1301 maxU=2.260084e-6 m; fine elem=2880 maxU=2.317199e-6 m`
- Kernel integration tests passed 4/4 with real OCCT.
- Workspace check and clippy exit 0 after the final edit.
