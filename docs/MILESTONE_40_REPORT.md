# Milestone 40% — Implementation & Verification Report (Updated for Milestone 2 GUI Integration)

- **Date:** 2026-12-25
- **Base Commit:** `1979a66` (`M1: interactive parametric sketcher`) + local commits `8a48852..5bbc480` + `cad_panel.rs` integration
- **Host:** Windows MSVC (`x86_64-pc-windows-msvc`), Rust `1.98.1`, Intel Core i5-13450HX, RTX 3050 Laptop 6 GB, 24 GB RAM

## 1. What Was Implemented & Integrated

| Phase | Deliverable | File(s) | Status |
|---|---|---|---|
| **0** | Repository audit | `docs/audits/MILESTONE_40_BASELINE.md` | `built` |
| **1** | Interactive 2D sketcher (`SketchEditor` + `SketchViewState`, 20 constraints, LM solver, undo/redo, snapping, H/V inference, exact-wire bridge) | `crates/blackbird-cad/src/sketch_editor.rs`, `crates/blackbird-ui/src/sketch_view.rs` | `built` / tests passing |
| **2** | Parametric L-shaped bracket (`LBracketParams`, `build_l_bracket_document_preview`, `build_l_bracket_document`) + Feature Tree UI (rename/suppress/restore/undo/redo/rebuild) | `crates/blackbird-structures/src/workflow.rs`, `crates/blackbird-ui/src/cad_panel.rs` | `built` / tests passing |
| **3** | Topology selection & persistent naming (`SelectionSet`, `rebind_names_after_rebuild`, `CadTopologySelectionState`, `Resolved`/`Ambiguous`/`Lost`) | `crates/blackbird-cad/src/selection.rs`, `topological_rebind.rs`, `crates/blackbird-ui/src/cad_workspace.rs`, `cad_panel.rs` | `built` / tests passing |
| **4** | Consistent `Tri3` surface traction quadrature (`uniform_face_nodal_forces`) + force/moment equilibrium gates + Sim Setup UI & preflight | `crates/blackbird-structures/src/workflow.rs`, `step_mesh.rs`, `crates/blackbird-ui/src/cad_panel.rs` | `built` / tests passing |
| **5** | Automated 3+ level mesh refinement & convergence orchestration + Richardson extrapolation / GCI (omitted when non-monotonic) + staleness hashes | `crates/blackbird-structures/src/mesh_study.rs`, `crates/blackbird-ui/src/cad_panel.rs` | `built` / tests passing |
| **6** | Interactive **CAD/CAE Bracket Workbench** window wired into `main.rs` (`Model -> CAD/CAE Bracket Workbench…` and `Ctrl+K` Command Palette) with `AnalysisStatus` staleness badges | `crates/blackbird-ui/src/cad_panel.rs`, `workspace.rs`, `main.rs`, `lib.rs` | `built` / tests passing |
| **7** | Reproducible L-bracket example bundle (matched against `LBracketParams::default()`) | `examples/structural/l_bracket/{l_bracket_params,engineering_setup,mesh_study_config}.json`, `README.md` | `built` |

## 2. Measured Test Results (Dell Windows MSVC Host)

| Command | Result |
|---|---|
| `blackbird-cad` lib tests | **225 passed, 0 failed** |
| `blackbird-structures` lib tests | **158 passed, 0 failed** |
| `blackbird-ui` `cad_panel::` | **3 passed, 0 failed** |
| `blackbird-ui` `cad_workspace::` + `workspace::` | **15 passed, 0 failed** |
| `blackbird-ui` `sketch_view::` | **3 passed, 0 failed** |
| `blackbird-ui` bin `dispatch_switches_workspace_opens_palette_and_resets_layout` | **1 passed, 0 failed** |

## 3. Honest Gaps & Remaining Blockers

- **External tools absent on this host**: `.tools\venv`, Python `cadquery-ocp`, `gmsh`, `freecadcmd`, and CalculiX (`ccx`) are not installed right now. Exact-kernel recompute, Gmsh meshing, and CalculiX comparisons remain unverified here (`SKIP` rather than mocked).
- **Accuracy gates**: **S2**, **S3**, and **S4** remain **RED** (unchanged).
- **Maturity assessment (honest)**: Code architecture and interactive GUI integration are substantially further along, but **40% product maturity cannot be claimed as fully verified** until a real host with `cadquery-ocp`, `gmsh`, and `ccx` runs the end-to-end L-bracket + 3-level convergence study and interactive pixel verification screenshots are captured.
- **GitHub push**: Last `git pull --rebase` hit a transient `Recv failure: Connection was reset`; retry once connectivity recovers.


## Addendum — 2026-12-25 Linux VM external-tool proof

Installed the pinned external tools on Linux (`scripts/setup-external-tools.sh`,
gmsh 5.0.0 + cadquery-ocp 7.9.3.1; headless gmsh needed a 1-symbol
`libGLU.so.1` stub, GUI not opened) and ran the real end-to-end test — no
mocks, no SKIP:

```text
cargo test -p blackbird-structures --test exact_workflow -- --nocapture
4 passed; exact workflow measured: alu elem=1301 maxU=6.395337e-6 m
maxVM=3.585488e6 Pa FoS=140.288; steel elem=1301 maxU=2.247990e-6 m;
fine elem=2880 maxU=2.301516e-6 m
```

So exact OCCT recompute → STEP → Gmsh volume mesh → face loads/BCs → solve →
finer-mesh comparison is now run-proven on Linux, not only designed. Still
missing for a verified 40% claim: CalculiX (`ccx`) independent comparison,
3-level mesh-study run recorded end-to-end, interactive GUI screenshots /
pixel verification, and teammate alpha run. S2/S3/S4 remain RED.

### Addendum — 3-level mesh study recorded run (2026-12-25)

A recorded real 3-level mesh convergence study test now exists:
`exact_plate_three_level_mesh_study` in
`crates/blackbird-structures/tests/exact_workflow.rs`. It builds the same
exact plate-with-hole document as `exact_bracket_workflow_end_to_end`
(80x40x10 mm plate, 10 mm hole, persistent `fixed_end`/`load_end` anchors,
Al 7075-T6, 120 N -Y face load) and calls `run_mesh_study` with 3 levels
(initial size 6 mm, refinement factor 1.5, `tet4`), asserting strictly
increasing element counts, strictly decreasing mesh sizes, finite positive
peak displacement/stress and force residual < 1e-3 N per level,
`mesh_study.json` written, schema version, and restoration of the original
engineering-model mesh size. Convergence status and Richardson/GCI are
reported as measured, not asserted. Like the other exact tests it skips with
an explicit reason when the exact kernel or Gmsh Python is unavailable; it
never substitutes a mock.

Run it with:

```text
cargo test -p blackbird-structures --test exact_workflow exact_plate_three_level_mesh_study -- --nocapture
```

Recorded run 2026-12-25 on Linux (pinned gmsh 5.0.0 + cadquery-ocp
7.9.3.1, real tools, no SKIP/mock), 1 passed in 30.60 s:

```text
level_0_6.00mm: elements=714  maxU=6.171865e-6 m maxVM=2.978640e6 Pa force_residual=3.497712e-12 N
level_1_4.00mm: elements=1301 maxU=6.395337e-6 m maxVM=3.585488e6 Pa force_residual=3.186148e-11 N
level_2_2.67mm: elements=2880 maxU=6.555564e-6 m maxVM=3.590846e6 Pa force_residual=4.527209e-11 N
overall_status=NotConverged displacement_status=NotConverged stress_status=Converged
richardson displacement: extrapolated=6.961496e-6 m observed_order=1.2560 gci_fine=7.7402%
richardson stress: omitted (non-monotonic)
```

Honest read: peak stress is converged at these levels (level 1 to 2 change
~0.15%), peak displacement is **not** yet within the 2% tolerance (level 1
to 2 change ~2.5%, GCI fine 7.74%) — a finer level is needed before calling
displacement converged. 40% maturity is **not** claimed as verified. Still
missing: CalculiX (`ccx`) independent comparison, interactive GUI
screenshots / pixel verification, and teammate alpha run. S2/S3/S4 remain
RED.

### Addendum — CalculiX independent comparison recorded run (2026-12-25)

A recorded real CalculiX comparison test now exists:
`exact_plate_calculix_independent_comparison` in
`crates/blackbird-structures/tests/exact_workflow.rs`, backed by the new
`crates/blackbird-structures/src/calculix.rs` (deck writer, external `ccx`
runner, `.dat` parser; CalculiX stays an external process, nothing linked).
It runs the same exact plate-with-hole workflow (80x40x10 mm plate, 10 mm
hole, persistent `fixed_end`/`load_end` anchors, Al 7075-T6, 4 mm Tet4
mesh, 120 N -Y face load), exports the exact scene that was solved (same
mesh, fixed-face nodes, face-load nodal forces, isotropic E/nu) as a C3D4
deck, solves it with real CalculiX, and compares peak displacement, peak
von Mises, worst per-node displacement, equilibrium and reactions. Scene
features the deck cannot represent (other element kinds, beam/face/aero/
gravity/centrifugal loads, point moments, rotational DOFs, missing
isotropic elastic data) are refused by name, never dropped. Like the other
exact tests it skips with an explicit reason when the exact kernel, Gmsh
Python, or `ccx` is unavailable; it never substitutes a mock.

Reproduce with a CalculiX install (recorded run: CalculiX 2.24):

```text
BLACKBIRD_CCX=/path/to/ccx cargo test -p blackbird-structures --test exact_workflow exact_plate_calculix_independent_comparison -- --nocapture
```

(`ccx` on `PATH` also works; `BLACKBIRD_CCX` takes precedence and a wrong
value fails by name rather than falling back.)

Recorded run 2026-12-25 on Linux (pinned gmsh 5.0.0 + cadquery-ocp
7.9.3.1, CalculiX 2.24, real tools, no SKIP/mock), 1 passed in 18.01 s:

```text
elements=1301 nodes=433
Blackbird maxU=6.395337e-6 m maxVM=3.585488e6 Pa
ccx       maxU=6.395337e-6 m maxVM=3.585488e6 Pa
rel diff: displacement 1.916e-8, von Mises 5.153e-8, worst node 1.076e-7
ccx force sum=[1.0e-6, 1.5e-5, -6.0e-6] N (equilibrium residual)
ccx reaction=[1.0e-6, 120.000011, -6.0e-6] N vs Blackbird [~0, 120.0, ~0] N
```

Honest read: same mesh/BCs/loads and both solvers constant-strain
Tet4/C3D4 linear elasticity, so agreement at the ~7-significant-digit
precision of the ccx `.dat` output (relative differences ~1e-8) is the
expected result if the deck faithfully carries the scene — and it does.
This validates the workflow's scene assembly and linear solve against an
independent solver; it does not validate mesh adequacy (displacement
mesh-convergence remains **NotConverged** per the 3-level study above) or
the Hex8 formulation (ccx `C3D8` differs from Blackbird's full-integration
Hex8; only Tet4 was compared). 40% maturity is **not** claimed as
verified. Still missing: interactive GUI screenshots / pixel verification
and teammate alpha run. S2/S3/S4 remain RED.

### Addendum — 4-level mesh study recorded run (2026-12-26)

The recorded mesh-study test was extended from 3 to 4 levels and renamed
`exact_plate_four_level_mesh_study` (same exact plate-with-hole document,
Al 7075-T6, 120 N -Y face load, `tet4`, initial size 6 mm, refinement
factor 1.5, so levels are 6 / 4 / 2.67 / 1.78 mm). The fourth, finer level
was added because the 3-level run above left peak displacement
NotConverged. Tolerances are unchanged (displacement 2%, stress 5%); the
test still reports convergence status as measured and does not assert
that the study converged. The 3-level addendum above is the historical
record; its reproduce command now names a renamed test.

Run it with:

```text
cargo test -p blackbird-structures --test exact_workflow exact_plate_four_level_mesh_study -- --nocapture
```

Recorded run 2026-12-26 on Linux (pinned gmsh 5.0.0 + cadquery-ocp
7.9.3.1, real tools, no SKIP/mock), 1 passed in 41.37 s:

```text
level_0_6.00mm: elements=714  nodes=262  maxU=6.171865e-6 m maxVM=2.978640e6 Pa force_residual=3.497712e-12 N moment_residual=1.602512e-13 N m
level_1_4.00mm: elements=1301 nodes=433  maxU=6.395337e-6 m maxVM=3.585488e6 Pa force_residual=3.186148e-11 N moment_residual=2.132249e-12 N m
level_2_2.67mm: elements=2880 nodes=869  maxU=6.555564e-6 m maxVM=3.590846e6 Pa force_residual=4.527209e-11 N moment_residual=2.866636e-12 N m
level_3_1.78mm: elements=8560 nodes=2215 maxU=6.668182e-6 m maxVM=3.926365e6 Pa force_residual=1.396254e-10 N moment_residual=8.978943e-12 N m
overall_status=NotConverged displacement_status=NotConverged stress_status=NotConverged
finest-pair change: displacement=1.6889% (tol 2.0%) stress=8.5453% (tol 5.0%)
richardson displacement: extrapolated=6.934573e-6 m observed_order=0.9711 gci_fine=4.9937%
richardson stress: omitted (non-monotonic)
```

Honest read: the displacement *change* gap is closed — the finest-pair
peak-displacement change fell from ~2.44% (2.67 mm level) to 1.6889%,
inside the unchanged 2% tolerance, with monotonically shrinking
increments. That is not the same as a converged study. Peak von Mises
stress, which looked settled at the 2.67 mm level (~0.15% change),
jumped 8.5453% at the 1.78 mm level (3.590846e6 -> 3.926365e6 Pa),
outside the 5% stress tolerance, so `stress_status` and
`overall_status` are **NotConverged**; the stress Richardson/GCI is
omitted because the stress increments do not shrink monotonically
(consistent with the finer mesh resolving a stress concentration the
coarser levels under-resolved; the peak location is not recorded per
level, so that mechanism is a hypothesis, not a measurement).
In the recorded run above `displacement_status` also read NotConverged:
as then implemented, `assess_convergence` judged *both* displacement and
stress changes (and both sequences' settledness) against the single
criterion it was given, so the displacement report at 2% also failed on
the 8.5453% stress change. That semantics has since been fixed:
`ConvergenceReport` now carries per-quantity `displacement_status` /
`stress_status` (each judging only its own change and settledness at the
report's criterion), the overall `status` still requires both, and a mesh
study's `overall_status` combines the displacement verdict at the
displacement tolerance with the stress verdict at the stress tolerance.
Re-evaluating the recorded numbers under the new semantics (not a new
run): `displacement_status` would read Converged (1.6889% inside 2%,
increments shrinking), `stress_status` NotConverged, and the overall
verdict remains NotConverged because of stress.
Displacement uncertainty is also not yet small: Richardson extrapolated
peak displacement is 6.934573e-6 m with GCI fine 4.9937%, above the 2%
tolerance, so a further finer level (and a recorded peak-stress
location) is needed before calling either quantity converged. 40%
maturity is **not** claimed as verified. Still missing: interactive GUI
screenshots / pixel verification and teammate alpha run. S2/S3/S4 remain
RED. Module counts unchanged (58 DONE / 11 PARTIAL / 9 MISSING).
