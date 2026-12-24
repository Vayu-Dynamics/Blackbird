# CAE Integration Audit

- Date: 2026-12-24
- Baseline: `44c835c` (`main`)
- Scope: how the existing structural-analysis stack (`blackbird-structures`,
  `blackbird-ui`, CLI) integrates with CAD geometry, meshes, materials,
  loads/BCs, solver methods, results and verification — and what the
  programme (Parts 8–13) still requires.

**Evidence basis.** Source inspection at `44c835c` plus the recorded green CI
run for `c100435` (structures verify group passed). `CalculiX` / `ccx` is not
installed on this host, so no independent-solver comparison was run in this
audit.

---

## 1. Element types and mesh pipeline

| Item | Current state | Status |
|---|---|---|
| Element kinds | `ElementKind` = `Bar2`, `Beam2`, `Tri3`, `Quad4`, `Tet4`, `Hex8` (linear only) | implemented |
| Quadratic elements (`Tet10`, `Hex20`) | Absent | design-only |
| Wedge (`Prism6`) / pyramid (`Pyramid5`) | Absent | design-only |
| Dedicated shell element kind | Absent; `Tri3`/`Quad4` used as 2D/shell surfaces in relevant recovery paths (`tri3_shell_recover_stress` referenced in `recover.rs`) | prototype / gap for a general shell formulation |
| Beam sections | `SectionConfig`; beam/bar recovery present | implemented |
| Mesh validation | `StructMesh`, `MeshValidationReport`, `ElementKind::expected_node_count`, node/element ids, `MeshError` | implemented |
| In-tree volume meshing | `generate_volume_mesh(surface, h)` / `generate_volume_mesh_from_file` in `volmesh.rs` | implemented |
| Gmsh `.msh` v2 | `parse_gmsh_msh2`, `load_gmsh_msh2`, `generate_box_geo`, `generate_mesh`, `MeshReceipt`, `physical_groups_of`, `verify_physical_groups`; Gmsh **not on PATH** here; pinned `GMSH_PINNED_VERSION = 4.12.1` | implemented; runtime not re-tested here |
| CAD→mesh identity | Only physical-group names in receipt; no CAD face/edge IDs on nodes/elements/faces | design-only |

**Gap:** plan requires Gmsh volume meshing with Tet4/Tet10/Hex8/Hex20/wedge/
pyramid/shell/beam where supported by the solver, quality metrics, and
CAD→mesh identity. Current solver supports **six linear kinds only**, so the
mesh pipeline must refuse unsupported element requests by name and quality
metrics beyond validation need to be specified.

## 2. Analysis methods present

| Analysis | Implementation | Verification gate(s) | Status |
|---|---|---|---|
| Linear static (truss/beam/2D/3D) | `solve.rs`, `assemble.rs`, `recover.rs`, `element.rs`; `StructAnalysisKind::{TrussLinearStatic, LinearStatic}`; `faer` direct/iterative | ten-bar truss, cantilever beam, simply supported beam, plate with hole, Lamé cylinder, solid patch test, cantilever sizing and VTK | implemented / automated-test-passed |
| Modal | `thermal.rs::run_modal_analysis`, `ModalResult`; `struct modal` | cantilever modal modes | implemented / automated-test-passed |
| Thermal | `thermal.rs`; `TemperatureBc`, `ConvectionBc`, `RadiationBc`, `ThermalScene`, `ThermalResult`, `run_thermal_analysis`, `run_bar_thermal_stress`; `struct thermal` | free bar thermal expansion, constrained bar thermal stress, steady 1D conduction | implemented / automated-test-passed |
| Buckling | `buckling.rs`; `struct buckling` | Euler column, plate buckling | implemented / automated-test-passed |
| Fatigue | `fatigue.rs` S–N life; `struct fatigue` | fatigue S–N life | implemented / automated-test-passed |
| Fracture | `fracture.rs` centre-crack K_I; `struct fracture` | fracture centre-crack K_I | implemented / automated-test-passed |
| Nonlinear | `nonlinear.rs`: 1D bilinear isotropic hardening (von Mises return mapping), Neo-Hookean uniaxial, large-deflection cantilever, node-to-surface Coulomb penalty contact; `struct nonlinear` | large-deflection cantilever, elastic-perfectly-plastic bar, Neo-Hookean uniaxial | implemented / automated-test-passed |
| Explicit / particles | `explicit.rs`, `particles.rs`; `struct explicit --problem taylor|drop` | sphere-drop Hertz, Taylor impact rod, DEM wall contact, DPM Stokes trajectory | implemented / automated-test-passed |
| Composite (CLT, 2D) | `composites.rs`: `PlySpec`, `PlyResult`, `LaminateResult`, `analyze_clt_laminate`; in-plane criteria Max Stress, Max Strain, Tsai-Wu, Hashin 2D; first-ply failure load factor; `struct composite` | composite 0/90s CLT | implemented / automated-test-passed |
| Dynamics | `dynamics.rs`: SDOF harmonic/transmissibility, base excitation, PSD/Miles, transient free decay, Newmark-β | SDOF harmonic and transmissibility, cantilever base excitation, SDOF random PSD Miles, transient free decay | implemented / automated-test-passed |
| Optimization | `optimize.rs`: SIMP topology and sizing; `struct optimize` | SIMP MBB topology, cantilever sizing | implemented / automated-test-passed |
| General contact | Only penalty node-to-surface Coulomb contact in `nonlinear.rs` and explicit/DEM paths; no general frictionless/frictional/self-contact/bolt contact model | — | prototype |

**Verification level:** 28 in-repo gates in `verify.rs` are
automated-test-passed through `run_structures_verification` (CI verify group
`structures`). None is independently verified against a commercial or
external solver in this repository; the plan's independent comparison
benchmarks (e.g. CalculiX/analytical) are not built.

## 3. Loads, constraints and boundary conditions

From `StructScene` (`recover.rs`) and `assemble.rs`:

- Constraints: `DirichletBc`, `ConstraintPreset` (Fixed / Pinned / Symmetry
  as documented) — node/DOF based.
- Loads: `PointLoad`, `DistributedBeamLoad`, `FacePressureLoad`,
  `AeroPressureField`, `gravity_mps2`, `CentrifugalLoad`.
- Preflight: `preflight_struct_scene` validates BCs, loads, elements,
  materials, sections and rigid-body rank before solve (`preflight.rs`).
- **CAD binding gap:** `FacePressureLoad` addresses solver-mesh faces/elements,
  not CAD faces; there is no persistent CAD face identity, no
  selection→BC mapping by name except through existing scene fields, and no
  interactive face picking in the UI. `named_selections` / material
  assignments only target physical groups or aircraft components and are not
  consumed by structural scenes as face-bound BCs.

## 4. Material → constitutive integration

- `MaterialRecord` (`material.rs`) loads by name from `materials/` or an
  explicit directory; `require_isotropic_elastic()` used by static recovery.
- `constitutive.rs`: `StressStrainCurve` built via `from_material` /
  `from_numbers`; Ramberg–Osgood with 0.2% offset (`OFFSET_PLASTIC_STRAIN =
  0.002`), `CurveBranch::{Elastic, StrainHardening}`.
- `nonlinear.rs`: 1D bilinear isotropic hardening return mapping; uses yield
  data; Neo-Hookean model takes `from_numbers`-style parameters (no
  temperature dependence).
- `composites.rs`: consumes `OrthotropicElastic` (E1, E2, G12, nu12) and
  `OrthotropicStrength` (Xt, Xc, Yt, Yc, S12) — matches `cfrp_ud.json`.
- `thermal.rs`: reads thermal properties where applicable.
- Limits: single reference temperature with bounded shift; no property tables
  over temperature; no multilinear/kinematic hardening; no user-imported
  stress–strain tables; no creep/viscoelasticity; no temperature-dependent
  elastic/strength data. Full detail: `MATERIAL_MODEL_AUDIT.md`.

## 5. Results, postprocessing and failure/safety factor

- `StructResults` (`recover.rs`): `max_displacement_m`,
  `max_abs_axial_stress_pa`, `max_von_mises_pa`,
  `min_safety_factor_yield: Option<f64>` (yield / peak stress when material
  strength is present), reaction and applied load sums, nodal displacements,
  per-element `ElementStressResult` (`axial_strain`, `axial_stress_pa`,
  `von_mises_pa`, `principal_stresses_pa`, `tresca_pa`, `voigt_stress_pa`),
  `LoadPathSummary` (top elements, peak von Mises, summary text).
- Receipts: `StructReceipt` with `run_id`, `scene_hash`, `solver`,
  `solver_version`, `seed`, `status`, `results_hash` and headline values;
  `StructRunOutput` = `{receipt, results}`.
- Failure criteria: von Mises + yield safety factor and composite 2D criteria
  exist; **no comprehensive failure & safety-factor engine** (brittle
  Mohr–Coulomb/principal-stress criteria, composite 3D/interlaminar criteria
  beyond 2D Hashin/Max Stress/Max Strain/Tsai-Wu, display bands vs acceptance
  policy, per-criterion reporting) exists as a single module.
- Postprocessor gaps: no evidence of deformation-scale visualization controls,
  stress-averaging transparency, per-node vs per-element value controls,
  safety-factor band rendering or probe of structural fields in the UI
  (generic Results workspace handles contours/probes/saved runs). No
  documented result-field consistency checks between CLI JSON and UI view
  beyond existing run-file loading.
- Export: legacy VTK output exercised by `verify_cantilever_sizing_and_vtk`;
  `.vtu` write/read exists in `blackbird-ui/src/vtu.rs`. No CGNS, no
  standard structural result exchange beyond that.

## 6. UI integration

- `Workspace` tabs: Model, Mesh, Setup, Solve, Results, Agent.
- Setup workspace hint: "Physics, solver settings, accuracy tier"; Results:
  "Contours, probes and saved-run receipts"; Mesh: "Sizing, quality and
  named selections".
- Materials window exists in `main.rs` (materials list/log/swatch).
- There is **no** dedicated Structural Workbench or Simulation Setup UI with
  CAD-tree → material → BC → mesh → solve → results flow as described in the
  plan; no face-selection driven setup; no structural-specific results panel
  evidenced; no mesh-inspection dashboard with quality metrics and CAD face
  mapping evidenced.
- Existing rule preserved: UI holds no simulation logic.

## 7. Performance, memory and cancellation

- Sparse/linear algebra via `faer` direct and iterative CG/eigen paths;
  existing performance report records broad limits and one unmeasured item
  (peak working set `null`).
- No DOF/memory estimator for structural models in the sense required by the
  plan (estimate before allocation, refuse oversized problems by name).
- Cancellation: `CancelToken` is threaded through `run_scene_cancellable` for
  RANS and LBM; structural scene runs are not listed among the cancellable
  solvers in the current architecture docs (audited as not integrated).
- Background execution exists through daemon jobs for scene runs generally;
  no progress/residual streaming for structural solves beyond existing scene
  paths.

## 8. Compliance with programme non-negotiables

| Rule | Audit finding |
|---|---|
| Distinguish mesh vs exact CAD solid | Current structural pipeline consumes meshes; external CAD edits are B-rep but not linked to structural mesh identity. New work must keep `kernel` (exact) and `mesh` (tessellated) types distinct. |
| Mesh boolean vs B-rep boolean | Only external FreeCAD boolean on STEP exists; mesh feature tree has no boolean. Keep separate. |
| Generator vs parametric modeller | `cad build`/`vehicle` builders are generators; not a parametric history modeller. Do not label them as such. |
| Surface vs volume mesh | Current `volmesh` produces volume mesh from surface; `.msh` groups distinguish boundaries; keep explicit in types/UI. |
| Appearance vs physical material | `appearance` in material JSON is rendering only; separate from physical properties; Material Workbench must not conflate them. |
| Yield threshold vs elastoplastic law | `min_safety_factor_yield` is a threshold ratio; `nonlinear.rs` is a 1D bilinear law; do not present yield ratio as elastoplastic analysis. |
| Smoke test vs verified result | 28 gates are automated-test-passed; independent verification vs external solver is absent; S2/S3/S4 CFD gates remain RED. |
| Never silently discard unsupported geometry/materials | Existing errors are explicit; kernel protocol must return `Unsupported` naming the type/face/element; no fallback to mesh. |

## 9. Summary of CAE integration gaps and required work

1. **CAD identity into CAE (M4):** persistent face/edge IDs carried from
   shape → mesh → loads/BCs; simulation entity model bound to document; no
   silent loss of unattached faces/materials.
2. **Element/mesh expansion (M4):** quadratic/wedge/pyramid/shell element
   support only where formulations exist; quality metrics; refusal for the
   rest.
3. **Material model expansion (M6):** per-property provenance, temperature
   tables with refusal of extrapolation, user stress–strain curves,
   multilinear kinematic/isotropic hardening, composite lamina cards with
   sources.
4. **Failure & safety-factor engine (M5):** comprehensive criteria, bands,
   reporting, traceable to material allowables with provenance; not a
   pass/fail acceptance claim unless validated.
5. **Structural postprocessor & workbench UI (M5/M8):** deformation scale,
   averaging controls, probe, bands, mesh inspection, results tied to saved
   receipts.
6. **Verification (M9):** extend gates to new elements/materials/contact,
   add independent comparisons where an external solver is available;
   document what is benchmark-only vs independent.
7. **Performance/cancellation (M5):** DOF/memory estimates, cancellable
   structural solves, background recompute separation from UI thread.
