# Structural Analysis Workbench — existing solver capabilities

This document describes what the workspace actually provides today. There is
**no dedicated Structural Analysis egui workbench panel** wired in this pass;
the capabilities are library/CLI-accessible (and partly in the existing
generic UI panels). Do not treat the workspace descriptor in
`blackbird-ui::cad_workspace` as a rendered workbench.

## Element formulations (`blackbird-structures::element`, `mesh`)

`Bar2`, `Beam2`, `Tri3`, `Quad4`, `Tet4`, `Hex8` (first-order only). Higher
orders/wedges/pyramids are refused by `mesh_pipeline` (see `MESHING.md`).

## Existing analysis modules (pre-existing, unchanged by this programme)

| Analysis | Module | Verification gates in `verify.rs` |
|---|---|---|
| Linear static truss/beam/solid/shell | `solve.rs`, `assemble.rs`, `element.rs` | `ten_bar_truss`, `cantilever_beam`, `simply_supported_beam`, `plate_with_hole`, `lame_cylinder`, `solid_patch_test` |
| Modal | `solve.rs`/`dynamics.rs` | `cantilever_modal_modes` |
| Thermal | `thermal.rs` | `free_bar_thermal_expansion`, `constrained_bar_thermal_stress`, `steady_1d_conduction` |
| Buckling | `buckling.rs` | `euler_column_buckling`, `plate_buckling` |
| Fatigue / fracture | `fatigue.rs`, `fracture.rs` | `fatigue_sn_life`, `fracture_center_crack_ki` |
| Geometric nonlinear | `nonlinear.rs` | `large_deflection_cantilever` |
| Plasticity / hyperelasticity (1D) | `nonlinear.rs` | `verify_elastic_perfectly_plastic_bar`, `neo_hookean_uniaxial` |
| Composites (CLT) | `composites.rs` | `composite_0_90s_clt` |
| Dynamics / random / transient | `dynamics.rs` | `cantilever_base_excitation`, `sdof_random_psd_miles`, `transient_free_decay` |
| Explicit / contact / DEM / DPM | `explicit.rs`, `particles.rs` | `sphere_drop_hertz`, `taylor_impact_rod`, `dem_wall_contact`, `dpm_stokes_trajectory` |
| Topology optimisation | `optimize.rs` | `simp_mbb_topology` |
| Sizing/VTK export | `solve.rs`/`recover.rs` | `cantilever_sizing_and_vtk` |

`run_structures_verification(materials_dir)` runs these gates and returns
`StructVerificationReport { all_passed, cases }`.

## Additive programme modules

- `failure.rs` — `assess_failure(material, demands, policy)` computes
  element safety factors against the material's recorded allowables with
  `AllowableProvenance`, using `FailureCriterion::{VonMisesYield,
  MaxPrincipalStress, MohrCoulomb, CompositeLaminate}`. `CompositeLaminate`
  delegates to `assess_laminate_failure`. Display bands
  (`SafetyFactorBand`) are separate from acceptance:
  `FailurePolicy::required_safety_factor` / `all_accepted` may be `None` when
  no acceptance rule is stated. Missing strength provenance refuses by name.
- `dof_estimator.rs` — `estimate_structural_dofs(request)` returns
  `DofEstimate`; `require_dof_budget` refuses a memory/DOF overrun by name
  before allocation.
- `postprocess.rs` — see `POSTPROCESSING.md`.
- `material_v2.rs` — extension packet and curve conversion; not yet consumed
  by solver drivers.

## Preflight, cancellation, daemon

Existing scene/structures preflight (`blackbird-structures::preflight`),
`CancelToken` plumbing in the structural solve path, and the daemon queue
remain unchanged.

## Not implemented (do not claim)

- Dedicated Structural Analysis GUI workbench (analysis tree, interactive load/
  BC glyphs, solver controls); workspace descriptors exist headlessly only.
- 3D multilinear/kinematic plasticity driver, general 3D contact, creep,
  harmonic/random response in a CAE setup UI, ply-level GUI reporting.
- Connecting `material_v2` tables/curves to the solvers.
- Independent CalculiX comparison (`ccx` absent on this host).
