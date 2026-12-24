# Post-Processing, Failure Assessment and DOF Budgets

Modules (`crates/blackbird-structures/src/`):
- `postprocess.rs` (additive)
- `failure.rs` (additive)
- `dof_estimator.rs` (additive)

Status: `automated-test-passed` in module unit tests. No GUI viewport wiring
exists for these views; the UI `cad_workspace.rs` only holds result-view
descriptors/state.

## Deformation scaling (`postprocess.rs`)

`DeformationScale`:
- `Real` — factor 1.0 (true displacement).
- `Scale { factor }` — explicit positive finite factor.
- `Auto { target_fraction }` — factor chosen so the scaled maximum
  displacement is `target_fraction` of the mesh diagonal; refuses a zero
  displacement or non-positive/too-large target.

`apply_deformation_scale(mesh, results, scale)` returns
`DeformationView { requested, applied_factor, max_displacement_m,
scaled_max_displacement_m, nodal_displacements_m, note }`. The note states the
applied factor so an exaggerated picture is never read as true motion.

## Averaging policy

- `AveragingPolicy::Elemental` — element von Mises values only; no nodal field.
- `AveragingPolicy::NodalAveraged` — averages incident element von Mises
  values at each node, each contributing element counted once. A node touched
  by no element result stays `None`; it is never filled with zero.
- `PostprocessView` carries `averaging`, `averaging_note`, `deformation`,
  `element_von_mises_pa: Vec<(usize, f64)>`, `nodal_averaged_von_mises_pa:
  Option<Vec<Option<f64>>>`, and the display bands. The averaging note makes
  the difference transparent.

`build_postprocess_view(mesh, results, deformation, averaging, bands)` validates
inputs (matching node counts, finite values, band min < max and non-empty
labels) and refuses by name.

## Probes

- `probe_node(mesh, results, view, node_id)` returns `NodeProbe`; an
  out-of-range id is refused (`NodeOutOfRange`), never clamped.
- `probe_element(mesh, results, view, element_id)` returns `ElementProbe {
  element_id, axial_stress_pa, von_mises_pa, principal_stresses_pa, tresca_pa }`.

## Display bands vs acceptance

`StressDisplayBand { label, min_pa, max_pa }` is display-only (inclusive min,
exclusive max). A value with no matching band returns `None`; there is no
implicit red/high band.

## Failure assessment (`failure.rs`)

`assess_failure(material, demands: &[ElementStressDemand], policy)`:

- Criteria: `VonMisesYield`, `MaxPrincipalStress`, `MohrCoulomb`,
  `CompositeLaminate`.
- `CompositeLaminate` is refused by `assess_failure`; laminate assessment is
  `assess_laminate_failure(&LaminateResult, ...)` using the existing Max
  Stress/Max Strain/Tsai-Wu/Hashin 2D results.
- Allowables come only from the material record (`isotropic_allowables`);
  missing/non-positive strength is refused, never filled from a handbook
  table. Every allowable carries `AllowableProvenance` naming the record
  property/source.
- `ElementStressDemand { element_id, voigt_stress_pa: [f64; 6] }`; non-finite
  stress is refused naming the element.
- `FailureReport { criterion, elements: Vec<FailureAssessment>,
  min_safety_factor: Option<f64>, all_accepted: Option<bool>,
  required_safety_factor: Option<f64> }`.
- `FailurePolicy.required_safety_factor: Option<f64>` — when `None`, safety
  factors are reported with no pass/fail verdict (`all_accepted = None`).
  When set, `all_accepted = Some(min_sf >= required)`.
- `FailurePolicy.display_bands: Vec<SafetyFactorBand>` — display only; they
  never decide acceptance. `display_band_for(safety_factor)` maps a value.
- Safety factor here is linear-elastic screening against recorded yield /
  ultimate allowables; it is not a validated fracture, fatigue or
  elastoplastic failure prediction.

## DOF / memory budget (`dof_estimator.rs`)

`estimate_structural_dofs(&DofEstimateRequest)` returns `DofEstimate` with DOF
counts and estimated working-set bytes; `require_dof_budget` refuses an overrun
(`DofEstimateError` naming the limit) before any allocation. The request
validation refuses non-finite/zero counts.

## Not implemented

- GUI stress contour / deformation rendering, probing overlay, legend.
- Connecting `material_v2` temperature tables / true plastic curves to the
  failure assessment or solvers.
- Non-linear (elastoplastic) failure assessment in a general 3D driver.
- Nodal-averaged principal stresses beyond the element-level probe.
