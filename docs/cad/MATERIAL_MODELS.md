# Material Constitutive Models Present in Blackbird

This records what actually exists in `crates/blackbird-structures`; no model
is claimed beyond these.

| Model | Location | Notes |
|---|---|---|
| Isotropic linear elasticity | `element.rs`, `solve.rs`, `material.rs` (`IsotropicElastic`) | Used by solid/shell/beam/truss elements. |
| Orthotropic linear elasticity | `material.rs` (`OrthotropicElastic`), `composites.rs` | CLT laminate analysis (`analyze_clt_laminate`, `PlySpec`, `PlyResult`, `LaminateResult`). |
| Ramberg-Osgood stress-strain curve helper | `constitutive.rs` (`StressStrainCurve`, `CurveBranch`, `chart_points*`) | Derived from material/numbers; used for material curve display/helpers. |
| Bilinear isotropic-hardening 1D von Mises plasticity | `nonlinear.rs::bilinear_plastic_1d` | Return-mapping; returns stress, equivalent plastic strain, tangent; validates `E > 0`, `sigma_y > 0`, `0 <= E_t < E`, finite strain. 1D benchmark (`verify_elastic_perfectly_plastic_bar`). Not yet a general 3D multilinear material driver. |
| Neo-Hookean hyperelasticity (uniaxial) | `nonlinear.rs::neo_hookean_uniaxial_stress` | Uniaxial stress/nominal stress helper; verified by `verify_neo_hookean_uniaxial`. |
| Penalty contact | `nonlinear.rs::evaluate_penalty_contact` | Node-to-surface penalty contact, `ContactState`/`ContactResult`; used by explicit/demo contact gates. Not a general contact engine for arbitrary 3D assemblies. |
| Composite failure criteria | `composites.rs` + `failure.rs::assess_laminate_failure` | Max Stress / Max Strain / Tsai-Wu / Hashin 2D read from a completed `LaminateResult`; isotropic von Mises is not presented as a laminate criterion. |
| Temperature shift | `material.rs::TemperatureShift` / `at_temperature` | Existing linear shift with named limits (`MATERIAL_SHIFT_MAX_ABS_K = 900.0`); not a full temperature-table material driver. |
| Stress-strain conversion utility | `material_v2.rs::engineering_to_true_plastic` | Engineering -> true/plastic points, pre-yield refused; not yet wired into a 3D plasticity solver. |

## Honest limits

- There is no multilinear isotropic/kinematic hardening 3D constitutive
  driver, no creep, no general 3D contact, no coupled thermal-structural
  material state, and no strain-life model beyond existing modules.
- Safety factors computed by `failure.rs` are linear-elastic yield screening
  using the material's strength and provenance; they are not a validated
  fracture or ultimate-failure prediction.
- `material_v2` curve conversion is a utility with tests; the analysis solvers
  do not yet consume the extension packet.
