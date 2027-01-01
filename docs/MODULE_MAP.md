# Blackbird module map — ANSYS / CATIA / SolidWorks breadth, honest status

> **Date**: 2026-12-22. **Tree**: `main` at the commit that adds this file
> (`docs/KERNEL_MODS.md` precedes it).
> **Legend** (strict, `AGENTS.md` §2 labels):
> - **DONE** — code is built and a named automated test/gate passes in this
>   tree (verify group, crate suite, or CLI integration). "DONE" means the
>   module exists and is gated; it does **not** mean "as accurate as ANSYS".
>   Where the gate is a red accuracy band it is marked **RED** in the
>   evidence column and the module is **PARTIAL**.
> - **PARTIAL** — code exists but is scope-limited, library-only with no
>   adapter, has a red gate, or lacks a named gate.
> - **MISSING** — no code.
>
> **Accuracy tiers stay visible**: S2 (Ladson RANS drag) and S4 (GPU-LBM
> cylinder drag) are **RED** and unchanged in this document. Nothing here
> promotes them.

## 1. Summary counts

_Counts computed from the table below (rows = modules; see §4 for the command)._

- **Modules total**: 78
- **DONE**: 58  ·  **PARTIAL**: 16  ·  **MISSING**: 4
- **Strict breadth (DONE / total)**: 74.4% (58 / 78)
- **Weighted breadth (DONE=1, PARTIAL=0.5, MISSING=0)**: 84.6% (66 / 78) — crossed 80% on 2026-12-24 (A3 glTF import, C5 viscous VLM, F4 parametric beyond wing); C4 AVL multi-surface import + B5 VTK/VTU external verification 2026-12-25; reconciled 2027-01-01 (E4 `DONE` via `blackbird circuit` CLI; C14, C19, C21, F3 `PARTIAL` from unit-tested libraries; C10 S3 `PASS` `0.834% < 3%`)
- **Verified accuracy gates currently red**: S2 Ladson RANS drag
  (+45.6 counts vs 5 at 112,640 cells; ~17 h to close), S4 GPU-LBM cylinder drag (finest Cd 1.0954,
  −8.7% vs 1.2; drift 7.3%). S3 block-in-channel **PASS** (`0.834% < 3%`). AVL wing-vs-AVL numbers: no citable dataset,
  deferred.

The weighted number is the one to use for planning ("how much of the
breadth works today"); the strict number is the honest "done" count.

## 2. The module list

### A. CAD & geometry (CATIA / SolidWorks breadth)

| # | Module | Status | Crate(s) | Evidence / gate |
|---|---|---|---|---|
| A1 | Parametric bodies: wing, fuselage, nacelle, rocket | DONE | `blackbird-cad` | C4 gate tests (watertight, revalidated STL); `cad build`. F8 wing slice: `WingAirfoilSpec` NACA 4-digit / UIUC `.dat` / CST via `blackbird-core::airfoil`, linear root/tip incidence, outward winding at source (`normals_auto_flipped = false`); gates `a_naca2412_wing_is_watertight_outward_and_has_sane_volume`, `naca2412_camber_shows_in_bounds_and_centre_of_mass`, `twist_raises_the_tip_leading_edge`, `bad_wing_airfoil_specs_are_refused_by_name`, `uiuc_dat_and_cst_wing_sections_build_watertight_wings`; CLI `cad build wing --airfoil/--airfoil-file/--root-incidence-deg/--tip-incidence-deg` (`cad_build_wing_applies_airfoil_and_incidence_flags`). F1 rocket slice: `RocketParams` + `build_rocket` (conical/tangent-ogive nose, body tube, 3–4 trapezoidal fins, annular motor-mount tube, exact X length `length_m`, outward winding at source, positive signed volume); `barrowman_cp` + `rocket_static_margin` give a **Barrowman estimate (not validated aero; S2/S3/S4 unchanged)** CP and static margin for stated CG position/mass; gates `a_rocket_body_is_watertight_outward_and_matches_analytic_volume`, `a_rocket_ogive_nose_is_watertight_outward_and_full_between_cone_and_cylinder`, `rocket_fin_count_variants_are_watertight_and_add_one_fin_volume`, `rocket_barrowman_cp_is_behind_cg_with_static_margin_in_1_to_2_calibers`, `rocket_invalid_parameters_are_refused_by_field_name`; CLI `cad build rocket --params <json> [--cg-x M --mass KG]` (`cad_build_rocket_applies_geometry_and_barrowman_stability`). Built + tested; no external reference volume beyond the cone/cylinder analytic shells and numeric tangent-ogive integral, and the CP is an engineering estimate only |
| A2 | Mesh import STL / PLY / OBJ / 3MF | DONE | `blackbird-cad` | unit-cube gate per format (PLY ascii+binary, OBJ quad/negative, 3MF stored+deflate); `cad validate --units` |
| A3 | glTF 2.0 / GLB import | DONE | `blackbird-cad` (`gltf.rs`) | Hierarchical import: nested node tree with TRS/`matrix` transforms composed, multiple meshes/primitives merged, indexed (u8/u16/u32) + non-indexed, TRIANGLES/STRIP/FAN, interleaved `byteStride`, normalized + sparse accessors, text `.gltf` (data-URI + sibling `.bin`), mirroring winding swap; skins/animations/morph targets/point-line modes/Draco/meshopt/GPU-instancing/unsupported required extensions refused by name, textures/cameras named in report warnings. Gates (10 `gltf::` tests): `hierarchical_glb_nested_transforms_two_meshes_match_analytic` (nested TRS+matrix, two meshes, analytic positions/bounds/volume 5/12), `vehicle_glb_export_reimports_with_matching_bounds` (drone + airplane GLB export re-import: counts/bounds/volume match), `unsupported_features_are_refused_by_name`, strip/fan/sparse/normalized/mirror/text-gltf tests. Mixed-airfoil lofting, hinge deflection and canopy split are parametric-CAD features outside import scope and are not claimed here |
| A4 | STEP import (external converter) | PARTIAL | `blackbird-cad` (`step_brep.rs`) | 10 unit tests; `cad import-step`; external Gmsh STEP→volume-mesh run-proven 2026-12-25 on Linux VM (gmsh 5.0.0 + cadquery-ocp 7.9.3.1, `exact_workflow` 4/4); `freecadcmd` path still not run-proven |
| A5 | B-rep editing: fillet/chamfer/shell/boolean (external freecadcmd) | PARTIAL | `blackbird-cad` (`step_brep.rs`) | script generation + parameter validation tested; boolean ops run-proven via external OCCT worker 2026-12-25 (`exact_workflow`); fillet/chamfer/shell + freecadcmd path still unproven |
| A6 | Mesh repair (dedupe, degenerate, winding, hole fill) | DONE | `blackbird-cad` | C3 gate tests; each repair reported; `cad validate --repair[--all]` |
| A7 | 2D sketch constraint solver | DONE | `blackbird-cad` (`sketch.rs`) | 8 tests; Levenberg–Marquardt |
| A8 | Parametric feature tree | DONE | `blackbird-cad` (`feature_tree.rs`) | 10 tests |
| A9 | Assembly mates + interference + sheet-metal bend allowance | DONE | `blackbird-cad` (`mates.rs`) | 9 tests; `Result` validation of every mate |
| A10 | Airfoil geometry (NACA 4-digit, UIUC `.dat`, Kulfan CST) | DONE | `blackbird-core` (`airfoil`) | used by panel solver, `polar`, and the `blackbird-cad` wing loft (single source, no duplicate section formulas); crate tests |
| A11 | Vehicle builder (drone / airplane / blueprint stations): GLB + STL + mass report | DONE | `blackbird-cad` (`vehicles.rs`), `blackbird-cli` `vehicle` | 23 vehicle-module tests (114 cad lib tests); P1 `glb_materials_emit_metallic_and_alpha_blend`; `vehicle` CLI. F10/F11 drone slice: `DroneParams` adds `shell_thickness_m` + component mass estimates (`battery_mass_kg`, `flight_controller_mass_kg`, `esc_mass_kg`, `motor_mass_kg`) with stated defaults; `drone_mass_estimate` reports hollow-shell mass (mesh surface area x thickness x density) plus component breakdown, labelled **estimate, not weighed hardware**, named `mass_implausible_for_size` warning, and CG; default drone total drops from 3.587 kg solid to a sane small-drone estimate (< 2 kg; 1.625 kg at density 2700 in MCP gate). Rotor phases now align (blades along X) and `expected_bbox` matches the measured box per axis within `VEHICLE_BBOX_TOLERANCE_M` (0.005 m); `bbox_gate` reports a failing difference by name (`bbox_out_of_tolerance`, failed axes). Gates `drone_mass_model_is_sane_and_breakdown_sums_to_total`, `thinner_drone_shell_is_lighter_and_implausible_mass_warns`, `drone_bbox_gate_passes_default_and_fails_wrong_expectation_by_name`; CLI integration updated. Estimates only; S2/S3/S4 unchanged. |
| A12 | 3-view orthographic drawing (SVG) | DONE | `blackbird-cad`, `vehicle --drawing` | cad crate tests |
| A13 | Interactive CAD modelling UI (sketch/edit in GUI) | PARTIAL | `blackbird-ui` | Interactive parametric sketch editor (`sketch_view.rs` over `blackbird_cad::sketch_editor`) + CAD workspace (`cad_workspace.rs`, `sketch.edit`/`feature.add` actions); PARTIAL because viewport picking hits display-mesh triangles and exact B-rep face picking / curved-wire preview are incomplete (`docs/KNOWN_LIMITATIONS.md` §2) |

### B. Meshing & exchange formats

| # | Module | Status | Crate(s) | Evidence / gate |
|---|---|---|---|---|
| B1 | Code-built structured meshes (RANS step/channel, LBM lattices) | DONE | `blackbird-solvers`, `blackbird-gpu` | scene gates (`rans` Re=1000 step, Re=50 channel); CPU/GPU Poiseuille |
| B2 | External Gmsh meshing from scene mesh spec + `MeshReceipt` | DONE | `blackbird-structures::mesh`, `mesh` CLI | F11; box case 341 nodes / 1140 elements; Gmsh 4.12.1 pinned, version recorded |
| B3 | Gmsh `.msh` v2 import into FVM RANS (S1 letter) | PARTIAL | `blackbird-solvers::unstructured_rans` | S1 met (BCs by physical-group name); verify fixture is solver-generated; external Gmsh file CLI-only |
| B4 | CGNS / HDF5 import or conforming export | MISSING | — | deferred by rule (`hdf5` on do-not-take list); `export_cgns_adf*` is explicitly NOT CGNS/ADF-conforming |
| B5 | VTK legacy / VTU result export | DONE | `blackbird-solvers`, `blackbird-ui` | ASCII legacy `UNSTRUCTURED_GRID` (`export_vtk_legacy`, CLI `--vtk-out`; tri/quad/tet/hex, `pressure` scalars + `velocity` vectors) and ASCII `.vtu` writer/reader (hexahedron cells, velocity/density/pressure, `blackbird_dims` FieldData). Spec-conformance gates with independent in-test parsers written from the format specs (header/section order/counts/cell-type table for legacy; XML well-formedness, DataArray type/format/components, offsets, connectivity corner geometry for VTU): `vtk_legacy_2d_export_conforms_to_the_format_specification`, `vtk_legacy_3d_export_conforms_to_the_format_specification`, `vtk_legacy_export_refuses_invalid_inputs_by_name`, `vtu_export_conforms_to_the_vtk_xml_specification`, `vtu_round_trip_recovers_dims_origin_spacing_and_title`, `vtu_export_refuses_invalid_inputs_by_name`. External verification 2026-12-25 (VM): VTK 9.7.3 and meshio 5.3.5 both open the dumped samples with matching points/cells/types/arrays — legacy 2D 91 pts/72 quad (area sum 1.0), legacy 3D 12 pts/1 tet + 1 hex (volume sum 1.16667), `.vtu` 36 pts/12 hex (volume sum 0.072); reproduce with `scripts/verify_vtk_external.py` (dump via `BLACKBIRD_VTK_DUMP_DIR`). Fixes from the audit: unknown cell shapes were silently labelled tetrahedron (now refused by name), `.vtu` cells were VTK_VOXEL (11) in hexahedron corner order, which meshio drops entirely (now hexahedron 12), the VTU reader reported origin 0/spacing 1 regardless of file (now recovered from Points), and invalid inputs (length mismatch, non-finite, zero/negative spacing, XML-breaking titles) refuse by name. Limits: ASCII only (no binary/appended VTU), no VTK mesh import (B3/B4 territory), structures/cluster VTK writers are separate paths not covered by this row |
| B6 | Units contract (never guessed) | DONE | `blackbird-cad`, `blackbird-cli` | `cad validate --units` required; unit tests |
| B7 | Named selections (F12) | DONE | `blackbird-core::named_selection` | preflight blockers + `selection` CLI + MCP `selection.list`; gate evidence in `VALIDATION_GATES.md` |

### C. Aero & fluids (ANSYS Fluent / CFX breadth)

| # | Module | Status | Crate(s) | Evidence / gate |
|---|---|---|---|---|
| C1 | 2D panel + integral boundary layer (Drela 1989) | DONE | `blackbird-solvers::panel_2d` | verify `airfoil` group: NACA 0012/2412 Cl within 3%, Cd within 10%, sweep < 5 s |
| C2 | NeuralFoil-style second-opinion cross-check | DONE | `blackbird-solvers::neuralfoil` | surrogate (not MIT MLP weights), flags dCl > 0.12 / dCd > 35%; labelled |
| C3 | 3D horseshoe VLM (ground effect, sweep, dihedral, sideslip, spanwise gust) | DONE | `blackbird-solvers::vlm` | verify `scene` group (`vlm` induced drag vs lifting line 5%); sweep convergence test; gust roll test; `vlm --params wing.json` derives planform/twist stations from CAD wing params (F9 seam; airfoil camber/thickness not used, approximation labelled in output) |
| C4 | AVL `.avl` geometry import | DONE | `blackbird-solvers::avl` | All surfaces parsed and solved together on one flat-plate horseshoe lattice (`solve_avl`): every section's sweep/dihedral/incidence/SCALE/TRANSLATE/YDUPLICATE geometry placed as written, wing/tail/fin interference included, per-surface CL/CY/CDi/Cm contributions summing to totals referenced to header Sref/Cref/Bref/Xref; CONTROL deflections via stated thin-airfoil equivalent-incidence model `tau(Xhinge)*gain*input` (mirror signed by SgnDup; hinge vector validated, >30° off-span warned by name); duplicate/unknown/malformed constructs refused or warned by name (duplicate surface/SCALE/CONTROL, extra tokens, non-finite, Xhinge/SgnDup ranges, YDUPLICATE both-sides; DESIGN/CLAF/CDCL/CDp/header-symmetry/NOWAKE/NOALBE/NOLOAD/airfoil-shape warned, bodies parsed-not-solved). Gates: `multi_surface_geometry_matches_hand_computed_values` (span/area/dihedral-height/sweep analytic), `multi_surface_solve_and_control_deflections` (elevator/rudder/aileron sign+magnitude vs hand estimates), `single_surface_regression_rect_wing`, `full_span_wing_without_yduplicate_solves_both_halves`, `bad_avl_files_are_refused_by_name`, `ignored_constructs_warn_by_name`; CLI `vlm --avl [--avl-control name=deg]`. **Limit stated: no AVL binary available, so no AVL-number parity is claimed** — DONE is built+gated import per the legend above, flat-plate sections, PG Mach ≤0.7 |
| C5 | Viscous/compressible VLM (Karman–Tsien, Mach limit 0.88) | DONE | `blackbird-solvers::vlm` | `cfd vlm-viscous` + MCP `cfd.vlm_viscous`; incompressible lattice + KT once (coefficient form with `min(\|cl0\|,1.5)`, as `panel_2d`); chord-weighted strip profile drag (Hoerner + flat-plate Cf); Korn `M_dd = 0.87 - t/c - 0.1\|cl\|` (conventional section) + Lock wave drag; stored-reference gate `viscous_vlm_matches_the_stored_c5_reference` (Mach 0/0.5/0.8/0.88 rows computed independently from the stated formulas) + KT monotonic/below-PG, Mach>0.88 refusal-by-name, analytic alpha-0 viscous/wave and tapered chord-weighting gates. Limits stated: induced drag and strip lift stay incompressible, KT is the coefficient form not pointwise Cp integration, no shock model — DONE is built+gated, not ANSYS parity |
| C6 | Propeller BEMT (hover + axial) + actuator-disk propwash | DONE | `blackbird-solvers::propulsion` | verify `scene` group (slipstream vs actuator disk 5%); hover figure of merit measured |
| C7 | Unsteady pitch + Leishman–Beddoes dynamic stall | DONE | `blackbird-solvers::unsteady` | verify `scene` group (peak Cl vs published 1.95 within 12%) |
| C8 | Dryden / von Kármán gust + wind shear | DONE | `blackbird-core::wind` | `Result` APIs; VLM per-station gust; `unsteady` Dryden filter; crate tests |
| C9 | Structured FVM RANS (SIMPLE; laminar, SA, k-ω SST) | PARTIAL | `blackbird-solvers::rans` | Re=1000 step + Re=50 channel gates pass; not a general external-flow solver; no CGNS; drag-only headline |
| C10 | Unstructured Gmsh RANS | PARTIAL — **S2 RED, S3 PASS** | `blackbird-solvers::unstructured_rans` | S1 met; **S3 PASS** (`run_block_grid_study_refined`, `c2 = 0.834% < 3%`, `gci_fine = 0.186%`, `|cl|/cd <= 1.09%`, `evidence-2026-12-30/s3_block_refined_live.log`); clean-room Waves 1–8 (`limiters`, QR `gradients`, `turb_wall`) wired behind opt-in flags (2nd-order `nishikawa_r3` reaches `|cl|/cd = 0.003%`); **S2 RED** (+45.6 counts vs 5; ~17 h to close, NOT run) |
| C11 | GPU LBM external flow (voxelizer, Bouzidi, Smagorinsky LES, momentum-exchange) | PARTIAL — **S4 RED** | `blackbird-gpu::external_lbm` | S4: finest Cd 1.0954 (−8.7% vs 1.2), window drift 7.3%; ~8,333 cells/D would be needed to resolve tau |
| C12 | GPU LBM proofs & benchmark (FP16/FP32 readback, TRT Poiseuille, checkpoints, tracers, marching cubes, halo, VTK round trip) | DONE | `blackbird-gpu`, `lbm-cases`, `lbm-job4…9` | GPU proof commands; verify `gpu_lbm_bench` smoke (skipped without adapter) |
| C13 | Compressible 1D / quasi-1D Euler (HLLC, MUSCL, SSP-RK2) | DONE | `blackbird-solvers::compressible`, CLI `cfd compressible-1d` | wired: `SolverChoice::Compressible` shock tube through `run_scene` (exact-Riemann diagnostics, zero aero headline), preflight `bad_compressible_input` / `compressible_grid_budget`, CLI `cfd compressible-1d` with optional `--csv-out`; 7 library tests + scene/preflight/CLI tests (Sod shock within 2.5 cells, mass/energy drift < 1e-12). Quasi-1D nozzle area source remains library-only (no scene/CLI field); 2D/3D C14 still MISSING |
| C14 | 2D/3D compressible CFD (shock-capturing external flow) | PARTIAL | `blackbird-solvers::compressible_flux` | Clean-room Roe (Harten-Hyman entropy fix), ALE HLLC, SLAU2, Sutherland viscosity, and Peng-Robinson EOS implemented and unit-tested (`2/2`); not yet wired into a full 2D/3D external-flow driver |
| C15 | Conjugate heat transfer (CHT) | DONE | `blackbird-solvers::cht`, `multiphysics cht` | 3 crate tests |
| C16 | Acoustics: FWH compact dipole + 1D Helmholtz duct modes | DONE | `blackbird-solvers::acoustics`, `multiphysics acoustics` | 7 crate tests |
| C17 | 2-way coupled FSI / flutter sweep (Theodorsen + typical section) | DONE | `blackbird-live::fsi`, `multiphysics fsi` | crate tests + CLI integration; typical-section model, not mesh-coupled |
| C18 | 6-DoF flight dynamics | PARTIAL | `blackbird-core::flight`, `flight trim\|simulate\|linearise` | built (quaternion RK4, derivative envelope, trim, 9-state central-difference linearisation + eigenvalues, CLI over a JSON params file); no autopilot/gust transport/JSBSim/scene integration, modes not labelled against a sourced reference |
| C19 | Mesh-coupled aeroelasticity / loads transfer | PARTIAL | `blackbird-solvers::fsi_coupled` | Aitken-accelerated partitioned FSI + conservative RBF force/moment transfer implemented and unit-tested (`2/2`); library-level, not yet wired into full 3D scene driver |
| C20 | Scale-resolving RANS (LES / DES on RANS meshes) | MISSING | — | Smagorinsky exists in GPU LBM only |
| C21 | Multiphase / free-surface (VOF / SPH) | PARTIAL | `blackbird-solvers::sph`, `blackbird-cli` `multiphysics sph` | 3D weakly compressible SPH solver implemented, tested, and exposed via `blackbird multiphysics sph`; no VOF interface-capturing solver yet |

### D. Structures, thermal & dynamics (ANSYS Mechanical breadth)

| # | Module | Status | Crate(s) | Evidence / gate |
|---|---|---|---|---|
| D1 | Linear static FEA (Beam2, Tri3/shell/solid, assemble/recover) | DONE | `blackbird-structures` | cantilever gate vs beam theory (δ=4.0e-4 m, σ=12 MPa); 126 crate tests |
| D2 | Modal analysis | DONE | `blackbird-structures` (`dynamics.rs`) | 12 tests; `struct modal` |
| D3 | Thermal analysis (steady/transient conduction) | DONE | `blackbird-structures` (`thermal.rs`) | 9 tests; `struct thermal` |
| D4 | Linear eigenvalue buckling | DONE | `blackbird-structures` (`buckling.rs`) | `struct buckling`; crate tests |
| D5 | S-N + rainflow fatigue | DONE | `blackbird-structures` (`fatigue.rs`) | 5 tests; `struct fatigue`; live `MinerFatigueStepper` |
| D6 | Fracture mechanics (K_I, J-integral, Paris growth) | DONE | `blackbird-structures` (`fracture.rs`) | 6 tests; `struct fracture`; live `ParisCrackStepper` |
| D7 | Nonlinear static + explicit dynamics | DONE | `blackbird-structures` (`nonlinear.rs`, `explicit.rs`) | CLI `struct nonlinear` and `struct explicit --problem taylor|drop`; 8 + 7 crate tests + `cli_integration` gate matching the library (Mattiasson, Hertz, Taylor) |
| D8 | Composite laminates | DONE | `blackbird-structures` (`composites.rs`) | CLI `struct composite`; 6 crate tests + `cli_integration` gate matching the CLT library ([0/45/-45/90]s) |
| D9 | Topology optimisation (2D SIMP MBB) | DONE | `blackbird-structures` (`optimize.rs`) | 6 tests; `struct optimize`; `MAX_SIMP_DENSE_DOF = 2048` |
| D10 | Rigid-body contact dynamics (GJK/EPA, BVH, XPBD joints, CCD, terrain/mesh colliders) | DONE | `blackbird-rigid` | 15 `rigid` verify gates |
| D11 | Suspension / oleo gear (quarter car, half car) | DONE | `blackbird-core::suspension` | `Result` APIs; `scenario quarter-car-bump` |
| D12 | Terrain + contact laws (Bekker / Janosi) | DONE | `blackbird-core::ground` | `Result` APIs; VLM terrain Poisson upwash gates; `wing_over_hills` |
| D13 | Crash / impact analysis (material failure + contact) | MISSING | — | no crash-specific module |

### E. Electromagnetics & circuits

| # | Module | Status | Crate(s) | Evidence / gate |
|---|---|---|---|---|
| E1 | 2D magnetostatics FEM (Tri3) + Lorentz force | DONE | `blackbird-emag` | `emag_suite` 5 tests + 7 lib tests; `multiphysics emag` |
| E2 | Eddy-current skin depth & loss | DONE | `blackbird-emag` | `emag_suite` scaling + refusal tests |
| E3 | 3D magnetostatics (hex8 scalar potential) | DONE | `blackbird-emag` | two-layer slab test + convergence test |
| E4 | Circuit MNA / SPICE (DC, transient, AC; diode, BJT, MOSFET, op-amp, logic gates) | DONE | `blackbird-circuit`, `blackbird-cli` `circuit` | 42 lib tests + guided `scenario motor-esc` + general `blackbird circuit dc\|transient\|ac <netlist.json>` CLI wired with `cli_integration` round-trip and bad-range refusal tests |
| E5 | Full-wave / antenna EM | MISSING | — | — |

### F. Optimisation & design exploration

| # | Module | Status | Crate(s) | Evidence / gate |
|---|---|---|---|---|
| F1 | Design studies (sweep / Latin hypercube on wing planform) | DONE | `blackbird-core::design_study` | `study validate/run`; MCP `design.study`; `MAX_DESIGN_SAMPLES = 4096` |
| F2 | NSGA-II + LHS + RBF surrogate | DONE | `blackbird-opt` | `opt doe-nsga2`; crate tests |
| F3 | Adjoint / gradient-based shape optimisation | PARTIAL | `blackbird-opt::adjoint`, `blackbird-opt::robustness` | Discrete adjoint solver, smooth p-norm, and total sensitivity gradient verified to machine precision vs complex-step (`2/2`), plus FD gradients in `robustness.rs`; library-level, not yet coupled to full CAD/CFD shape loop |
| F4 | Parametric variation beyond wing planform | DONE | `blackbird-core::design_study`, `blackbird-script::design_study` | design variables also target fuselage / nacelle / rocket / drone fields (named domain + cross-field refusals); runner builds each varied non-wing component per sample and records built volume/bbox (+ drone declared component-mass estimate) beside the wing-only VLM coefficients, `solver_consumed: false` — interference not modelled; gates `non_wing_study_changes_built_geometry_and_declared_mass`, `non_wing_variables_validate_and_write_through_the_one_mutation_path` |

### G. Platform, workflow & UX

| # | Module | Status | Crate(s) | Evidence / gate |
|---|---|---|---|---|
| G1 | CLI JSON interface (~40 subcommands) | DONE | `blackbird-cli` | `cli_integration` suite; JSON stdout, logs stderr |
| G2 | Rune scripting sandbox (budgets, `script check/fmt`, 8 modules) | DONE | `blackbird-script` | `scripting_suite` 21 tests |
| G3 | MCP server (stdio + HTTP JSON-RPC) | DONE | `blackbird-mcp` | 40 lib tests + `http` gates; bearer token for non-loopback |
| G4 | Headless daemon + persistent job queue + cooperative cancellation | DONE | `blackbird-daemon` | 17 tests; `blackbird-d` |
| G5 | GUI viewport / workbench / panels | PARTIAL | `blackbird-ui` | built (`eframe`/`egui-wgpu`); probes + screenshots; Solve Current Scene runs the current scene through `run_scene` (receipt into Results/Cp, named refusals), Agent tab shows launcher selection + pending proposal approve/reject + dispatched-action log — headless-tested slice F, GUI screenshot pending; rocket/drone are first-class scene components (core kinds mirroring CAD params, viewport bodies via `build_rocket`/`build_drone_mesh`, outliner + inspector parametric editing with transactional refusals, `aircraft build`/MCP `aircraft.build` + CLI `cad build rocket|drone` + `cad inspect`/`cad render`; no solver consumes rocket/drone — preflight/results name them not-modelled, Barrowman CP stays an estimate); no pixel oracle; interactive CAD editing is the A13 sketch editor/workspace (PARTIAL, see A13) |
| G6 | Extensions / mods (5 backends, 56 first-party slots, hot reload, sealed targets) | DONE | `blackbird-ext-abi`, `blackbird-ext-host` | 38 `mods_gates`; `docs/KERNEL_MODS.md` |
| G7 | Local versioning (content-addressed store, branches, diff, merge, fsck) | DONE | `blackbird-vcs` | 20 acceptance tests; `vcs` CLI |
| G8 | Remote compute (worker, client, verified receipts, Colab notebook generator) | PARTIAL | `blackbird-remote` | built + 7 loopback tests on Windows; Colab notebook not executed on Colab; experimental limits stated |
| G9 | Cluster scaling (RCB partition, thread ranks, SU2 export) | PARTIAL | `blackbird-cluster`, `blackbird-cli` `cluster` | RCB partition, `ThreadRankTeam`, full-mesh SHA-256 `TcpMeshTransport` (4-rank loopback diffusion `<1e-12`), opt-in `--features mpi` dynamic probe (`cluster mpi-probe`), mock SU2/OpenFOAM adapters; no live multi-node MPI run |
| G10 | Materials library | DONE | `materials/`, `blackbird-structures` | `materials list/show/curve`; material DB tests |
| G11 | Reference-numbers library | DONE | `cases/reference/`, `blackbird-core::reference_data` | verify `reference_library` group |
| G12 | Weather data import (Open-Meteo, METAR; frozen with SHA-256 provenance) | DONE | `blackbird-data` | `data_suite` 6 tests; `weather` CLI |
| G13 | Hardware tier detection + VRAM governor (5,000 MB ceiling) | DONE | `blackbird-core::governor`, `blackbird-gpu` | verify `tier` group; `gpu-info`; `tier` CLI |
| G14 | Live real-time steppers (Poiseuille, cylinder LBM, UVLM, Newmark, crack, fatigue, POD-ROM) | DONE | `blackbird-live` | verify `live` group (10 gates); `live cylinder` |
| G15 | Alpha packaging + quickstart + crash log | PARTIAL | `docs/ALPHA_QUICKSTART.md`, `scripts/package-alpha.ps1` | Windows zip packaged + run here; Linux path via CI; not teammate-verified |

## 3. What the 80%-by-June-2027 set is

Today the weighted score is **84.6%** (58 DONE, 16 PARTIAL, 4 MISSING out of
78; strict breadth 74.4%), crossing the **≥ 80% weighted** line on 2026-12-24
via A3, C5 and F4 (each PARTIAL→DONE is +0.64%), with C4 and B5 following on
2026-12-25 and the counts reconciled on 2027-01-01 (see §1). With the
weighted score as the planning measure, the shortest honest path to **≥ 80% weighted**
(while keeping fixed-wing + drone/mechatronics learning as the priority)
is the following named set — in this order:

1. **Close the red accuracy decisions (must be Kalpajit's call)**: either
   close or explicitly re-scope **S2** (Ladson drag: 5-count vs a named
   coarse-grid tier) and **S4** (GPU-LBM cylinder Cd: 5% vs a labelled
   resolution limit). **S3** (RANS grid study) is **PASS**
   (`c2 = 0.834% < 3%`, see C10 in §2) and is no longer a red decision.
   A red gate stays red in every document until it passes.
2. **Fixed-wing chain completion**: stored-reference gate for viscous VLM
   (C5), AVL wing-vs-AVL numbers comparison (C4 import is DONE; numeric
   parity vs the AVL binary remains unclaimed), and one end-to-end "aircraft
   study → polar → report" flow on the trainer aircraft (a real user path
   through existing crates).
3. **Alpha that a teammate runs**: Windows zip + Linux CI artifact,
   5-minute quickstart, crash-log path (G15), and one teammate actually
   running it (the only thing that turns G15 from PARTIAL to DONE).
4. **Tests/gates on every PARTIAL item that is code-only** (A4–A5, B3,
   C9–C11, C14, C18–C19, C21, F3, G5, G8–G9): each needs either a named gate
   or an explicit "not needed for alpha" record.
5. **Keep CI green and under 15 min** on both OS; the CI split is in
   (`ec6454b`), evidence pending on the current run.

Deliberately **not** in the 80% set before June 2027: completing 2D/3D
compressible CFD (C14), mesh-coupled FSI (C19), multiphase (C21), or adjoint
optimisation (F3) beyond their current PARTIAL library state; scale-resolving
RANS (C20), full-wave EM (E5), and conforming CGNS (B4), which remain
MISSING; completing the interactive CAD UI to DONE (A13, currently PARTIAL);
crash simulation (D13).

## 4. Reproduce the counts

The table rows above are the source of truth. Count them with:

```powershell
$rows = Select-String -Path docs\MODULE_MAP.md -Pattern '^\| [A-G]\d+ \|'
$done = @($rows | Where-Object { $_.Line -match '\| DONE' }).Count
$partial = @($rows | Where-Object { $_.Line -match '\| PARTIAL' }).Count
$missing = @($rows | Where-Object { $_.Line -match '\| MISSING' }).Count
"total=$($rows.Count) done=$done partial=$partial missing=$missing weighted=$([math]::Round(100*($done+0.5*$partial)/$rows.Count,1))%"
```

## 5. Honest caveats

- "DONE" is breadth, not accuracy parity with ANSYS/CATIA. The accuracy
  tiers are the ones in `docs/VALIDATION_GATES.md`: Phase 0 gates green;
  the airfoil/VLM/propwash/unsteady/RANS(1 Re)/LBM(1 Re) scene gates green;
  S2 and S4 red as stated; S3 block-in-channel **PASS** (`0.834% < 3%`);
  Ladson/DPW drag counts not met.
- The S2 ~17 h run was **not** started (per instruction). Its feasibility
  (~3.9M cells, 3.9–7.8 GB host RAM) is recorded in `VALIDATION_GATES.md`.
- No claim here has been verified by a teammate running the alpha yet.
- Some "DONE" items rely on crate-level unit tests rather than a `verify`
  group; the evidence column names which. `verify` groups: canonical,
  airfoil, scene, structures, live, tier, gpu_lbm_bench, demo,
  reference_library, rigid.
- `docs/KERNEL_MODS.md` is the companion document for what is kernel vs
  mod, and `scripts/measure-ram.ps1` for the measured RAM table.
