# CAD/CAE Validation Report

- Date: 2026-12-24
- Environment: Windows 10/11 MSVC, Rust 1.98.1, Python 3.11 venv with
  `gmsh==5.0.0` and `cadquery-ocp==7.9.3.1`. `freecadcmd`, `gmsh` CLI on PATH
  and CalculiX (`ccx`) were not present. The Python venv lived in the system
  temp folder during this run; `scripts/setup-external-tools.ps1` reproduces it
  under `.tools/` in the repository.

## 1. Exact workflow measurements (executed, not mocked)

Command (environment variables point at the Python venv):

```powershell
$env:BLACKBIRD_PYTHON = "<venv>\Scripts\python.exe"
$env:BLACKBIRD_GMSH_PYTHON = $env:BLACKBIRD_PYTHON
.\scripts\cargo-msvc.ps1 test --package blackbird-structures --test exact_workflow --offline --locked
```

Test output line (verbatim from the run):

```text
exact workflow measured: alu elem=1301 maxU=6.429531e-6 m maxVM=3.585368e6 Pa FoS=140.292; steel elem=1301 maxU=2.260084e-6 m; fine elem=2880 maxU=2.317199e-6 m
```

Model: rectangular plate 80 mm x 40 mm x 10 mm, extruded from a sketch profile,
with a 10 mm through-hole cut by the exact kernel. Fixed support on the left
end face, 120 N load in -Y on the right end face, both selected through
persistent face names.

| Check | Expected | Measured | Result |
|---|---|---|---|
| Plate volume (extrude only) | 3.2e-5 m^3 | equal to < 1e-9 relative (kernel report) | pass |
| Plate-with-hole volume | 3.2e-5 - pi * 0.005^2 * 0.01 = 3.1214601e-5 m^3 | equal to < 1e-6 relative | pass |
| Solid validity / count | valid, 1 solid | valid, 1 solid | pass |
| Face count after hole | 7 | 7 | pass |
| Persistent names after hole | `fixed_end`, `load_end` resolved | resolved | pass |
| Gmsh volume mesh (4 mm) | Tet4 only, validated | 1301 Tet4 elements | pass |
| CAD face -> mesh binding | 7 faces bound | 7 faces bound (test asserts count) | pass |
| Aluminium 7075-T6 (E = 71.7 GPa) | positive U, stress, FoS = yield / max VM | max U 6.429531e-6 m, max VM 3.585368e6 Pa, FoS 140.292 | pass |
| Factor of safety identity | FoS = 503 MPa / max VM | agrees to < 1e-6 | pass |
| Equilibrium | reactions balance 120 N applied load | workflow enforces residual <= 1e-6 of applied load; test checks reaction Y = 120 N | pass |
| Steel 4130 (E = 205 GPa) | displacement scales by E_alu / E_steel | 6.429531e-6 / 2.260084e-6 = 2.845; E ratio = 2.859, within 5 % | pass |
| Mesh refinement | more elements; result change recorded | 1301 -> 2880 elements; max U 2.260084e-6 -> 2.317199e-6 m (+2.5 %) | pass (change recorded, not claimed converged) |
| Save / reload | engineering config and result record preserved | hash equal; material, mesh, BCs, last analysis preserved | pass |

## 2. Analytical gate cases already in the repository

`cargo test --package blackbird-structures --lib verify::` passed
(`phase0_and_phase1_gates_pass`). It includes:

- Ten-bar truss (`verify_ten_bar_truss`)
- Cantilever beam (`verify_cantilever_beam`) against the Euler-Bernoulli
  closed form used by the gate
- Simply supported beam, plate with hole, Lame cylinder, solid patch test
- Modal, thermal, buckling, fatigue, fracture, plasticity, composite and
  dynamics gates

These gates were run and passed in this session; the gate detail text was not
printed, so no individual percentage errors are repeated here. See
`verify.rs` for the tolerances each gate asserts.

## 3. Independent external comparison

**Not executed.** CalculiX (`ccx`) is not installed on this host, so no
independent-solver comparison is claimed. Comparing the plate-with-hole
solution against CalculiX or another established solver remains open.

## 4. Mesh convergence status

Coarse and refined runs were compared on element count and peak displacement
only. No convergence plot or convergence certification is claimed. The 2.5 %
change in peak displacement from 1301 to 2880 elements shows the result is
still mesh-sensitive; peak stress is expected to be more sensitive near the
hole.
