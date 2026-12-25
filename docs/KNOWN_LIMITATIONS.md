# Known Limitations — Project Blackbird (CAD/CAE Milestone 40–50%)

- **Updated:** 2026-12-25

## 1. External Tooling Requirements

- **Exact B-rep kernel (`cadquery-ocp` / `OCP` or `freecadcmd`)**: Not installed on the current Dell Windows host. `CadJobHandle::spawn_analysis` and `CadJobHandle::spawn_mesh_study` fail loudly with a named missing-kernel error instead of mocking geometry.
- **Mesher (`gmsh`)**: Not installed on the current host. Volume meshing (`step_mesh.rs`) cannot execute here.
- **Independent FEA oracle (`ccx` / CalculiX)**: Not installed on the current host. No independent solver comparison is claimed for the L-bracket.

## 2. Geometry & Topology Limitations

- **Curved sketches in preview mode**: `WireSegment` (`Arc`, `Circle`) profiles are evaluated only by `recompute_exact` (OCCT). Pure-Rust preview does not approximate curved wires.
- **Non-XY sketch extrusions**: `sketch_feature.rs` refuses non-XY planes loudly until arbitrary plane transforms are verified end-to-end.
- **Viewport-to-B-rep face picking**: Live ray-cast picking in the 3D viewport currently hits the display mesh triangles; automatic triangle-to-`KernelFace` mapping awaits exact-kernel face-tagged tessellation output. In the Topology tab, users must pick/enter a real kernel topology ID from an exact rebuild (no fake `F0`/`F1` IDs are pre-seeded).

## 3. Numerical & Convergence Limitations

- **Accuracy gates `S2`, `S3`, `S4` remain RED**: Unchanged by this milestone.
- **Richardson extrapolation / GCI**: `compute_richardson` uses the effective isotropic 3D refinement ratio `r = (N_fine / N_mid)^(1/3)`. On locally refined or anisotropic meshes, this estimate is approximate and should be checked against actual element sizes `h`. Sequences that are non-monotonic or yield apparent order `p > 10.0` omit Richardson/GCI and emit an explicit warning.
- **Element stresses**: `cad_panel.rs` displays unaveraged elemental `Tet4` von Mises stresses directly from `bb-workflow-results/1`. Re-entrant corner singularities may cause peak stress to grow with mesh refinement without converging.

## 4. Host Resource Constraints

- **Disk space on `F:`**: Only ~2.45 GB free during this session; full workspace builds with `RUSTFLAGS='-D warnings'` duplicate dependency caches and are avoided.
- **Parallel GPU tests**: On Windows, `blackbird-ui` tests must run with `$env:RUST_TEST_THREADS='1'` to prevent wgpu adapter deadlocks.
