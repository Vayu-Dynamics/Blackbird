# Performance gate — spec (lane K audit, 2027-01-01)

Status: **spec, not yet enforced in CI.** No Criterion harness, no `benches/`
directory, and no perf job exists in the tree at `c6249c5`; this document is
the contract for adding one without inventing numbers.

## 1. What exists today (audited)

| Piece | State |
|---|---|
| `blackbird-solvers::benchmark::BenchmarkReport` | Honesty-first record (null = unmeasured, `not_run` default). 7 roadmap skeletons; 4 timed single-shot with `Instant` in `run_roadmap_benchmark_suite` (cantilever, tension, plate-with-hole, NACA). No repetitions, no warm-up, no baseline comparison. |
| `scripts/profile.ps1` + `docs/PERFORMANCE_REPORT.md` | Cold-start CLI wall times on the Dell host, 5 runs, median/min/max. Peak working set unmeasured (null). One sample, dated 2026-12-24, commit `b1e49cc`. |
| `blackbird dev krylov-bench` | Synthetic block-CSR SpMV/FGMRES CPU vs GPU timing, single run, no stored baseline. |
| `blackbird lbm-bench` | GPU MLUPS, measured on the Dell (RTX 3050); 1000 MLUPS target not met (848–917 recorded). |
| Criterion / `benches/` / CI perf job | **Absent.** `.github/workflows/ci.yml` has no benchmark step; no crate declares a `criterion` dev-dependency. |

Consequence: a 2x regression in a solver hot path currently passes every gate
as long as the numbers stay correct.

## 2. Hot-path registry (what the gate must cover)

Ranked by (cost x call frequency x regression risk). Sizes are the fixed
gate inputs; changing a size is a spec change, not a tuning knob.

| ID | Hot path | Gate input | Why |
|---|---|---|---|
| `struct_assemble_csr` | `assemble_csr_stiffness` (Hex8) | 16x8x8 Hex8, 1024 elem, 4131 DOF | Element stiffness + scatter; the dense path allocates `n_dof^2` f64 |
| `struct_assemble_dense` | `assemble_static_system` (Hex8) | same mesh | Production path today; guards the sink refactor |
| `struct_solve_linear` | `solve_linear_system` | same mesh, x=0 face fixed | Dense LU + reactions; O(nf^3) |
| `struct_csr_spmv` | `CsrMatrix::spmv` | CSR from the mesh above | Inner loop of every iterative solve |
| `struct_csr_pcg` | `solve_csr_pcg` (SSOR/ILU0) | same, tol 1e-10 | Iteration count is part of the result, report it |
| `panel_polar` | panel_2d polar sweep | NACA 0012, alpha -5..10 step 1, Re 1e6 | Tier-0 headline path |
| `vlm_wing` | `solve_vlm_wing` | `cases/wing_vlm_re1e6` | Tier-1 headline path |
| `rans_step` | structured RANS SIMPLE | Re=1000 step case, fixed iters | Tier-3 inner loop |
| `lbm_cpu_step` | CPU LBM Poiseuille | fixed grid/steps | Tier-2 CPU path |
| `krylov_spmv` | `BlockCsr<4>::spmv` | `dev krylov-bench` defaults | Already has a harness; register it |

GPU paths (`lbm-bench` MLUPS, GPU SpMV) stay on the Dell host as recorded
measurements, not CI gates: CI runners have no RTX 3050 and llvmpipe numbers
would gate on the wrong hardware.

## 3. Gate mechanics (Criterion, base vs head, +20%)

1. One `benches/` target per crate that owns a registry row
   (`blackbird-structures`, `blackbird-solvers`), `criterion` as a
   dev-dependency only. `harness = false` in each crate's `Cargo.toml`.
2. Each bench uses `black_box` on inputs and outputs, a fixed sample size
   (>= 30) and reports the **median**. Inputs are built once outside the
   timed closure; allocation of the input is never inside the measurement
   unless allocation is the thing being measured (assembly: yes, it is).
3. CI runs the benches twice on the same runner: once at the PR base
   (`--save-baseline base`), once at head (`--baseline base`). Same runner,
   same job, back to back — never compare across runners or days.
4. **Fail rule:** head median > base median x 1.20 on any registry row
   fails the job, naming the row, both medians, and the ratio. +20% is
   deliberately loose: shared-runner noise is real, and the gate exists to
   catch order-of-magnitude and constant-factor regressions (a dense
   `n^2` scan sneaking back in), not 3% wobble.
5. A deliberate, justified slowdown (correctness fix, new physics term)
   updates this file in the same PR: row, old/new median, reason. The gate
   compares base vs head, so the justification travels with the change.
6. New hot path = new registry row + bench in the same PR that adds the
   path. A bench without a registry row, or a row without a bench, is a
   spec violation.
7. Results are reported as medians with the runner label and commit SHAs;
   a single run is never quoted as "the" number (same honesty rule as
   `BenchmarkReport`: unmeasured is null, never zero).

## 4. Known perf debt this gate would have caught / must watch

- Structures assembly is dense: `k_global` is `n_dof^2` f64
  (4131 DOF = 136 MB; 30k DOF = 7.2 GB). `CsrMatrix` + RCM/SSOR/ILU0/PCG
  exist in `solve_opt` but had no production caller and only a
  `from_dense` O(n^2) entry point until direct CSR assembly
  (`assemble_csr_stiffness`). Wiring CSR into `solve_linear_system` /
  workflow is the follow-up; the gate rows above pin both paths meanwhile.
- `solve_linear_system` computed reactions for every row then zeroed the
  free ones, and scanned all DOFs per free DOF for the prescribed-BC rhs
  term. Both now iterate constrained DOFs only (bit-identical results).
- `solve_cg_jacobi_warm` is a dense O(n^2)-per-iteration PCG and allocated
  its `Ap` vector every iteration; the CSR PCG in `solve_opt` is the
  replacement, not an optimisation target.
- `element_by_id` is a linear scan called per beam/face load in assembly
  and preflight: O(loads x elements). Index by id once per assembly when
  load counts grow.
- Aero pressure mapping is O(shells x points) nearest-neighbour with no
  spatial index.
- `body_force_contributions` allocates a Vec of per-node forces and
  `element_volume` allocates a point Vec per element on the gravity path.

## 5. Lane-K measurement (2027-01-01, shared VM, release, median of 7)

Hex8 grid 16x8x8 = 1024 elements, 1377 nodes, 4131 DOF, Steel 4340.
Same harness run against base `c6249c5` and head, back to back; the VM is
shared, so treat ratios as indicative, not Dell-host numbers.

| Path | Base | Head |
|---|---:|---:|
| Dense assembly (`assemble_static_system`) | 94.1 ms | 89.4–91.5 ms (no regression from the sink refactor) |
| `CsrMatrix::from_dense` conversion | 19.9 ms | 26.2–28.5 ms |
| Current CSR route (dense + convert) | 114.0 ms, 136.5 MB dense K | — |
| Direct CSR assembly (`assemble_csr_stiffness`) | did not exist | **56.3–58.5 ms, ~4.4 MB** |
| `solve_linear_system` (x=0 face fixed, 243 constrained DOF) | 1477 ms single run | 1322–1782 ms single runs (LU-dominated, noise; outputs identical) |

Direct CSR is ~2.0x faster than the dense+convert route at this size and
uses ~31x less memory for the matrix (275,625 structural nnz vs 272,558
after zero-dropping, +1.1%). The gap grows with size: dense K is
`n_dof^2` f64, so at 28,611 DOF (32x16x16 Hex8) it is 6.5 GB before any
solve, while CSR stays O(nnz). CSR values matched dense `k_global`
bit-for-bit (`max_abs_diff = 0`) on this mesh and in unit tests.
