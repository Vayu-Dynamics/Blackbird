# supersonic_nozzle — quasi-1D converging–diverging nozzle (compressible)

A 1 m converging–diverging nozzle solved with the 1D conservative
Euler solver (HLLC, MUSCL/minmod, SSP-RK2) plus the quasi-1D area
source term. Area profile: cosine stations every 0.1 of length,
inlet 0.002 m², throat 0.001 m² at x/L = 0.4, exit 0.0016875 m² —
so `A_exit/A_throat = 1.6875`, the isentropic area ratio for
M = 2. Inlet total state 101325 Pa / 300 K (air, γ = 1.4),
transmissive exit, 200 cells, CFL 0.4, t_end 0.02 s. Run from the
repo root:

```bash
blackbird run cases/supersonic_nozzle/scene.json
```

## What it proves

The compressible path end to end in nozzle mode
(`solver.compressible.nozzle`): area-profile schema and preflight
(single interior throat, positive areas, stated inlet/exit
stations), quasi-1D area source, choked operation, and supersonic
exit flow, all checked against the isentropic area–Mach oracle that
the receipt carries beside the measured diagnostics.

Honest modelling caveats:

- This is **quasi-1D inviscid** flow: no boundary layer, no
  separation, no 2D/3D shock structure. The initial state is the
  choked isentropic profile; the solver evolves it for 0.02 s, so
  the exit Mach below is measured from the final snapshot, not the
  initial condition restated.
- "Supersonic" is claimed because the measured exit Mach is
  ≈ 2.0 (> 1), matching the oracle. With a `back_pressure_pa` set,
  the exit becomes a subsonic pressure outlet and the same scene
  would run unchoked/shocked instead; that regime is not what this
  fixture states.
- Headline cl/cd/cm are 0.0: this solver produces no aero
  coefficients. The measured result is
  `results.compressible.diagnostics`.

## Expected result (measured 2027-01-02, main `14d266b` + #247/#248, Linux VM, release)

- Receipt `status: completed`, `solver: compressible`,
  `results.compressible.case: nozzle`, `supersonic_exit: true`.
- Inlet Mach ≈ 0.307 (oracle 0.306), throat Mach ≈ 1.018
  (choked; the throat cell centre sits slightly downstream of the
  geometric throat), exit Mach ≈ 1.998 (oracle 2.000).
- Exit pressure ≈ 12974 Pa (oracle 12950 Pa), exit velocity
  ≈ 517 m/s.
- Mass flow ≈ 0.2365 kg/s (choked oracle 0.2364 kg/s),
  mass-flow spread across cells ≈ 0.17%.
- 7763 steps, no positivity retries.

Tolerance for a re-run: exit Mach within 0.1 of 2.0, throat Mach
within 0.1 of 1.0, mass flow within 5% of 0.2364 kg/s, spread
below 5%. The in-code gate
`dispatch_compressible_nozzle_is_supersonic_and_matches_oracle`
pins the same bounds.

Runtime: well under a second of solve in release once built; no
external tools required. This case is smoke-run in CI (verify job,
gates group).
