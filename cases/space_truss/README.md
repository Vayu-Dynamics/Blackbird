# space_truss — beam-frame cube (linear static)

An 8-node, 2 m cube frame: 12 `beam2` elements (3D Euler–Bernoulli,
6 DOF/node), base nodes 0–3 fixed (`spacecraft_interface`), 500 N
tip load in −z at node 6 (`array_tip`), material Al 7075-T6,
`linear_static` — the same `StructScene` path as the canonical
`structures_cantilever` case. Run from the repo root (the CLI
resolves `materials/` relative to the working directory):

```bash
blackbird struct validate cases/space_truss/scene.json
blackbird struct run cases/space_truss/scene.json
```

## Section half-depths

The fixture originally declared `cy_m: 0.0` / `cz_m: 0.0`, which
preflight rightly refused (a zero extreme-fibre distance would
silently zero every bending stress). They are now derived from the
scene's own declared section, `area_m2 = 0.001`,
`iy_m4 = iz_m4 = 8.33e-9`: for a solid rectangle
`I = A·c²/3`, so `c = sqrt(3I/A) = sqrt(3·8.33e-9/0.001) ≈ 0.005 m`.
Hence `cy_m = cz_m = 0.005` (a 100 mm × 10 mm rectangle:
`A = 0.001`, `I = 0.1·0.01³/12 = 8.33e-9`, and the declared
`j_m4 = 1.67e-8 ≈ iy + iz`). `cy_m`/`cz_m` drive stress recovery
only; deflection is set by `area_m2`/`iy_m4`/`iz_m4`/`j_m4` and E.

## What it proves

The structural path end to end on a 3D frame: preflight, assembly,
solve, reaction balance, and stress recovery, with a closed-form
sanity check — the 500 N tip load is carried largely axially by
the vertical member under node 6, so tip deflection ≈
`P·L/(E·A) = 500·2/(71.7e9·0.001) ≈ 13.9 µm`, matching the solve.

Honest modelling caveats:

- It is a **beam frame, not a pin-jointed truss**: `beam2` elements
  carry bending and torsion. The cube has **no diagonals**, which
  is fine for beams but would be a mechanism if the elements were
  ever switched to axial-only `bar2`.
- Stresses are tiny (peak ≈ 0.50 MPa, safety factor ≈ 1000): this
  is a wiring/equilibrium example, not a sizing example.

## Expected result (measured 2027-01-02, main `14d266b` + #247, Linux VM)

- `struct validate`: `valid: true`, preflight ok, no warnings.
- Receipt `status: completed`, `solver: linear_static`.
- Tip (node 6) displacement: `z ≈ -13.95 µm`
  (`-1.3947e-5 m`), x/y ≈ 3.65 µm; `max_displacement_m ≈ 1.487e-5`.
- `max_von_mises_pa ≈ 5.032e5` (0.503 MPa),
  `min_safety_factor_yield ≈ 999.6`.
- Reaction sum `[~0, ~0, +500] N` balances the applied −500 N;
  reaction moment `[1000, -1000, ~0] N·m` balances the tip-load
  moment.

Tolerance for a re-run: tip z within 1 µm of −13.95 µm and peak
von Mises within 5% of 0.503 MPa. The solve is deterministic
linear algebra, so anything larger means the model changed.

Runtime: milliseconds in release; no external tools required.
This case is smoke-run in CI (verify job, gates group, via
`struct run` — the generic `run` verb parses `CaseScene` only and
refuses this structural scene by name).
