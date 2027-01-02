# space_truss — beam-frame cube (currently BLOCKED at preflight)

**Status: this fixture does not run today.** Measured 2027-01-02 on
main `14d266b`:

```bash
blackbird struct validate cases/space_truss/scene.json
# valid: false — invalid_beam_section: sections.beam_section:
# beam section cy_m must be finite and positive, got 0
blackbird struct run cases/space_truss/scene.json
# Error: preflight blocker invalid_beam_section ... (exit 1)
```

The section in `scene.json` declares `cy_m: 0.0` and `cz_m: 0.0`,
which preflight rightly refuses (a zero extreme-fibre distance
would silently zero every bending stress). Fixing it means editing
`scene.json` (state the real section half-depths consistent with
`area_m2 = 0.001`, `iy_m4 = iz_m4 = 8.33e-9`) and re-recording the
pin in `cases/scene_hashes.json` — outside the claim that added
this README, so it is left as a follow-up rather than guessed here.
Until then this case is **not** smoke-run in CI and no deflection
number is quoted: there is no measured result to quote.

## What it is meant to prove (once the section is fixed)

An 8-node, 2 m cube frame: 12 `beam2` elements (3D Euler–Bernoulli,
6 DOF/node), base nodes 0–3 fixed, 500 N tip load in −z at node 6,
material Al 7075-T6, `linear_static` — the same `StructScene` path
as the canonical `structures_cantilever` case.

Honest modelling caveats, independent of the blocker:

- It is a **beam frame, not a pin-jointed truss**: `beam2` elements
  carry bending and torsion. The cube has **no diagonals**, which
  is fine for beams but would be a mechanism if the elements were
  ever switched to axial-only `bar2`.
- `cy_m`/`cz_m` in the section drive stress recovery only; the
  deflection is set by `area_m2`/`iy_m4`/`iz_m4`/`j_m4` and E.

## Expected result

None yet — see the blocker above. The follow-up that fixes the
section should run the case, record the measured tip (node 6)
deflection and peak stress here with a tolerance, and add the CI
smoke at that point.

Runtime: validation refuses in milliseconds; no external tools
required (the CLI resolves `materials/` relative to the working
directory, so run from the repo root).
