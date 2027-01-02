# stacked_boxes — XPBD contact rest stability (rigid)

Five 1 kg boxes (1 m cubes, half-extents 0.5 m) stacked exactly
touching on a static ground plane (`y = 0`), centres at
`y = 0.5, 1.5, 2.5, 3.5, 4.5 m`, gravity −9.81 m/s² in y,
600 steps at `dt = 0.01 s` (6.0 s simulated). Run from the repo root:

```bash
blackbird run cases/stacked_boxes/scene.json
```

## What it proves

The XPBD contact solver holds a five-high stack at rest without
sinking, drifting, or gaining energy. It is a **rest-stability**
example, not an impact example: the boxes start exactly touching,
so no collision impulse is exercised. A drop offset would be needed
to demonstrate impact dynamics; that is deliberately not what this
fixture states.

## Expected result (measured 2027-01-02, main `14d266b`, Linux VM)

- Receipt `status: completed`, `solver: rigid`.
- Final centres unchanged: `box_0..box_4` at `y = 0.5..4.5 m`
  (within 1e-9 m), x/z drift below 1e-15 m, velocities ~0
  (below 1e-12 m/s).
- `max_penetration_m ≈ 5e-14`, `max_contact_points = 24`.
- Energy conserved: initial = final = 122.625 J
  (= Σ m·g·y = 9.81 · (0.5+1.5+2.5+3.5+4.5)).

Tolerance for a re-run: centres within 1 cm of the stated heights
and final speeds below 1 cm/s. Anything looser would hide the sink
this case exists to catch (the in-code 2-box gate
`stacked_boxes_rest` allows 1–2 cm).

Runtime: ~12 s debug build on the VM, less in release; no external
tools required. This case is smoke-run in CI (verify job, gates
group).
