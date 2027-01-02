# quadrotor_drone — rigid-body drop/landing (NOT flight)

Despite the directory name, this is **not a flight example**. The
fixture is one 1.5 kg box (half-extents 0.3 × 0.1 × 0.3 m, roughly a
quadrotor's footprint) dropped from centre height `y = 2.0 m` onto a
static ground plane, gravity −9.81 m/s² in y, 1200 steps at
`dt = 0.005 s` (6.0 s simulated). There are no rotors, no thrust,
and no control input — the rigid-body scene schema has no applied
force/thrust/torque field, so hover or flight dynamics cannot be
expressed today. A thrust model is a separate solver feature, not
something this case claims. Run from the repo root:

```bash
blackbird run cases/quadrotor_drone/scene.json
```

## What it proves

Free fall, ground contact, and settle of a single rigid body: the
body lands flat and comes to rest at its half-height, without
bouncing away, tunnelling, or jittering.

## Expected result (measured 2027-01-02, main `14d266b`, Linux VM)

- Receipt `status: completed`, `solver: rigid`.
- Final centre `y = 0.100 m` (the half-height, resting on the
  plane), x/z drift ≈ 3.4e-5 m, final velocity ~0.
- `max_penetration_m ≈ 0.021` during the landing transient.
- Energy: initial 29.43 J (= m·g·y = 1.5 · 9.81 · 2.0),
  final 1.4715 J (= 1.5 · 9.81 · 0.1), the difference dissipated
  in the landing contact. Free-fall time to contact is
  √(2·1.9/9.81) ≈ 0.62 s of the 6.0 s simulated; the rest is
  settled rest.

Tolerance for a re-run: final centre height within 1 cm of
0.100 m and final speed below 1 cm/s.

Runtime: under 1 s debug build on the VM; no external tools
required. This case is smoke-run in CI (verify job, gates group).
