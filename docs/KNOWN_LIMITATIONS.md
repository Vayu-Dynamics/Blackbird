# Known Limitations — Project Blackbird

- **Updated:** 2027-01-01 (section 1 fixture status; S3 PASS, Tet10 supported; other sections as dated in text)

This file records what the current code does **not** do, or does only
under stated conditions. It makes no overall maturity-percentage claim;
accuracy gates and verification gaps below stand until measured evidence
changes them.

## 1. External Tooling Requirements (host-dependent)

Exact geometry, volume meshing, and the independent FEA oracle run as
external processes. Whether they work depends on what is installed on
the host running Blackbird; a missing tool fails loudly with a named
error instead of mocking a result.

- **Exact B-rep kernel (`cadquery-ocp` / `OCP` or `freecadcmd`)**:
  probed at runtime (`program_available` in
  `crates/blackbird-cad/src/kernel/external.rs`); when neither is
  available the kernel reports `KernelError::Unavailable` with a remedy,
  and there is no silent fallback to approximate geometry.
  `CadJobHandle::spawn_analysis` and `CadJobHandle::spawn_mesh_study`
  (`crates/blackbird-ui/src/cad_jobs.rs`) surface that failure rather
  than inventing results.
- **Mesher (`gmsh`)**: invoked as an external process
  (`crates/blackbird-structures/src/mesh.rs`, `step_mesh.rs`). Hosts
  without `gmsh` on `PATH` cannot execute volume meshing.
- **Independent FEA oracle (`ccx` / CalculiX)**: invoked as an external
  process (`crates/blackbird-structures/src/calculix.rs`). No
  independent solver comparison is claimed on a host where `ccx` has
  not actually run.
- **Availability differs by host.** The Linux development VM has had
  `gmsh`, `cadquery-ocp`, and `ccx` available; the target Windows PC
  (Dell) fixture has since run: Gmsh 4.12.1 and CalculiX 2.24 were
  installed there and the live fixture executed (CalculiX cantilever
  matched within ~0.00002%). Remaining failures from that run: the mesh
  study did not converge (displacement change 2.4441% > 2% gate) and
  the Gmsh quality gate failed (32 Tet4 elements below 0.2). A clean
  alpha rerun after those fixes is still outstanding.
  Tool-gated tests skip with a printed reason when a tool is absent; a skip is not a pass.

## 2. Geometry & Topology Limitations

- **Curved sketches in preview mode**: `WireSegment` (`Arc`, `Circle`)
  profiles are evaluated only by the exact kernel (`recompute_exact`).
  The pure-Rust preview evaluator does not approximate curved wires
  (`crates/blackbird-cad/src/document.rs`).
- **Sketch-plane extrusion**: non-XY sketch planes are supported. The
  sketch plane (XY, XZ, YZ, custom, or offset) travels as an
  orthonormal `PlaneFrame` snapshot on the extrusion operation
  (`crates/blackbird-cad/src/plane_frame.rs`,
  `sketch_feature.rs`); extrusion runs along the frame normal.
  Invalid frames (non-finite, non-unit, or non-orthogonal axes) and
  multi-loop/hole sketches fail loudly and are never normalised into
  validity. The frame is a snapshot: it is not re-resolved against a
  face or datum afterwards, so editing the source sketch re-derives
  the operation instead.
- **Viewport-to-B-rep face picking**: implemented for faces, with
  conditions. The CAD panel's exact-tessellation viewport wires clicks
  through `CadPanelState::pick_at_uv` to the provenance-backed core
  (`crates/blackbird-cad/src/picking.rs`): a display triangle is
  pickable only when the kernel emitted triangle-to-face provenance
  (`TessellationProvenance.triangle_face_ids`, produced by the OCCT
  worker in `crates/blackbird-cad/src/kernel/occt.rs`). Without
  provenance, picking refuses by name
  (`PickError::ProvenanceUnavailable`); face identity is never guessed
  from triangle order or proximity. Remaining limits:
  - Face kind only: edge/vertex/body picking refuse by name; their
    display geometry and provenance do not exist yet.
  - The main wgpu aero viewport is not a CAD picking surface.
  - A hit exactly on an edge shared by two faces (or on coincident
    faces) is ambiguous and refuses rather than guessing.
  - The scan is brute force over display triangles, with no
    acceleration structure; fine at bracket scale, not yet proven on
    large assemblies.
  - No fake `F0`/`F1` topology IDs are pre-seeded; picks resolve to
    real kernel face IDs from an exact rebuild.

## 3. Numerical & Convergence Limitations

- **Accuracy gates `S2` and `S4` remain RED; `S3` is PASS**: S3
  block-in-channel measured `c2 = 0.834% < 3%`
  (`run_block_grid_study_refined`; see C10 in `docs/MODULE_MAP.md`).
  S2 (Ladson drag, +45.6 counts vs the 5-count gate) and S4 (GPU-LBM
  cylinder drag) are unchanged and remain red; nothing in the
  CAD/structures work above moves those two gates.
- **Richardson extrapolation / GCI**: the refinement ratio now prefers
  measured characteristic size. When the last three mesh-study levels
  all carry `characteristic_size_m`, `compute_richardson_from_h`
  (`crates/blackbird-structures/src/mesh_study.rs`) uses
  `r = h_medium / h_fine` and labels the estimate
  `ratio_basis = "characteristic_size"`. Limits that remain:
  - `characteristic_size_m` is a single global isotropic size,
    `h = (total_positive_volume / volume_element_count)^(1/3)`; it
    says nothing about local grading, anisotropy, or boundary-layer
    spacing, so on locally refined meshes the ratio is still an
    approximation.
  - With no measured sizes, the fallback is the element-count ratio
    `r = (N_fine / N_mid)^(1/3)` (`compute_richardson`,
    `ratio_basis = "element_count"`), assuming approximately uniform
    3D refinement; partial size coverage falls back with a warning.
  - If measured sizes are present but not finite, positive, and
    strictly decreasing coarse-to-fine, Richardson/GCI is omitted
    outright rather than silently falling back to the count ratio.
  - Non-monotonic sequences, or an apparent order `p > 10.0`, omit
    Richardson/GCI with an explicit warning.
- **Element stresses and singularities**: stresses are unaveraged
  elemental von Mises values; no nodal averaging, interpolation, or
  extrapolation is performed, so nothing is smoothed across material
  discontinuities. Labelling now separates the global maximum from
  the maximum away from caller-supplied singular regions, reports
  each named singular region's own peak, and offers
  stress-at-a-distance and nearest-element probe readings
  (`summarize_element_stress`, `stress_at_distance`,
  `stress_at_distance_from_regions`, `probe_element_stress` in
  `crates/blackbird-structures/src/stress_singularity.rs`). Limits
  that remain:
  - The caller must name the singular regions (sharp corner, point
    load, fixed edge, …); the code does not detect singularities
    itself. With no regions supplied, the away-from-singular maximum
    is unavailable (`None`), not the global maximum relabelled.
  - A re-entrant corner peak may still grow with refinement without
    converging. `assess_peak_stress_growth` flags a
    `GrowingWithoutBoundSuspected` sequence and forces the mesh-study
    `overall_status` to `NotConverged`; `Settling` means only "no
    growth evidence in this sequence" and is not a convergence claim.
    The growth rule is a stated heuristic over peak values only and
    does not correct for unequal refinement ratios.

## 4. Element & Mesh-Quality Limitations

- **Supported structural elements** in `blackbird-structures` are
  `Bar2`, `Beam2`, `Tri3`, `Quad4`, `Tet4`, `Tet10`, and `Hex8`, with
  `Tri6` as a quadratic surface-load element (no `Tri6` volume
  formulation). `Tet10` has a stiffness/mass/stress formulation
  (`tet10_stiffness_3d`, `tet10_mass_3d` in
  `crates/blackbird-structures/src/element.rs`), is assembled in
  `assemble.rs`, is read from Gmsh (`etype=11`) and produced by the
  STEP mesher at `element_order = 2` (`Tet10`/`Tri6` in
  `step_mesh.rs`), and exports to CalculiX as `C3D10`
  (`calculix.rs`). Remaining `Tet10` limits: the CAD mesh-policy layer
  still refuses it by name
  (`MeshElementType::unsupported_reason` in
  `crates/blackbird-cad/src/mesh_pipeline.rs`, whose stated reason —
  that no `Tet10` formulation exists — is stale), and the CLI
  mesh-quality path still maps `Tet10`→`Tet4` and `Tri6`→`Tri3`
  (`crates/blackbird-cli/src/main.rs`) instead of scoring them as
  quadratic elements. `Hex20`, `Wedge6`, and `Pyramid5` are still
  refused by name: no structural formulation exists for them yet —
  use `Tet4`/`Tet10`/`Hex8` with refinement.
- **Mesh-quality metrics** (`StructMesh::quality_report` in
  `crates/blackbird-structures/src/mesh.rs`) now cover every supported
  kind, each with its own measure:
  - `Tet4`: mean-ratio quality `q` (positive-volume elements only;
    inverted/degenerate elements are counted, not scored).
  - `Tet10`: sampled minimum scaled Jacobian
    (`tet10_scaled_jacobian_min`, corner/mid-edge/Gauss samples), with
    Jacobian validation (`tet10_validate_jacobian`) governing
    inversion refusal in `StructMesh::validate`.
  - `Hex8`: corner scaled Jacobian (minimum over 8 corners).
  - `Tri3`: mean-ratio quality `q`.
  - `Quad4`: corner scaled Jacobian (minimum over 4 corners).
  - `Bar2`/`Beam2`: length statistics (min/max/mean and the
    longest/shortest element IDs); length alone says nothing about
    slenderness or buckling without the cross-section, so no warning
    threshold is invented for line elements.
  - Edge aspect ratio covers `Tet4`/`Tet10`/`Hex8`/`Tri3`/`Tri6`/`Quad4`; line
    elements are not aspect-ratio measured.
  Limits that remain: the `Hex8`/`Quad4` scaled Jacobians are
  corner-only metrics — interior distortion between corners is not
  sampled, so a good score does not prove an element valid; sampled
  Jacobian validation still governs inversion refusal. Poor-quality
  thresholds only warn; they are not validation gates. Malformed and
  non-finite elements are excluded from statistics and counted.

## 5. Verification Gaps

- **GUI visually unverified**: the CAD/results UI code paths are
  covered by unit tests, but the rendered GUI has not been visually
  verified with screenshots of a loaded results state in the current
  development environment.
- **Live external-tool fixture ran, convergence outstanding**: the
  Dell Windows fixture executed with Gmsh 4.12.1 / CalculiX 2.24
  (see §1), but mesh-study convergence and the Gmsh quality gate
  failed on that run, and a clean alpha rerun is outstanding.
- **Teammate alpha pending**: no teammate has yet run an alpha build
  end to end, so first-run usability on a weak machine is unproven.

## 6. Host Resource Constraints

- **Parallel GPU tests**: on Windows, `blackbird-ui` tests must run
  with `$env:RUST_TEST_THREADS='1'` to prevent wgpu adapter
  deadlocks.
