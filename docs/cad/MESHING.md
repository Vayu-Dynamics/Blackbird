# CAD-to-Mesh Pipeline and Traceability

Module: `crates/blackbird-cad/src/mesh_pipeline.rs`
Schema for identity: `MESH_IDENTITY_SCHEMA_VERSION = "bb-mesh-identity/1"`.
Gmsh pinned version: `GMSH_PINNED_VERSION = "4.12.1"`.
Status: policy/identity/quality `automated-test-passed`; real Gmsh execution
not run on this host (`gmsh` absent) — plan and command construction are
tested with mock command paths; missing tool returns an actionable error.

## Element support matrix

`element_support_matrix()` / `ensure_element_supported()`:

- Supported: `Bar2`, `Beam2`, `Tri3`, `Quad4`, `Tet4`, `Hex8` — matching the
  structural solver's `ElementKind` formulations.
- Refused by name (`unsupported_reason`): `Tet10`, `Hex20`, `Wedge6`,
  `Pyramid5` — no structural formulation exists in the workspace yet; Gmsh
  being able to generate them is not treated as solver support.

## Mesh policy

`MeshPolicy { element_family, global_size_m, min_size_m, max_size_m, order,
local_refinements: Vec<LocalRefinement{target_name, size_m}>,
curvature_angle_deg, growth_rate }`.

`validate()` enforces finite positive sizes, `order == 1` only (higher orders
are refused by name), min <= max, positive refinement sizes, valid curvature
angle/growth rate. `plan_gmsh_step_mesh(GmshStepRequest)` maps policy to an
external Gmsh command (`max_size_m` is the effective `-clmax`), refusing
local refinements/curvature/growth fields in this one-command STEP->MSH slice
rather than silently dropping them. `run_gmsh_plan` runs the planned command
and returns a `MeshPipelineError::ToolUnavailable`-style actionable error when
Gmsh is missing.

The pre-existing `blackbird-structures::mesh` (`generate_box_geo`,
`generate_mesh`, `parse_gmsh_msh2`) remains unchanged.

## Quality metrics

`QualityElementInput`, `assess_mesh_quality(inputs, thresholds)` with
thresholds validated before assessment. Per-family helpers document their
formulas:

- `tet4_signed_volume(p)` and `tet4_quality(...)` (signed volume/Jacobian,
  aspect/edge checks),
- `tri3_quality`, `quad4_quality`, `hex8_quality`, `bar_quality`.
- `ElementQuality` / `MeshQualityReport` report per-element metrics and
  counts; negative/degenerate elements are flagged by element id.

## CAD-to-mesh identity

`MeshIdentity { schema_version, cad_faces: Vec<CadFaceRecord>, ...
boundary_tags: Vec<BoundaryFaceTag>, node_tags: Vec<NodeTag> }` with
`face_id_for_mesh_entity` and `mesh_entities_for_face` lookups and JSON
round-trip. Tags carry CAD face IDs, mesh entity IDs, physical group names;
unmapped entities are not invented. This is an annotation packet; it does not
yet write Gmsh physical groups automatically from the CAD document.

## Entity resolution

`resolve_entity_map(references, known_targets)` returns `EntityResolution {
attached, unattached }`; named selections whose group/component/face is not
in `KnownTargets` appear in `unattached` by name (never silently dropped or
merged).

## Not implemented

- Real Gmsh run/validation on this host; Gmsh `.msh` writing of identity tags.
- Local/curvature/growth refinements in the Gmsh plan (refused by name).
- Higher-order, wedge, pyramid and shell element generation (refused by name).
- Boundary-layer refinement and body/face/edge-specific sizing beyond the
  single global size + refused fields.
- Mesh quality viewport highlighting and dedicated Mesh Inspection UI panel.
