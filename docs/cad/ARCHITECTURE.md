# CAD/CAE Architecture (programme additive layer)

Date: 2026-12-24. Base commit `44c835c`, uncommitted additive work.
No commit, push or publish performed.

## Layers

```text
blackbird-cad
  kernel/            exact-geometry seam (backend-neutral, external worker)
  document.rs        parametric document / feature graph / topological names
  sketch_advanced.rs advanced 2D sketch entities, constraints and profiles
  assembly_document.rs assembly tree, mates, DOF, AABB interference, BOM, explode
  mesh_pipeline.rs   mesh policy, element support, identity tags, quality, Gmsh plan
  exchange.rs        format capability matrix, explicit units, atomic save/recovery
  step.rs / step_brep.rs / gltf.rs / vehicles.rs (pre-existing, unchanged)
        │
        ▼
blackbird-structures
  material.rs        existing 0.1.0 material schema/loader (unchanged)
  material_v2.rs     additive bb-material-ext/1 packet (provenance, tables, curves)
  failure.rs         failure criteria + safety-factor display bands (yield screening)
  dof_estimator.rs   DOF/memory estimate with named refusal
  postprocess.rs     deformation scale, averaging transparency, probes, display bands
  nonlinear.rs       bilinear 1D plasticity, Neo-Hookean, penalty contact (pre-existing)
  composites.rs / buckling.rs / thermal.rs / fatigue.rs / fracture.rs / dynamics.rs /
  explicit.rs / optimize.rs / particles.rs / solve.rs / recover.rs (pre-existing)
        │
        ▼
blackbird-ui
  cad_workspace.rs   headless CAD/CAE workspace descriptors + serializable view state
  workspace.rs       pre-existing shell workspace/action-registry model (restored unchanged)
```

## Data flow (intended)

1. **Exact geometry request** -> `GeometryKernel` trait (`kernel/mod.rs`) with
   `bb-geom/1` request/response (`kernel/protocol.rs`). The first backend is
   `ExternalKernel` driving `freecadcmd` as a child process in a private temp
   directory; `MockKernel` is the deterministic test backend. Missing tools
   return `KernelError::Unavailable` with an install hint; nothing silently
   substitutes a mesh.
2. **Document** (`document.rs`) stores parts, features, parameters, imported
   source provenance (`PartSource` with format/path/sha256), rollback index and
   topological-name anchors. `recompute` evaluates active features through the
   in-repo triangulated evaluators and records per-feature statuses; a failed
   feature leaves the prior valid node and document unchanged. **The document
   recompute is not yet connected to the external exact kernel**; Boolean and
   the surface/unsupported operations are labelled `DesignOnly` and refused by
   name.
3. **Assembly** (`assembly_document.rs`) solves rigid transforms from mates,
   reports DOF/ranking/over-constraint, AABB interference pre-screen, BOM
   (missing mass is `None`), and display-only exploded views.
4. **Mesh pipeline** (`mesh_pipeline.rs`) validates policy, refuses unsupported
   element families (Tet10/Hex20/Wedge6/Pyramid5), tags CAD face/node identity
   (`bb-mesh-identity/1`), assesses quality per family, plans the external Gmsh
   command with an actionable missing-tool error, and resolves named entities
   reporting unattached ones by name.
5. **Materials** keep the existing `materials/*.json` `0.1.0` records; the
   additive `bb-material-ext/1` packet adds per-property provenance, temperature
   tables (interpolation in range only, extrapolation refused) and
   engineering->true/plastic conversion (refuses pre-yield points).
6. **Structural evaluation** keeps the existing solver elements (Bar2, Beam2,
   Tri3, Quad4, Tet4, Hex8), then post-processes through `postprocess.rs` and
   assesses acceptance through `failure.rs` (display bands are not acceptance
   criteria). DOF/memory refusal happens before allocation
   (`dof_estimator.rs`).
7. **Exchange** (`exchange.rs`) reports exact vs tessellated formats and what
   metadata is dropped; atomic save keeps `.bak`; corrupt primary is refused
   unless explicit backup recovery is requested and succeeds.
8. **UI** `cad_workspace.rs` is descriptors/state only; it runs no solver or
   geometry work. It is not yet rendered as dedicated egui panels.

## Dependency and licence rules

- No new kernel Cargo dependencies.
- GPL/LGPL tools (`freecadcmd`, `gmsh`, `ccx`) are external child processes
  only (AGENTS.md section 4).
- Existing JSON shapes/hashes are untouched by the additive modules; new
  documents/packets carry their own schema versions.

## Honest boundary

The in-repo feature evaluator is triangulated geometry for display/basic
volumes; only the `kernel` seam represents exact B-rep, and its real FreeCAD
execution is **not run-proven on this host** (`freecadcmd` absent). See
`KNOWN_LIMITATIONS.md` and `VERIFICATION_STATUS.md`.
