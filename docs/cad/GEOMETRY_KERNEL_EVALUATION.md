# Geometry Kernel Evaluation and Architecture Decision

- Date: 2026-12-24
- Audit HEAD: `44c835c`
- Related: `BASELINE_AUDIT.md`, `CAD_FEATURE_GAP_MATRIX.md`,
  `IMPLEMENTATION_ROADMAP.md`
- Decision status: **proposed for review** (Milestone 0 deliverable; no code
  changed by this decision)

## 1. Problem

Blackbird currently has no exact geometry kernel. All in-process geometry is
a validated triangle mesh (`ValidatedMesh`). The native STEP reader/writer
(`step.rs`) is a tessellated representation (planar faces, 15° cylindrical
tessellation). Exact B-rep operations (STEP import/export/edit, booleans,
fillets, shells) are delegated to one-shot external `freecadcmd` / `gmsh`
processes in `step_brep.rs`.

The programme requires a professional CAD modeller: parametric document,
sketching, B-rep feature operations, stable topological naming, assemblies,
and CAD-to-mesh traceability. That needs an exact geometric kernel behind a
replaceable, backend-neutral interface. This document evaluates the options
and records the recommended architecture.

## 2. Hard constraints from the project and plan

1. **Licence and oracle boundary** (AGENTS.md section 4, plan Part 1):
   GPL/LGPL tools — SU2, OpenFOAM, OpenLB, waLBerla, XFOIL, AVL, Gmsh,
   FreeCAD — are external validators or separate CLI processes only. Never
   link, vendor, or copy them.
2. **Do-not-take crates** (AGENTS.md section 4): `occt-sys`,
   `opencascade-rs`, `fornjot`, `hdf5`, `ocl`, `vulkano`, `rust-gpu`,
   `gpgpu`, and others are banned as dependencies.
3. **Local-first / no new risky dependency** without review; rule 15 of the
   plan forbids commit/push without explicit permission.
4. **Fail loudly**: an unavailable backend, unsupported geometry type, or
   kernel refusal must produce a structured, actionable error; never silently
   degrade exact geometry to a mesh or drop unsupported faces.
5. **Reproducibility and provenance**: same document + inputs must produce
   the same geometry identity/tessellation hash; kernel name/version must be
   recorded.
6. **Targets**: Dell G15 (i5-13450HX, RTX 3050 6 GB, 24 GB, Windows 11) and
   Linux; headless/CI-compatible; optional GUI.
7. **Do not claim SolidWorks/CATIA/ANSYS parity** (plan Part 0).

## 3. Options evaluated

### Option A — OCCT via FreeCAD external process (recommended initial backend)

Use FreeCAD's headless `freecadcmd` as a separate process. A generated or
managed Python script drives FreeCAD's `Part` / `BRep` / `Import` APIs
(which wrap Open CASCADE Technology, OCCT) to create exact primitives,
sketch-based extrusion/revolve/sweep/loft, booleans, fillets/chamfers,
shells, transforms, tessellation, STEP AP242/214/203 import/export, and
measurement. The Rust side speaks a versioned JSON request/response protocol
to a worker process and validates outputs.

- **Strengths**
  - Mature exact B-rep kernel (OCCT) with the broadest feature coverage
    available under a permissible boundary: booleans, fillets, shells,
    sweeps, lofts, STEP AP242/214/203, IGES (via FreeCAD), assembly documents.
  - No linking of LGPL/GPL code into Blackbird; respects the oracle boundary
    exactly as `step_brep.rs` already does.
  - A prototype already exists in `step_brep.rs` (script generation, path
    escaping, STEP header validation, external-process invocation, B-rep
    edit ops).
  - Cross-platform (Windows and Linux installers exist), Python-scriptable
    without a compiled bridge, easy to record version/provenance.
  - Keeps the Rust workspace dependency-free of kernel crates; easy to
    replace later behind the same interface.
- **Weaknesses**
  - External tool not installed on the audit host (`freecadcmd` NOT FOUND);
    execution tests cannot run locally until installed or provided in CI.
  - Process start-up latency per call; needs a persistent worker or careful
    batching for interactive recompute performance.
  - Python API surface is FreeCAD-version-dependent; needs capability probe
    and version pinning (`Gmsh` is already pinned at 4.12.1 for the mesh
    path; FreeCAD must get a documented tested version).
  - Topological names returned by OCCT are index-like and not stable across
    rebuilds; persistent naming must be implemented in Blackbird, not
    inherited from FreeCAD.
  - Distribution: users must install FreeCAD separately; the alpha bundle
    cannot ship it under this project's licence policy. Errors must say
    exactly what to install.
  - Timeout/cancel/cleanup of a child process must be built (none exists in
    `step_brep.rs` today).
- **Verdict**: best initial backend under the constraints. It delivers the
  full exact-B-rep feature set with the least new code and no licence risk,
  and the existing prototype proves the boundary works.

### Option B — OCCT compiled C++ helper executable (external process, OCCT linked into the helper)

Build a standalone helper binary (C++, linking OCCT) that Blackbird launches
as a separate process and talks to over the same JSON protocol.

- **Strengths**: much faster than Python startup; direct OCCT API for
  precise control (topology IDs, tessellation parameters, tolerances);
  no Python runtime dependency; a single protocol can serve both
  backends.
- **Weaknesses**: the project would need to build/distribute an OCCT-linked
  helper (LGPL dynamic-linking obligations, large binary, Windows MSVC +
  Linux build matrix, toolchain maintenance); no existing code/CI for it;
  violates the spirit of "separate CLI process only" unless the helper is
  clearly a separate program; licensing and packaging review needed;
  expertise/time cost is high for Milestone 1.
- **Verdict**: keep as the **performance fallback** behind the same
  backend-neutral protocol if FreeCAD process latency or Python limitations
  become blocking. Not chosen first.

### Option C — Commercial kernels (Parasolid, ACIS, C3D, CGM, etc.)

- **Strengths**: industry-grade robustness and support.
- **Weaknesses**: commercial licence cost and redistribution restrictions
  incompatible with an open-source MIT/Apache project; not available on this
  host; cannot be validated here.
- **Verdict**: rejected.

### Option D — Pure-Rust or in-process kernel crates (Truck, Fornjot, csgrs, manifold, parry, etc.)

- **Strengths**: single language, fast iteration, no external install.
- **Weaknesses**:
  - `fornjot`, `occt-sys`, `opencascade-rs` are on the project's do-not-take
    list.
  - Truck (B-rep) is young, far from OCCT feature coverage (robust booleans,
    fillets, STEP AP242 assemblies), and would make the programme's exact
    geometry gaps permanent.
  - csgrs/manifold are mesh CSG libraries, not exact B-rep: they would
    repeat the current mesh-vs-solid confusion the plan forbids.
  - No candidate provides fillet/shell/STEP AP242 exchange/assembly support
    at the level the plan requires, and none can be adopted without a
    licensing/architecture review the plan says not to rush.
- **Verdict**: not suitable as the primary backend now. Revisit only if a
  mature permissively licensed Rust B-rep kernel emerges and passes the
  verification benchmarks; the backend-neutral interface keeps that option
  open.

### Option E — Roll our own exact B-rep kernel

- **Verdict**: rejected. The geometry kernel is a multi-decade engineering
  effort; building one is outside the programme's realistic scope and would
  delay every downstream milestone.

### Option F — Mesh-only (keep current path, add mesh booleans)

- **Verdict**: rejected as the primary path. The plan explicitly distinguishes
  mesh booleans from B-rep booleans and exact CAD solids from meshes.
  Mesh processing remains for display, validation, STL/OBJ/3MF/GLB, and
  volume-mesh handoff via Gmsh, but cannot satisfy exact geometry, stable
  topological naming, or face-bound simulation semantics.

## 4. Decision (ADR-0001)

**Adopt a backend-neutral geometry kernel interface in
`crates/blackbird-cad/src/kernel/` and implement the first backend as an
external FreeCAD (`freecadcmd`) worker speaking a versioned JSON protocol.
Use external Gmsh (already integrated in `blackbird-structures` and
`step_brep`) for volume meshing. Keep OCCT-in-C++-helper as the replacement
backend behind the same interface if needed. Do not add kernel crates to
Cargo.toml.**

Why this fits the project: it satisfies every hard constraint (no linked
GPL/LGPL code, no banned crates, no licence cost), it reuses the external
process boundary already proven in `step_brep.rs`, it covers the full B-rep
feature set needed by the roadmap, and it is replaceable because the
interface is ours. The cost is an install dependency and process latency,
both manageable with a persistent worker, capability probing and actionable
errors.

## 5. Interface design (target for Milestone 1)

### 5.1 Rust-side module layout (planned)

```text
crates/blackbird-cad/src/kernel/
  mod.rs        GeometryKernel trait, KernelId, KernelInfo, capabilities
  protocol.rs   versioned GeometryRequest / GeometryResponse JSON types
  error.rs      KernelError (Unavailable, Unsupported, Timeout, Cancelled,
                InvalidOutput, Protocol, Backend)
  external.rs   ExternalKernel: worker lifecycle, temp dir, timeout, cancel,
                cleanup, validation of returned tessellation/STEP
  freecad.rs    FreeCAD backend: capability probe, script templates,
                request encoding
  mock.rs       test-only scripted backend for deterministic protocol tests
  naming.rs     persistent topological naming (later milestone; placeholder
                types now)
```

`GeometryKernel` is object-safe and synchronous at the Rust API level, with a
cancellation token argument (`&CancelToken`-style from `blackbird-core`) on
long operations so the daemon/UI can cancel. Async wrapping can stay in the
adapter layer.

### 5.2 Protocol rules

- JSON on stdin/stdout or a request/response file pair; one request per file
  or newline-delimited message, versioned with `"protocol": "bb-geom/1"`.
- Every request: `request_id`, operation, typed parameters (SI metres,
  radians), document/feature references, output options (tessellation
  tolerance, format paths), timeout/limits.
- Every response: `ok` or structured error `{code, message, field,
  backend, backend_version}`; geometry outputs include file paths/hashes,
  measured values, topology inventory (for naming) and tessellation
  statistics; backend name/version recorded for provenance.
- **Timeout** per call (default configured, never infinite), **cancel**
  kills the child on token signal, **temp dir** per request under the OS temp
  dir or a workspace cache with cleanup on drop, **size limits** on outputs
  and on input scripts, **validation** of every returned mesh through the
  existing mandatory `ValidatedMesh` checks, **no silent fallback**: if the
  backend is missing, error says which executable/package is needed and how
  to install it.
- **Determinism**: tessellation parameters are explicit; geometry hash is
  recorded; same request on the same backend/version must reproduce the
  same tessellation hash (or the difference is reported).
- **Security**: request parameters are never interpolated raw into scripts;
  use a structured parameter file read by the worker script and validated
  path handling (extend the existing `py_string_literal` discipline).

### 5.3 Capability probing

At first use the backend reports: backend name/version, supported operations
(for each: implemented or unsupported), supported exchange formats and
schemas, tessellation control, whether assemblies/documents are usable. The
`GeometryKernel` trait exposes `capabilities()` so preflight and UI can
refuse unsupported requests **before** launching a process, naming the
operation and the backend limitation.

## 6. What must not change

- All existing mesh formats, validation rules, CAD parametric builders,
  aircraft/vehicle builders, STEP header validation, Gmsh msh v2 parsing, and
  external `step_brep` commands keep working identically.
- No new dependencies in `Cargo.toml` for Milestone 1 beyond existing
  workspace crates (protocol is serde/serde_json already present).
- GPL/LGPL tools stay external processes; nothing is vendored or linked.
- The unmodded byte-identical/run-hash guarantees of the existing engine are
  unaffected because the kernel is additive until a scene/document opts in.

## 7. Risks and mitigations

| Risk | Mitigation |
|---|---|
| FreeCAD not installed on user/CI host | Actionable error naming install; tests use `mock` backend plus opt-in integration tests gated on `freecadcmd` availability; CI job only where tool exists |
| Process start-up latency | Persistent worker process (started lazily, idle timeout, killed on drop) with request pipelining in a later Milestone 1 step |
| FreeCAD API/version drift | Capability probe, record backend version in provenance, pin the tested version in docs, refuse unknown critical responses |
| Topology index instability | Blackbird-owned persistent naming layer (Milestone 2), never expose raw OCCT indices as stable IDs |
| Script injection via paths/parameters | Structured parameter JSON + Python literal escaping, fixed script templates |
| Output geometry invalid or partial | Validate every returned mesh/STEP with existing mandatory checks; `InvalidOutput` refusal names the defect |
| Scope explosion | Milestones 1–9 staged with review gates per plan; Milestone 0 is this audit only |

## 8. Rejected shortcuts

- **Treating meshes as B-rep solids**: forbidden by the plan and the honest
  labelling rule.
- **Calling `cad build` / mesh feature tree "parametrics"** for the new
  programme: it is mesh generation, not an exact parametric document.
- **Linking OCCT via a crate**: banned by the do-not-take list and the
  licence boundary.
- **Declaring FreeCAD features verified without running them**: this host
  has no `freecadcmd`; Milestone 1 tests must distinguish mock-backed
  protocol tests from tool-present integration tests, and the final report
  must say which ran.

## 9. Status and next step

- This evaluation and ADR are **implemented as documentation** (Milestone 0).
- **Not yet implemented**: `kernel/` module, backend protocol, FreeCAD
  scripts, persistent worker, naming layer.
- Next step is Milestone 1, contingent on explicit user review and commit
  permission (plan rule 15): build the kernel interface, protocol, mock
  backend and external FreeCAD adapter, with tests and actionable
  missing-tool errors.
