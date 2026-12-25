# Milestone 40–50% — Initial Repository & Integration Audit

- **Date:** 2026-12-25
- **Repository:** `F:\Blackbird` (`https://github.com/Vayu-Dynamics/Blackbird.git`)
- **Branch / HEAD:** `main` at `0013ec6` (synced with `origin/main`)
- **Host:** Windows 11 MSVC (`x86_64-pc-windows-msvc`), Rust `1.98.1`, RTX 3050 Laptop 6 GB, 2.45 GB free on `F:`

## 1. Uncommitted In-Flight Work Found (Preserved)

Before modifying any code, `git status` showed five modified tracked files from in-progress surface-load work:

- `crates/blackbird-cad/src/document_kernel.rs` (+107 lines: `FaceLoadSpec` validation & JSON round-trip unit tests)
- `crates/blackbird-structures/src/lib.rs` (3 lines)
- `crates/blackbird-structures/src/step_mesh.rs` (+280 lines: `surface_quads`, `surface_area`, `integrate_surface_load`)
- `crates/blackbird-structures/src/workflow.rs` (+220/-47 lines: consistent load integration over `Tri3`/`Quad4` boundary groups)
- `crates/blackbird-structures/tests/exact_workflow.rs` (+1 line: `face_loads: Vec::new()`)

Two untracked local notes exist and were left untouched:
- `NEXT_STEPS_2026-12-22.md`
- `UI_UX_DESIGN_PROMPT_2026-12-22.md`

## 2. External Tool Availability on This Host

| Tool | Status | Impact |
|---|---|---|
| Python `cadquery-ocp` (`OCP`) | **Absent** | Exact B-rep recompute cannot execute here (`SKIP` / honest error) |
| `freecadcmd` | **Absent** | Fallback exact kernel unavailable |
| `gmsh` | **Absent** | Volume meshing cannot execute here |
| CalculiX (`ccx`) | **Absent** | Independent external solver comparison not run here |

No external tool test may be mocked or reported as passed.

## 3. Existing Capabilities vs. Concrete Integration Gaps

| Subsystem | Current State (at `0013ec6`) | Real Gap to Close in This Milestone |
|---|---|---|
| **2D Parametric Sketcher** | `sketch_editor.rs` + `sketch_view.rs` + `sketch_feature.rs` built and tested | Sketch edits in UI push to `CadDocument` via `add_sketch_extrude_feature`; document dirty tracking needed |
| **Parametric Feature Tree** | `document.rs` + `cad_panel.rs` (rebuild, suppress/restore, undo/redo, JSON save/open) | `save_document` is not atomic (direct `fs::write`); no explicit `is_dirty` unsaved-change indicator |
| **Topology Picking & Naming** | `selection.rs` + `topological_rebind.rs` + `cad_workspace.rs` built and tested | `cad_panel.rs` pre-seeds `"F0"`/`"F1"` without real `KernelTopology`, lacks `Face`/`Edge`/`Vertex`/`Body` filter buttons, and lacks `rebind_names_after_rebuild` trigger & `Ambiguous`/`Lost` preflight check for referenced load/support faces |
| **Surface Load Integration** | In-flight uncommitted edits add `FaceLoadSpec` (`TotalForce`, `UniformPressure`, `Traction`) and `Quad4`/`Tri3` quadrature | Preserve edits and verify via `blackbird-cad` + `blackbird-structures` tests |
| **Background Execution (Analysis)** | `exact_job.rs` (`ExactJobRunner`) exists; `cad_panel.rs` has **no** Run/Cancel buttons or worker | Add `crates/blackbird-ui/src/cad_jobs.rs` running `run_structural_workflow` and `run_mesh_study` asynchronously with `CancelToken` and honest stage reporting (`Queued`/`Recomputing`/`Meshing`/`Solving`/`PostProcessing`/`Completed`/`Failed`/`Cancelled`) |
| **Mesh Study & Convergence** | `mesh_study.rs` built with Richardson/GCI and unit tests; `cad_panel.rs` has config sliders + 1 displacement plot | Wire real **Run Mesh Study** + **Cancel** buttons, document/guard cube-root `r` assumption in `compute_richardson`, show stress plot, `h` vs element count plot, and explicit GCI omission warnings |
| **Results Viewer** | `bracket_results.rs` loads `bb-workflow-results/1`; `cad_panel.rs` Results tab only shows `AnalysisStatus` badge | Wire `WorkflowResults::load` into `cad_panel.rs` Results tab (real displacement, von Mises, equilibrium residuals, FoS/failure summary, field selector, averaging transparency) |
| **Accuracy Gates (S2/S3/S4)** | **RED** | Out of scope for this milestone; remain honestly reported as **RED** |

## 4. Disk & Build Constraints

- Drive `F:` has **2.45 GB free**; avoid `RUSTFLAGS='-D warnings'` duplicate dependency caches and keep builds targeted (`-p blackbird-cad`, `-p blackbird-structures`, `-p blackbird-ui`).
- Always invoke `F:\Blackbird\scripts\cargo-msvc.ps1` on Windows MSVC.
- Always run `blackbird-ui` tests with `$env:RUST_TEST_THREADS='1'`.
