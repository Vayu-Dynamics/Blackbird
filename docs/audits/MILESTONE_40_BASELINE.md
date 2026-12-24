# Milestone 40% — Repository Baseline Audit

- **Date:** 2026-12-25
- **Base Commit:** `d725044` (`M0: consistent face load integration, moment equilibrium check, cancellable Gmsh worker, milestone architecture and defect register`)
- **Host:** Windows MSVC (`x86_64-pc-windows-msvc`), Rust `1.98.1`, Intel Core i5-13450HX, RTX 3050 Laptop 6 GB, 24 GB RAM

## 1. Existing Assets Reused (No Duplication)

| Area | Existing Module | Status |
|---|---|---|
| 2D Sketch & Constraints | `crates/blackbird-cad/src/sketch.rs`, `sketch_advanced.rs` (20 constraints, LM solver), `sketch_editor.rs` (session, undo/redo, snapping, H/V inference) | `built` / tests passing |
| Interactive Sketch UI | `crates/blackbird-ui/src/sketch_view.rs` (`SketchViewState`, thin egui panel) | `built` / uncommitted working tree |
| Parametric Document | `crates/blackbird-cad/src/document.rs`, `document_kernel.rs`, `feature_tree.rs` | `built` / tests passing |
| Exact Geometry Kernel | `crates/blackbird-cad/src/kernel/{mod,protocol,external,occt,freecad,mock,cache}.rs` | `built` / OCCT external worker |
| Meshing Pipeline | `crates/blackbird-cad/src/mesh_pipeline.rs`, `crates/blackbird-structures/src/step_mesh.rs`, `scripts/bb_gmsh_worker.py` | `built` / cancellable + Tri3 face groups |
| Consistent Face Loads & Equilibrium | `crates/blackbird-structures/src/workflow.rs` (`uniform_face_nodal_forces` + force & moment equilibrium checks landed in `d725044`) | `built` / tests passing |
| Convergence Assessment | `crates/blackbird-structures/src/convergence.rs` (`assess_convergence`, `ConvergenceSample`, `ConvergenceReport`) | `built` / missing orchestration layer |
| CAD/CAE Workspace & Results | `crates/blackbird-ui/src/cad_workspace.rs`, `bracket_results.rs`, `mesh_field.rs`, `main.rs` | `built` / UI shell overhauled |

## 2. Missing Deltas Targeted by Milestone 40%

1. **Parametric L-shaped mounting bracket** (`LBracketParams` + `build_l_bracket_document_preview` / `build_l_bracket_document` built from actual sketch/extrude/hole/fillet features with `FixedSupport_01` and `LoadFace_01` anchors).
2. **Automated mesh refinement & convergence orchestration** (`mesh_study.rs`: `MeshStudyConfig`, validation, 3+ level runner over `run_structural_workflow`, Richardson extrapolation + GCI only when monotonic, geometry/BC hash invalidation).
3. **Topology selection & stale-analysis state** (`cad_workspace.rs`: `AnalysisStatus`, `PersistentSelection`, `CadTopologySelectionState` with headless tests).
4. **End-to-end L-bracket example** (`examples/structural/l_bracket/`).
5. **Reports** (`docs/MILESTONE_40_REPORT.md`, `docs/IMPLEMENTATION_STATUS.md` update).

## 3. Baseline Test Results (Measured 2026-12-25)

- `.\scripts\cargo-msvc.ps1 test --package blackbird-cad --locked`: **225 lib tests passed, 0 failed**
- `.\scripts\cargo-msvc.ps1 test --package blackbird-structures --locked`: **153 lib + 4 `cad_bridge` + 1 `cad_cae_workflow` + 4 `exact_workflow` passed, 0 failed**
- Note: external tools check on this host:
  - `.tools\venv\Scripts\python.exe`: **absent**
  - Global Python `OCP`: **missing**
  - Global Python `gmsh`: **missing**
  - `freecadcmd`, `gmsh`, `ccx` on `PATH`: **absent**
  - Tool-gated tests skip explicitly when external tools are absent; no mock substitutes for real kernel/solver runs.

## 4. Known Accuracy Gates (Unchanged)

- **S2** (Ladson NACA 0012 drag): **RED**
- **S3** (grid study): **RED**
- **S4** (GPU cylinder drag): **RED**
- **CalculiX (`ccx`)** independent FEA comparison: **unverified** (`ccx` absent)
