# Parametric L-Shaped Mounting Bracket Example

This reproducible example uses Blackbird's real library APIs (`blackbird-cad` + `blackbird-structures`) — no hard-coded triangle meshes or mock results.

## Files
- `l_bracket_params.json` — `LBracketParams` (SI metres, Newtons)
- `engineering_setup.json` — `EngineeringModel` (`bb-engineering/1`, `Al 7075-T6`, `FixedSupport_01`, `LoadFace_01`)
- `mesh_study_config.json` — `MeshStudyConfig` (3-level `tet4` refinement study)

## External Requirements (Separate Child Processes)
To execute the exact B-rep recompute and Gmsh volume meshing:
```powershell
.\scripts\setup-external-tools.ps1
```
Without Python `cadquery-ocp` and `gmsh`, exact-kernel tests explicitly skip (`SKIP`) rather than substituting fake geometry. CalculiX (`ccx`) independent verification is optional and not yet executed on hosts without `ccx`.

## Rust Library Entry Points
```rust
use blackbird_structures::{
    build_l_bracket_document, run_structural_workflow, run_mesh_study,
    LBracketParams, MeshStudyConfig,
};
```
1. Construct document: `build_l_bracket_document(&params, kernel, cad_dir, &cancel)`
2. Single structural solve: `run_structural_workflow(&mut model.document, &model.part_id, kernel, out_dir, None, &cancel)`
3. 3-level convergence study: `run_mesh_study(&mut model.document, &model.part_id, kernel, &study_cfg, study_dir, None, &cancel)`

## Interactive GUI Workflow
Open **Model → CAD/CAE Bracket Workbench…** (or `Ctrl+K` Command Palette) in `blackbird-ui`:
- **Sketcher / Feature Tree**: edit parametric dimensions, suppress/restore features, undo/redo, save/open `.bbdoc.json` atomically (`*` marks unsaved changes).
- **Topology**: filter by `Face`/`Edge`/`Vertex`/`Body` and assign persistent named selections (no fake `F0`/`F1` placeholders; `Ambiguous`/`Lost` blocks preflight).
- **Sim Setup**: validate preflight and trigger background **Run Structural Analysis** with cooperative **Cancel**.
- **Mesh Study**: configure refinement levels and run background **Run Mesh Study** with displacement & von Mises plots and explicit Richardson/GCI omission warnings.
- **Results**: load a saved `results.json` (`bb-workflow-results/1`) to inspect displacement, elemental von Mises stress, equilibrium residuals, and safety factor summary.

> **Honest host note (2026-12-25):** On hosts without `cadquery-ocp`, `gmsh`, or `ccx`, the GUI reports a named missing-kernel error instead of fabricating geometry or results. Accuracy gates **S2** and **S4** remain **RED**; **S3** is **GREEN** (see README gate table).
