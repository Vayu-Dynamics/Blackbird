# Milestone 40–50% — Validation Report

- **Date:** 2026-12-25
- **Repository:** `F:\Blackbird` (`https://github.com/Vayu-Dynamics/Blackbird.git`)
- **Base Commit:** `0013ec6` + preserved in-flight surface-load work + this integration pass
- **Host:** Windows 11 MSVC (`x86_64-pc-windows-msvc`), Rust `1.98.1`, build target `E:\bb-target` (41.31 GB free on `E:`)

## 1. Automated Verification Results (Separated by Category)

### A. Unit & Library Tests (Executed on Dell Windows MSVC Host)

| Crate / Binary | Filter | Passed | Failed | Ignored | Duration |
|---|---|---:|---:|---:|---:|
| `blackbird-cad` (`blackbird_cad-772d5cf21586f847.exe`) | all lib | **254** | 0 | 0 | 0.46 s |
| `blackbird-structures` (`blackbird_structures-2ebee170d560a01c.exe`) | all lib | **168** | 0 | 0 | 2.64 s |
| `blackbird-ui` (`blackbird_ui-a0b6ab01baca08a0.exe`) | `cad_` (`cad_jobs`, `cad_panel`, `cad_workspace`) | **13** | 0 | 0 | 0.08 s |
| `blackbird-ui` (`blackbird_ui-a0b6ab01baca08a0.exe`) | `sketch_view::` | **3** | 0 | 0 | 0.00 s |
| `blackbird-ui` (`blackbird_ui-a0b6ab01baca08a0.exe`) | `workspace::` | **15** | 0 | 0 | 0.00 s |

### B. External-Tool Integration Tests (NOT Executed Here)

| Tool | Status | Reason |
|---|---|---|
| Python `cadquery-ocp` (`OCP`) | **NOT RUN (Absent)** | Not installed on this host |
| `freecadcmd` | **NOT RUN (Absent)** | Not installed on this host |
| `gmsh` | **NOT RUN (Absent)** | Not installed on this host |
| CalculiX (`ccx`) | **NOT RUN (Absent)** | Not installed on this host |

No external-tool test was mocked or counted as passed.

### C. Accuracy Gates

- **S2, S3, S4:** Remain **RED** (unchanged; outside this milestone).

## 2. Specific Fixes Verified During This Pass

- `crates/blackbird-structures/src/workflow.rs`: Fixed missing `BTreeMap` import and moved `structural` borrows in pre-existing uncommitted unit tests (`168/168` passed).
- `crates/blackbird-cad/src/document.rs`: Made `push_undo` `pub(crate)` so `document_kernel.rs` compiles cleanly.
- `crates/blackbird-cad/src/topological_rebind.rs`: Fixed test import typo `TopologyNameStore` -> `TopologicalNameStore`.
- `crates/blackbird-ui/src/cad_jobs.rs`: Added background cancellable job runner (`&kernel`, `CancelToken`, honest stage tags; unit tests pass).
- `crates/blackbird-ui/src/cad_panel.rs`: Removed fabricated pre-seeded `F0`/`F1` selections, added `Face`/`Edge`/`Vertex`/`Body` filter, wired real Run/Cancel buttons, wired `WorkflowResults::load` (`Option`/`Debug` fields formatted honestly), added atomic temp-then-rename save and `is_dirty` flag.
- `crates/blackbird-structures/src/mesh_study.rs`: Guarded `compute_richardson` against implausible apparent order `p > 10.0` and added explicit uniform-refinement / singularity warnings.

## 3. Honest Readiness Verdict

- **Build & Unit Tests:** **GREEN** for `blackbird-cad` (254/0), `blackbird-structures` (168/0), and `blackbird-ui` `cad_` (13/0).
- **End-to-End External CAD/Gmsh/FEA Proof:** **Pending** a host with `cadquery-ocp`, `gmsh`, and `ccx`.
- **No commits or pushes were performed** (per repository rules — awaiting user approval).
