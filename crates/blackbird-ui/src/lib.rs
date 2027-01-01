// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Blackbird 3D Viewport & Engineering UI (`blackbird-ui`).
//! Client of `blackbird-core` & `blackbird-solvers`; no solver logic inside UI
//! (solving goes through the shared `run_scene` seam, see `solve_panel`).

pub mod app_helpers;
pub mod autosave;
pub mod bracket_results;
pub mod cad_jobs;
pub mod cad_panel;
pub mod cad_rows;
pub mod camera;
pub mod design;
pub mod edit_history;
pub mod extensions_manager;
pub mod gizmo;
pub mod icon_fonts;
pub mod inspector_panel;
pub mod measures;
pub mod launcher_panel;
pub mod lbm_panel;
pub mod mesh_field;
pub mod q_window;
pub mod remote_panel;
pub mod rigid_view;
pub mod run_file;
pub mod sketch_view;
pub mod solve_panel;
pub mod styled_plot;
pub mod ui_kit;
pub mod versioning_panel;
pub mod viewport;
pub mod vtu;
pub mod workbench;
pub mod cad_workspace;
pub mod workspace;
