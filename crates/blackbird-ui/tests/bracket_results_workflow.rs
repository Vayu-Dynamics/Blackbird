// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Real-tool test of the bracket results view.
//!
//! The bracket document is built and solved by the verified
//! OCCT -> Gmsh -> solver workflow (`blackbird-structures`). The saved model
//! is then loaded through the application's results-view state and rendered
//! through its real egui display path. The test asserts that every value the
//! view displays matches the solver's computed output and that the paint path
//! has no egui ID clash and no panics.
//!
//! Real external tools only: if the exact kernel or Gmsh Python is missing
//! the test prints an explicit skip line and returns. It never mocks a pass.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{Duration, Instant};

use blackbird_cad::document::CadDocument;
use blackbird_cad::document_kernel::EngineeringModel;
use blackbird_cad::kernel::discover_external_kernel;
use blackbird_core::cancel::CancelToken;
use blackbird_structures::failure::principal_stresses_pa;
use blackbird_structures::{
    build_bracket_document, run_structural_workflow, ElementKind, StructMesh, StructResults,
    WorkflowResults,
};
use blackbird_ui::bracket_results::{
    painted_text, painted_text_contains, BracketResultsState, FieldKind,
};

fn temp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "blackbird_ui_bracket_{tag}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn materials_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../materials")
}

fn gmsh_python_available() -> bool {
    let mut candidates = Vec::new();
    for var in ["BLACKBIRD_GMSH_PYTHON", "BLACKBIRD_PYTHON"] {
        if let Ok(py) = std::env::var(var) {
            if !py.trim().is_empty() {
                candidates.push(py);
            }
        }
    }
    if cfg!(windows) {
        candidates.push(".tools/venv/Scripts/python.exe".to_string());
    } else {
        candidates.push(".tools/venv/bin/python".to_string());
    }
    candidates.push("python".to_string());
    candidates.into_iter().any(|py| {
        Command::new(py)
            .args(["-c", "import gmsh"])
            .status()
            .map(|s| s.success())
            .unwrap_or(false)
    })
}

fn close(a: f64, b: f64, rel: f64, abs: f64) -> bool {
    (a - b).abs() <= rel * a.abs().max(b.abs()) + abs
}

struct Expected {
    disp_min: f64,
    disp_max: f64,
    vm_min: f64,
    vm_max: f64,
    p1_min: f64,
    p1_max: f64,
    p3_min: f64,
    p3_max: f64,
    safety: f64,
}

fn expected_fields(mesh: &StructMesh, results: &StructResults) -> Expected {
    let nodal: Vec<f64> = results
        .nodal_displacements_m
        .iter()
        .map(|u| (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt())
        .collect();
    let mut disp_min = f64::INFINITY;
    let mut disp_max = f64::NEG_INFINITY;
    for &m in &nodal {
        disp_min = disp_min.min(m);
        disp_max = disp_max.max(m);
    }
    assert_eq!(nodal.len(), mesh.nodes.len());
    assert_eq!(results.element_stresses.len(), mesh.elements.len());
    let mut vm_min = f64::INFINITY;
    let mut vm_max = f64::NEG_INFINITY;
    let mut p1_min = f64::INFINITY;
    let mut p1_max = f64::NEG_INFINITY;
    let mut p3_min = f64::INFINITY;
    let mut p3_max = f64::NEG_INFINITY;
    for stress in &results.element_stresses {
        assert!(stress.von_mises_pa.is_finite());
        let p = principal_stresses_pa(stress.voigt_stress_pa);
        // The solver's stored principal values agree with the tensor.
        for (k, &pk) in p.iter().enumerate() {
            assert!(close(pk, stress.principal_stresses_pa[k], 1.0e-6, 1.0e-3));
        }
        vm_min = vm_min.min(stress.von_mises_pa);
        vm_max = vm_max.max(stress.von_mises_pa);
        p1_min = p1_min.min(p[0]);
        p1_max = p1_max.max(p[0]);
        p3_min = p3_min.min(p[2]);
        p3_max = p3_max.max(p[2]);
    }
    assert!(disp_max > 0.0 && vm_max > 0.0);
    Expected {
        disp_min,
        disp_max,
        vm_min,
        vm_max,
        p1_min,
        p1_max,
        p3_min,
        p3_max,
        safety: 0.0,
    }
}

#[test]
fn bracket_results_view_shows_real_solver_fields() {
    let Some(kernel) = discover_external_kernel() else {
        eprintln!(
            "SKIP bracket_results_view_shows_real_solver_fields: no exact geometry worker found (freecadcmd on PATH or Python with cadquery-ocp; run scripts/setup-external-tools.ps1)"
        );
        return;
    };
    if !gmsh_python_available() {
        eprintln!(
            "SKIP bracket_results_view_shows_real_solver_fields: no Python interpreter with the gmsh module (run scripts/setup-external-tools.ps1)"
        );
        return;
    }

    let dir = temp_dir("real");
    let cancel = CancelToken::never();
    let materials = materials_dir();

    // 1. Build the bracket model through the shared workflow entry point.
    let model = build_bracket_document(&kernel, &dir.join("cad"), &cancel)
        .expect("build bracket document through the exact kernel");
    let mut doc: CadDocument = model.document;
    let part = model.part_id;

    // 2. Run the real OCCT -> Gmsh -> solver workflow.
    let report = run_structural_workflow(
        &mut doc,
        &part,
        &kernel,
        &dir.join("workflow"),
        Some(&materials),
        &cancel,
    )
    .expect("real bracket workflow");
    let doc_path = dir.join("bracket.json");
    std::fs::write(&doc_path, doc.save_json().expect("save document")).expect("write document");
    let saved_text = std::fs::read_to_string(&doc_path).unwrap();

    // 3. Load the saved model into the application's results-view state.
    let mut state = BracketResultsState::new();
    state
        .open_saved_model(&doc_path)
        .expect("open saved bracket model in results view");
    let data = state.data().expect("display data loaded").clone();

    // Geometry is the real Gmsh mesh, not a schematic.
    assert_eq!(data.nodes_m.len(), report.mesh.mesh.nodes.len());
    assert_eq!(data.elements.len(), report.mesh.mesh.elements.len());
    assert!(report
        .mesh
        .mesh
        .elements
        .iter()
        .all(|e| e.kind == ElementKind::Tet4));
    for (i, node) in report.mesh.mesh.nodes.iter().enumerate() {
        for (k, &nv) in node.iter().enumerate() {
            assert!(close(data.nodes_m[i][k], nv, 0.0, 1.0e-15));
        }
    }
    assert!(!data.surface_triangles.is_empty());
    for tri in &data.surface_triangles {
        for &n in &tri.nodes {
            assert!(n < data.nodes_m.len());
        }
        assert!(tri.element_index < data.elements.len());
    }

    // Compute the expected field extremes straight from the solver output.
    let mut expected = expected_fields(&report.mesh.mesh, &report.run.results);
    let safety = report
        .failure
        .min_safety_factor
        .expect("non-zero stress demand gives a safety factor");
    expected.safety = safety;

    // 4. Displayed values match solver output field by field.
    let mut for_each_field = |kind: FieldKind, lo: f64, hi: f64| {
        state.selected_field = kind;
        let readout = state.displayed().expect("displayed readout");
        assert_eq!(readout.field, kind);
        assert_eq!(readout.unit, kind.unit());
        assert!(
            close(readout.legend_min_si, lo, 1.0e-9, 1.0e-9),
            "{kind:?} legend min {} vs solver {lo}",
            readout.legend_min_si
        );
        assert!(
            close(readout.legend_max_si, hi, 1.0e-9, 1.0e-9),
            "{kind:?} legend max {} vs solver {hi}",
            readout.legend_max_si
        );
        assert!(close(readout.legend_min_display, kind.to_display(lo), 1.0e-9, 1.0e-9));
        assert!(close(readout.legend_max_display, kind.to_display(hi), 1.0e-9, 1.0e-9));
        assert!(close(readout.legend_mid_display, 0.5 * (kind.to_display(lo) + kind.to_display(hi)), 1.0e-9, 1.0e-9));
        let field = state.active_field().expect("active field");
        assert_eq!(field.element_values.len(), data.elements.len());
        readout
    };
    let disp = for_each_field(FieldKind::DisplacementMagnitude, expected.disp_min, expected.disp_max);
    assert!(close(disp.max_displacement_m, report.run.results.max_displacement_m, 1.0e-9, 1.0e-12));
    let vm = for_each_field(FieldKind::VonMises, expected.vm_min, expected.vm_max);
    assert!(close(vm.max_von_mises_pa, report.run.results.max_von_mises_pa, 1.0e-9, 1.0e-6));
    let p1 = for_each_field(FieldKind::MaxPrincipal, expected.p1_min, expected.p1_max);
    let p3 = for_each_field(FieldKind::MinPrincipal, expected.p3_min, expected.p3_max);

    // Principal extremes and factor of safety as displayed.
    assert!(close(disp.max_principal_pa, expected.p1_max, 1.0e-9, 1.0e-3));
    assert!(close(disp.min_principal_pa, expected.p3_min, 1.0e-9, 1.0e-3));
    let expected_max_abs = expected.p1_max.abs().max(expected.p3_min.abs());
    assert!(close(disp.principal_max_abs_pa, expected_max_abs, 1.0e-9, 1.0e-3));
    assert!(close(p1.legend_max_si, expected.p1_max, 1.0e-9, 1.0e-3));
    assert!(close(p3.legend_min_si, expected.p3_min, 1.0e-9, 1.0e-3));
    assert_eq!(disp.material, "Al 7075-T6");
    let displayed_fos = disp.min_safety_factor.expect("factor of safety shown");
    assert!(close(displayed_fos, safety, 1.0e-9, 0.0), "FoS {displayed_fos} vs {safety}");
    let stored_record = doc
        .engineering
        .as_ref()
        .unwrap()
        .last_analysis
        .as_ref()
        .unwrap();
    assert_eq!(stored_record.min_safety_factor_yield, Some(displayed_fos));
    assert!(close(displayed_fos, 503.0e6 / expected.vm_max, 1.0e-6, 0.0));
    assert_eq!(disp.node_count, report.mesh.mesh.nodes.len());
    assert_eq!(disp.element_count, report.mesh.mesh.elements.len());

    // 5. Deformation is the real nodal displacement on the real mesh nodes.
    let scale = data.auto_deformation_scale;
    assert!(scale > 0.0 && scale.is_finite());
    let mut max_move = 0.0_f64;
    for i in 0..data.nodes_m.len() {
        let moved = data.deformed_node(i, scale);
        let u = data.nodal_displacements_m[i];
        for k in 0..3 {
            assert!(close(moved[k], data.nodes_m[i][k] + scale * u[k], 0.0, 1.0e-15));
        }
        let d = ((moved[0] - data.nodes_m[i][0]).powi(2)
            + (moved[1] - data.nodes_m[i][1]).powi(2)
            + (moved[2] - data.nodes_m[i][2]).powi(2))
        .sqrt();
        max_move = max_move.max(d);
    }
    assert!(close(max_move, scale * expected.disp_max, 1.0e-9, 1.0e-15));

    // 6. Drive the real egui display path headlessly: two frames with the
    //    default 1360x860 screen; assert real text is painted and no egui
    //    ID-clash overlay appears.
    let ctx = egui::Context::default();
    ctx.options_mut(|o| o.warn_on_id_clash = true);
    let raw_input = || egui::RawInput {
        screen_rect: Some(egui::Rect::from_min_size(
            egui::Pos2::ZERO,
            egui::vec2(1360.0, 860.0),
        )),
        ..Default::default()
    };
    state.open = true;
    let run_frame = |state: &mut BracketResultsState| -> Vec<egui::epaint::ClippedShape> {
        let mut out = ctx.run_ui(raw_input(), |ui| state.show_window(ui.ctx()));
        // No renderer in this test: accept the atlas deltas so FullOutput
        // does not panic on drop, then keep the painted shapes.
        out.textures_delta.clear();
        out.shapes
    };
    let _first = run_frame(&mut state);
    state.selected_field = FieldKind::DisplacementMagnitude;
    let shapes = run_frame(&mut state);
    assert!(!shapes.is_empty(), "results view painted nothing");
    assert!(
        !painted_text_contains(&shapes, "use of"),
        "egui ID clash painted: {:?}",
        painted_text(&shapes)
            .into_iter()
            .filter(|t| t.contains("use of") || t.contains('🔥'))
            .collect::<Vec<_>>()
    );
    assert!(!painted_text_contains(&shapes, '🔥'.to_string().as_str()));
    let lines = painted_text(&shapes).join("\n");
    assert!(lines.contains("Al 7075-T6"), "material not painted: {lines}");
    assert!(lines.contains("FACTOR OF SAFETY"), "FoS label not painted");
    assert!(
        lines.contains(&format!("{displayed_fos:.3}")),
        "displayed FoS {displayed_fos:.3} not painted"
    );
    assert!(lines.contains("Displacement"), "field selector/legend not painted");
    // Summary line carries unit-correct real values derived from the
    // solver output, never hardcoded benchmark numbers.
    let disp_max_mm_text = format!(
        "{:.4} mm",
        data.readout(FieldKind::DisplacementMagnitude).legend_max_display
    );
    assert!(
        lines.contains(&disp_max_mm_text),
        "max displacement {disp_max_mm_text} not painted: {lines}"
    );
    let vm_text = format!("{:.4} MPa", data.readout(FieldKind::VonMises).legend_max_display);
    assert!(lines.contains(&vm_text), "max von Mises {vm_text} not painted: {lines}");
    let p1_text = format!("{:.4} MPa", data.readout(FieldKind::MaxPrincipal).legend_max_display);
    assert!(lines.contains(&p1_text), "max principal {p1_text} not painted: {lines}");
    let p3_text = format!("{:.4} MPa", data.readout(FieldKind::MinPrincipal).legend_min_display);
    assert!(lines.contains(&p3_text), "min principal {p3_text} not painted: {lines}");
    let disp_readout = data.readout(FieldKind::DisplacementMagnitude);
    let disp_max_text = if disp_readout.legend_max_display.abs() < 1.0e-3
        || disp_readout.legend_max_display.abs() >= 1.0e5
    {
        format!("{:.4e}", disp_readout.legend_max_display)
    } else {
        format!("{:.4}", disp_readout.legend_max_display)
    };
    assert!(
        lines.contains(&disp_max_text),
        "legend max {disp_max_text} not painted: {lines}"
    );

    // Switching field repaints the legend and readout.
    state.selected_field = FieldKind::VonMises;
    let shapes_vm = run_frame(&mut state);
    let lines_vm = painted_text(&shapes_vm).join("\n");
    let vm_readout = data.readout(FieldKind::VonMises);
    let vm_max_text = format!("{:.4}", vm_readout.legend_max_display);
    assert!(lines_vm.contains("von Mises"), "switched field label not painted");
    assert!(
        lines_vm.contains(&vm_max_text),
        "von Mises legend max {vm_max_text} not painted: {lines_vm}"
    );
    assert!(!painted_text_contains(&shapes_vm, "use of"));

    // 7. A failed solve leaves the previous valid model and results intact.
    let mut failing_doc = doc.clone();
    let mut eng: EngineeringModel = failing_doc.engineering.clone().unwrap();
    eng.material = Some("Unobtanium X".to_string());
    failing_doc.set_engineering_model(eng).unwrap();
    let failing_path = dir.join("failing.json");
    let failing_text = failing_doc.save_json().unwrap();
    std::fs::write(&failing_path, &failing_text).unwrap();
    state.open_saved_model(&failing_path).expect("failing doc still has old stored results");
    let before = state.displayed().unwrap();
    let err = state
        .run_analysis_blocking(Some(&kernel), Some(&materials), &cancel)
        .expect_err("solve with an unknown material must fail by name");
    assert!(
        err.to_string().contains("bracket_view_solve_failed"),
        "unexpected error: {err}"
    );
    assert!(state.error().unwrap().contains("bracket_view_solve_failed"));
    let after = state.displayed().expect("previous results kept after failed solve");
    assert_eq!(after.run_id, before.run_id);
    assert_eq!(after.legend_max_si, before.legend_max_si);
    assert_eq!(after.min_safety_factor, before.min_safety_factor);
    assert_eq!(std::fs::read_to_string(&failing_path).unwrap(), failing_text);

    // 8. A document without stored analysis gives a named error and the
    //    clearly labelled empty state, never silent zeros.
    let mut no_analysis = doc.clone();
    let mut eng = no_analysis.engineering.clone().unwrap();
    eng.last_analysis = None;
    no_analysis.set_engineering_model(eng).unwrap();
    let empty_path = dir.join("no_analysis.json");
    std::fs::write(&empty_path, no_analysis.save_json().unwrap()).unwrap();
    let mut empty_state = BracketResultsState::new();
    let err = empty_state.open_saved_model(&empty_path).unwrap_err();
    assert!(err.to_string().contains("bracket_view_no_analysis"), "{err}");
    assert!(empty_state.data().is_none());
    assert!(empty_state.displayed().is_none());
    let empty_ctx = egui::Context::default();
    empty_state.open = true;
    let empty_frame = |state: &mut BracketResultsState| -> Vec<egui::epaint::ClippedShape> {
        let mut out = empty_ctx.run_ui(raw_input(), |ui| state.show_window(ui.ctx()));
        out.textures_delta.clear();
        out.shapes
    };
    let _ = empty_frame(&mut empty_state);
    let empty_shapes = empty_frame(&mut empty_state);
    let empty_lines = painted_text(&empty_shapes).join("\n");
    assert!(
        empty_lines.contains("No structural results"),
        "empty state title not painted: {empty_lines}"
    );
    assert!(
        empty_lines.contains("bracket_view_no_analysis"),
        "named empty-state error not painted: {empty_lines}"
    );

    eprintln!(
        "bracket results view measured: nodes={} elements={} surface_tris={} maxU={:.6e} m maxVM={:.6e} Pa p1max={:.6e} Pa p3min={:.6e} Pa FoS={:.3} auto_deform_scale={:.3e} painted_shapes={}",
        data.nodes_m.len(),
        data.elements.len(),
        data.surface_triangles.len(),
        disp.max_displacement_m,
        vm.max_von_mises_pa,
        disp.max_principal_pa,
        disp.min_principal_pa,
        displayed_fos,
        scale,
        shapes.len(),
    );
    let _ = saved_text;

    if std::env::var_os("BLACKBIRD_BRACKET_KEEP_RESULTS").is_some() {
        eprintln!("kept bracket results for launch check: {}", dir.display());
    } else {
        let _ = std::fs::remove_dir_all(&dir);
    }
}

fn wait_for_worker(state: &mut BracketResultsState, timeout: Duration) -> bool {
    let start = Instant::now();
    loop {
        state.poll_worker();
        if !state.is_running() {
            return true;
        }
        if start.elapsed() > timeout {
            return false;
        }
        std::thread::sleep(Duration::from_millis(25));
    }
}

fn read_doc_and_results(doc_path: &Path) -> (CadDocument, WorkflowResults) {
    let text = std::fs::read_to_string(doc_path).expect("read saved bracket document");
    let doc = CadDocument::load_json(&text).expect("parse saved bracket document");
    let record = doc
        .engineering
        .as_ref()
        .and_then(|e| e.last_analysis.as_ref())
        .expect("stored analysis record");
    let results_path = record.results_path.as_ref().expect("results path in record");
    let rp = PathBuf::from(results_path);
    let rp = if rp.is_absolute() {
        rp
    } else {
        doc_path.parent().unwrap().join(rp)
    };
    let results = WorkflowResults::load(&rp).expect("load saved workflow results");
    (doc, results)
}

fn check_field(
    state: &mut BracketResultsState,
    kind: FieldKind,
    lo: f64,
    hi: f64,
) -> blackbird_ui::bracket_results::DisplayedReadout {
    state.selected_field = kind;
    let readout = state.displayed().expect("displayed readout");
    assert_eq!(readout.field, kind);
    assert_eq!(readout.unit, kind.unit());
    assert!(
        close(readout.legend_min_si, lo, 1.0e-9, 1.0e-9),
        "{kind:?} legend min {} vs solver {lo}",
        readout.legend_min_si
    );
    assert!(
        close(readout.legend_max_si, hi, 1.0e-9, 1.0e-9),
        "{kind:?} legend max {} vs solver {hi}",
        readout.legend_max_si
    );
    assert!(close(
        readout.legend_min_display,
        kind.to_display(lo),
        1.0e-9,
        1.0e-9
    ));
    assert!(close(
        readout.legend_max_display,
        kind.to_display(hi),
        1.0e-9,
        1.0e-9
    ));
    assert!(close(
        readout.legend_mid_display,
        0.5 * (kind.to_display(lo) + kind.to_display(hi)),
        1.0e-9,
        1.0e-9
    ));
    let data = state.data().expect("display data");
    let field = data.field(kind);
    assert_eq!(field.element_values.len(), data.elements.len());
    readout
}

fn assert_state_matches_solver(
    state: &mut BracketResultsState,
    doc: &CadDocument,
    results: &WorkflowResults,
) {
    let expected = expected_fields(&results.scene.mesh, &results.run.results);
    let safety = results
        .failure
        .min_safety_factor
        .expect("non-zero stress demand gives a safety factor");
    let material = results.scene.material.clone();
    assert_eq!(
        doc.engineering.as_ref().unwrap().material.as_deref(),
        Some(material.as_str())
    );
    let disp = check_field(
        state,
        FieldKind::DisplacementMagnitude,
        expected.disp_min,
        expected.disp_max,
    );
    assert!(close(
        disp.max_displacement_m,
        results.run.results.max_displacement_m,
        1.0e-9,
        1.0e-12
    ));
    let vm = check_field(state, FieldKind::VonMises, expected.vm_min, expected.vm_max);
    assert!(close(
        vm.max_von_mises_pa,
        results.run.results.max_von_mises_pa,
        1.0e-9,
        1.0e-6
    ));
    let p1 = check_field(
        state,
        FieldKind::MaxPrincipal,
        expected.p1_min,
        expected.p1_max,
    );
    let p3 = check_field(
        state,
        FieldKind::MinPrincipal,
        expected.p3_min,
        expected.p3_max,
    );
    assert!(close(disp.max_principal_pa, expected.p1_max, 1.0e-9, 1.0e-3));
    assert!(close(disp.min_principal_pa, expected.p3_min, 1.0e-9, 1.0e-3));
    assert!(close(p1.legend_max_si, expected.p1_max, 1.0e-9, 1.0e-3));
    assert!(close(p3.legend_min_si, expected.p3_min, 1.0e-9, 1.0e-3));
    let displayed_fos = disp.min_safety_factor.expect("factor of safety displayed");
    assert!(close(displayed_fos, safety, 1.0e-9, 0.0));
    assert_eq!(disp.material, material);
    assert_eq!(disp.solver, "linear_static");
    assert_eq!(disp.node_count, results.scene.mesh.nodes.len());
    assert_eq!(disp.element_count, results.scene.mesh.elements.len());

    let data = state.data().expect("display data");
    assert_eq!(data.material, material);
    assert_eq!(data.record.min_safety_factor_yield, Some(displayed_fos));
    assert_eq!(data.nodes_m.len(), results.scene.mesh.nodes.len());
    assert_eq!(data.elements.len(), results.scene.mesh.elements.len());
    // Deformation is computed from the real nodal displacement vector.
    let scale = state.effective_deformation_scale();
    assert!(scale > 0.0 && scale.is_finite());
    let mut max_move = 0.0_f64;
    for i in 0..data.nodes_m.len() {
        let moved = data.deformed_node(i, scale);
        let u = data.nodal_displacements_m[i];
        for k in 0..3 {
            assert!(close(
                moved[k],
                data.nodes_m[i][k] + scale * u[k],
                0.0,
                1.0e-15
            ));
        }
        let d = ((moved[0] - data.nodes_m[i][0]).powi(2)
            + (moved[1] - data.nodes_m[i][1]).powi(2)
            + (moved[2] - data.nodes_m[i][2]).powi(2))
        .sqrt();
        max_move = max_move.max(d);
    }
    assert!(close(max_move, scale * expected.disp_max, 1.0e-9, 1.0e-15));
}

/// Drives the exact worker-channel path the UI buttons call: start from an
/// empty results view with no results.json, build the bracket model and run
/// the real OCCT -> Gmsh -> solver workflow in the background, then refresh
/// the saved model with a new material and finally force a failed refresh.
///
/// The synchronous helpers (`open_saved_model`, `run_analysis_blocking`,
/// `build_bracket_blocking`) are deliberately not used here.
#[test]
fn async_build_and_refresh_path_from_empty_state() {
    if discover_external_kernel().is_none() {
        eprintln!(
            "SKIP async_build_and_refresh_path_from_empty_state: no exact geometry worker found (freecadcmd on PATH or Python with cadquery-ocp; run scripts/setup-external-tools.ps1)"
        );
        return;
    }
    if !gmsh_python_available() {
        eprintln!(
            "SKIP async_build_and_refresh_path_from_empty_state: no Python interpreter with the gmsh module (run scripts/setup-external-tools.ps1)"
        );
        return;
    }

    let dir = temp_dir("async");
    let materials = materials_dir();
    let project = dir.join("bracket_project");
    let mut state = BracketResultsState::new();
    state.materials_dir = materials.display().to_string();
    state.project_dir = project.display().to_string();
    assert!(state.data().is_none(), "view must start empty");
    assert!(state.displayed().is_none());
    assert!(state.error().is_none());
    assert!(!state.is_running());
    assert!(!project.join("workflow").join("results.json").exists());

    // 1. Build through the background worker path.
    state.start_build(project.clone(), Some(materials.clone()));
    assert!(state.is_running(), "start_build must start the background worker");
    assert!(
        wait_for_worker(&mut state, Duration::from_secs(180)),
        "background build did not finish within 180 s"
    );
    assert!(!state.is_running());
    assert!(
        state.error().is_none(),
        "background build failed: {:?}",
        state.error()
    );
    let doc_path = project.join("bracket.json");
    assert_eq!(PathBuf::from(state.document_path.trim()), doc_path);
    assert!(doc_path.is_file(), "build must save bracket.json");
    assert!(state.status.contains("Loaded run"), "status: {}", state.status);
    let (alu_doc, alu_results) = read_doc_and_results(&doc_path);
    assert_eq!(state.data().expect("data after build").material, "Al 7075-T6");
    assert_state_matches_solver(&mut state, &alu_doc, &alu_results);
    let alu_disp = state.data().expect("data").readout(FieldKind::DisplacementMagnitude);
    let alu_max_vm = state.data().expect("data").max_von_mises_pa;
    let alu_p1 = state.data().expect("data").max_principal_pa;
    let alu_p3 = state.data().expect("data").min_principal_pa;
    let alu_fos = alu_disp.min_safety_factor.expect("FoS");
    let alu_max_u = alu_disp.max_displacement_m;
    let alu_run_id = alu_disp.run_id.clone();

    // 2. Refresh through the same worker path with structural steel.
    let mut steel_doc = alu_doc.clone();
    let mut eng = steel_doc.engineering.clone().unwrap();
    eng.material = Some("Steel 4130".to_string());
    steel_doc.set_engineering_model(eng).unwrap();
    std::fs::write(&doc_path, steel_doc.save_json().unwrap()).expect("write steel doc");
    state.start_refresh(Some(materials.clone()));
    assert!(state.is_running(), "start_refresh must start the background worker");
    assert!(
        wait_for_worker(&mut state, Duration::from_secs(180)),
        "background refresh did not finish within 180 s"
    );
    assert!(!state.is_running());
    assert!(
        state.error().is_none(),
        "background refresh failed: {:?}",
        state.error()
    );
    let (steel_after, steel_results) = read_doc_and_results(&doc_path);
    assert_eq!(
        state.data().expect("data after refresh").material,
        "Steel 4130"
    );
    assert_state_matches_solver(&mut state, &steel_after, &steel_results);
    let steel_disp = state
        .data()
        .expect("data")
        .readout(FieldKind::DisplacementMagnitude);
    let steel_max_u = steel_disp.max_displacement_m;
    assert_ne!(
        steel_disp.run_id, alu_run_id,
        "refresh must publish the new run record"
    );
    let ratio = alu_max_u / steel_max_u;
    let stiffness_ratio = 205.0e9 / 71.7e9;
    assert!(
        ((ratio - stiffness_ratio) / stiffness_ratio).abs() < 0.05,
        "steel/alu displacement ratio {ratio} should match stiffness ratio {stiffness_ratio}"
    );
    assert!(
        doc_path
            .parent()
            .unwrap()
            .join("workflow")
            .join("results.json")
            .is_file(),
        "refresh must reuse the workflow results folder"
    );

    // 3. A failed background refresh surfaces its named error and keeps the
    //    previous valid results on screen.
    let mut failing_doc = steel_after.clone();
    let mut eng = failing_doc.engineering.clone().unwrap();
    eng.material = Some("Unobtanium X".to_string());
    failing_doc.set_engineering_model(eng).unwrap();
    let failing_path = dir.join("failing_async.json");
    let failing_text = failing_doc.save_json().unwrap();
    std::fs::write(&failing_path, &failing_text).unwrap();
    state.document_path = failing_path.display().to_string();
    let before = state.displayed().expect("previous results");
    state.start_refresh(Some(materials.clone()));
    assert!(state.is_running());
    assert!(
        wait_for_worker(&mut state, Duration::from_secs(180)),
        "failing refresh did not finish within 180 s"
    );
    assert!(!state.is_running());
    let err = state.error().expect("failed refresh must surface an error");
    assert!(err.contains("bracket_view_solve_failed"), "error: {err}");
    let after = state
        .displayed()
        .expect("previous valid results must remain after a failed refresh");
    assert_eq!(after.run_id, before.run_id);
    assert_eq!(after.material, "Steel 4130");
    assert_eq!(after.legend_max_si, before.legend_max_si);
    assert_eq!(after.min_safety_factor, before.min_safety_factor);
    assert_eq!(
        std::fs::read_to_string(&failing_path).unwrap(),
        failing_text,
        "a failed refresh must not rewrite the document"
    );

    // 4. A failed background refresh from the empty state surfaces the error
    //    and shows no results.
    let mut empty = BracketResultsState::new();
    empty.materials_dir = materials.display().to_string();
    empty.document_path = failing_path.display().to_string();
    empty.start_refresh(Some(materials.clone()));
    assert!(empty.is_running());
    assert!(
        wait_for_worker(&mut empty, Duration::from_secs(180)),
        "empty-state failing refresh did not finish within 180 s"
    );
    assert!(!empty.is_running());
    assert!(empty
        .error()
        .expect("empty-state failure must be named")
        .contains("bracket_view_solve_failed"));
    assert!(empty.data().is_none());
    assert!(empty.displayed().is_none());

    eprintln!(
        "async bracket path measured: alu maxU={:.6e} m maxVM={:.6e} Pa p1max={:.6e} Pa p3min={:.6e} Pa FoS={:.3}; steel maxU={:.6e} m ratio={:.4} (stiffness {:.4}); failed-run kept run_id={} maxU={:.6e} m maxVM={:.6e} Pa",
        alu_max_u,
        alu_max_vm,
        alu_p1,
        alu_p3,
        alu_fos,
        steel_max_u,
        ratio,
        stiffness_ratio,
        after.run_id,
        after.max_displacement_m,
        after.max_von_mises_pa,
    );

    let _ = std::fs::remove_dir_all(&dir);
}
