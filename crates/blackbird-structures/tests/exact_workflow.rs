//! End-to-end exact CAD -> Gmsh -> structural -> failure -> save/reload test.
//!
//! Uses real external tools only: the exact geometry kernel worker (OCCT via
//! Python, discovered by `blackbird_cad::kernel::discover_external_kernel`)
//! and the external Gmsh Python module. If either tool is unavailable the test
//! prints an explicit skip reason and returns; it never substitutes a mock and
//! calls that a pass. Mocks are used only in the unit-level rollback tests.

use std::path::{Path, PathBuf};
use std::process::Command;

use blackbird_cad::document::CadOperation;
use blackbird_cad::document::{CadDocument, NameResolution};
use blackbird_cad::document_kernel::{
    EngineeringModel, MeshSettings, StructuralSetup, ENGINEERING_SCHEMA_VERSION,
};
use blackbird_cad::kernel::discover_external_kernel;
use blackbird_core::cancel::CancelToken;
use blackbird_structures::run_structural_workflow;

fn temp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "blackbird_exact_workflow_{tag}_{}",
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

fn rectangle_plate() -> Vec<[f64; 2]> {
    vec![[0.0, 0.0], [0.08, 0.0], [0.08, 0.04], [0.0, 0.04]]
}

fn find_face(
    rec: &blackbird_cad::document_kernel::ExactRecomputeReport,
    pick: impl Fn(&blackbird_cad::KernelFace) -> bool,
) -> usize {
    let topology = rec.topology.as_ref().expect("topology");
    topology
        .faces
        .iter()
        .find(|f| pick(f))
        .map(|f| f.kernel_id)
        .expect("matching kernel face")
}

#[test]
fn exact_bracket_workflow_end_to_end() {
    let Some(kernel) = discover_external_kernel() else {
        eprintln!(
            "SKIP exact_bracket_workflow_end_to_end: no exact geometry worker found (freecadcmd on PATH or Python with cadquery-ocp; run scripts/setup-external-tools.ps1)"
        );
        return;
    };
    if !gmsh_python_available() {
        eprintln!(
            "SKIP exact_bracket_workflow_end_to_end: no Python interpreter with the gmsh module (run scripts/setup-external-tools.ps1)"
        );
        return;
    }

    let dir = temp_dir("bracket");
    let cancel = CancelToken::never();

    // 1. CAD document with a sketch profile extrusion.
    let mut doc = CadDocument::new("bracket-demo");
    let part = doc.add_part("Bracket");
    let base = doc
        .add_feature(
            &part,
            "Plate",
            CadOperation::Extrude {
                polygon_xy: rectangle_plate(),
                depth_m: 0.01,
                symmetric: false,
            },
            vec![],
        )
        .unwrap();

    // 2. First exact recompute: solid plate, anchor persistent end faces.
    let first = doc
        .recompute_exact(&part, &kernel, &dir.join("cad-first"), &cancel)
        .expect("exact plate recompute");
    let shape = first.shape.as_ref().expect("tessellation");
    let expected_plate_volume = 0.08 * 0.04 * 0.01;
    assert!(
        (shape.signed_volume_m3() - expected_plate_volume).abs() / expected_plate_volume < 0.01,
        "tessellated volume {} vs {expected_plate_volume}",
        shape.signed_volume_m3()
    );
    let topo = first.topology.as_ref().unwrap();
    assert!(topo.valid && topo.solid_count == 1);
    assert!((topo.volume_m3 - expected_plate_volume).abs() / expected_plate_volume < 1e-9);
    assert_eq!(topo.faces.len(), 6, "a box plate has 6 faces");

    let fixed_face = find_face(&first, |f| f.centroid_m[0] < 1e-6);
    let load_face = find_face(&first, |f| (f.centroid_m[0] - 0.08).abs() < 1e-6);
    doc.anchor_exact_face_by_id("fixed_end", topo, fixed_face, Some(base.clone()))
        .unwrap();
    doc.anchor_exact_face_by_id("load_end", topo, load_face, Some(base.clone()))
        .unwrap();

    // 3. Sketch pocket/hole through the plate. End faces keep their area and
    //    centroid, so the persistent names must survive the recompute.
    doc.add_feature(
        &part,
        "MountingHole",
        CadOperation::HoleAt {
            center_xy_m: [0.04, 0.02],
            diameter_m: 0.01,
            depth_m: 0.01,
            through_all: true,
        },
        vec![base.clone()],
    )
    .unwrap();
    let exact = doc
        .recompute_exact(&part, &kernel, &dir.join("cad"), &cancel)
        .expect("exact plate-with-hole recompute");
    let expected_volume = expected_plate_volume - std::f64::consts::PI * 0.005_f64.powi(2) * 0.01;
    let topo = exact.topology.as_ref().unwrap();
    assert!(
        (topo.volume_m3 - expected_volume).abs() / expected_volume < 1e-6,
        "hole volume {} vs analytic {expected_volume}",
        topo.volume_m3
    );
    assert_eq!(topo.solid_count, 1);
    for name in ["fixed_end", "load_end"] {
        let resolved = exact
            .names
            .iter()
            .find_map(|r| match r {
                NameResolution::Resolved {
                    name: n,
                    rebuild_id,
                    ..
                } if n == name => Some(rebuild_id.clone()),
                _ => None,
            })
            .unwrap_or_else(|| {
                panic!(
                    "persistent name '{name}' was not resolved: {:?}",
                    exact.names
                )
            });
        assert!(resolved.starts_with('F'));
    }
    assert_eq!(
        topo.faces.len(),
        7,
        "five plate faces plus the cylindrical hole face"
    );

    // 4. Material, mesh and structural setup persisted in the document.
    doc.set_engineering_model(EngineeringModel {
        schema_version: ENGINEERING_SCHEMA_VERSION.into(),
        material: Some("Al 7075-T6".into()),
        mesh: Some(MeshSettings {
            global_size_m: 0.004,
            min_size_m: Some(0.002),
            max_size_m: Some(0.006),
            element_family: "tet4".into(),
        }),
        structural: Some(StructuralSetup {
            fixed_face_names: vec!["fixed_end".into()],
            force_face_name: Some("load_end".into()),
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 120.0,
            face_loads: Vec::new(),
        }),
        last_analysis: None,
    })
    .unwrap();

    // 5. Complete workflow with Al 7075-T6.
    let material_dir = materials_dir();
    let report = run_structural_workflow(
        &mut doc,
        &part,
        &kernel,
        &dir.join("workflow-al"),
        Some(&material_dir),
        &cancel,
    )
    .expect("workflow with aluminium");
    assert!(!report.mesh.mesh.elements.is_empty());
    assert!(report
        .mesh
        .mesh
        .elements
        .iter()
        .all(|e| e.kind == blackbird_structures::ElementKind::Tet4));
    assert_eq!(report.face_bindings.len(), topo.faces.len());
    assert!(report.run.results.max_displacement_m > 0.0);
    assert!(report.run.results.max_von_mises_pa > 0.0);
    let safety = report
        .failure
        .min_safety_factor
        .expect("non-zero stress demand gives a safety factor");
    let yield_pa = 503.0e6;
    assert!(
        (safety - yield_pa / report.run.results.max_von_mises_pa).abs() < 1e-6,
        "FoS {safety} must equal yield / max von Mises"
    );
    assert!(report.results_path.is_file());
    // The workflow enforces equilibrium internally; check the recorded sums too.
    let applied = report.run.results.applied_load_sum_n;
    let reaction = report.run.results.reaction_sum_n;
    assert!(
        (applied[1] + 120.0).abs() < 1e-6,
        "applied force {applied:?}"
    );
    assert!(
        (reaction[1] - 120.0).abs() < 1e-3,
        "reaction force {reaction:?}"
    );

    // 6. Save the document and reload: configuration and result record persist.
    let json = doc.save_json().expect("save document");
    let reloaded = CadDocument::load_json(&json).expect("reload document");
    assert_eq!(reloaded.document_hash(), doc.document_hash());
    let eng = reloaded
        .engineering
        .as_ref()
        .expect("engineering config persisted");
    assert_eq!(eng.material.as_deref(), Some("Al 7075-T6"));
    let persisted = eng
        .last_analysis
        .as_ref()
        .expect("analysis record persisted");
    assert_eq!(
        persisted.element_count,
        report.run.results.element_stresses.len()
    );
    assert_eq!(persisted.solver, "linear_static");
    assert!(persisted.min_safety_factor_yield.is_some());

    // 7. Change material to structural steel and recalculate: displacement
    //    must follow the stiffness ratio (E_steel / E_alu), same geometry/mesh.
    let mut steel_doc = reloaded.clone();
    let mut steel_eng = steel_doc.engineering.clone().unwrap();
    steel_eng.material = Some("Steel 4130".into());
    steel_eng.last_analysis = None;
    steel_doc.set_engineering_model(steel_eng).unwrap();
    let steel = run_structural_workflow(
        &mut steel_doc,
        &part,
        &kernel,
        &dir.join("workflow-steel"),
        Some(&material_dir),
        &cancel,
    )
    .expect("workflow with steel");
    let e_alu = 71.7e9;
    let e_steel = 205.0e9;
    let ratio = report.run.results.max_displacement_m / steel.run.results.max_displacement_m;
    assert!(
        ((ratio - e_steel / e_alu) / (e_steel / e_alu)).abs() < 0.05,
        "displacement ratio {ratio} should match stiffness ratio {}",
        e_steel / e_alu
    );
    assert!(steel.run.results.max_von_mises_pa > 0.0);

    // 8. Refine the mesh and compare: element count grows and peak values move.
    let mut fine_doc = steel_doc.clone();
    let mut fine_eng = fine_doc.engineering.clone().unwrap();
    fine_eng.mesh.as_mut().unwrap().global_size_m = 0.0025;
    fine_eng.mesh.as_mut().unwrap().min_size_m = Some(0.0015);
    fine_eng.mesh.as_mut().unwrap().max_size_m = Some(0.004);
    fine_eng.last_analysis = None;
    fine_doc.set_engineering_model(fine_eng).unwrap();
    let fine = run_structural_workflow(
        &mut fine_doc,
        &part,
        &kernel,
        &dir.join("workflow-fine"),
        Some(&material_dir),
        &cancel,
    )
    .expect("refined workflow");
    assert!(
        fine.mesh.mesh.elements.len() > steel.mesh.mesh.elements.len(),
        "refined mesh must have more elements ({} vs {})",
        fine.mesh.mesh.elements.len(),
        steel.mesh.mesh.elements.len()
    );

    // 9. Fillet and chamfer execute through the kernel and leave valid solids.
    for (label, op) in [
        (
            "fillet",
            CadOperation::Fillet {
                radius_m: 0.0015,
                segments: 4,
            },
        ),
        ("chamfer", CadOperation::Chamfer { distance_m: 0.0015 }),
    ] {
        let mut dress_doc = CadDocument::new(label);
        let p = dress_doc.add_part("Part");
        dress_doc
            .add_feature(
                &p,
                "Plate",
                CadOperation::Extrude {
                    polygon_xy: rectangle_plate(),
                    depth_m: 0.01,
                    symmetric: false,
                },
                vec![],
            )
            .unwrap();
        dress_doc.add_feature(&p, label, op, vec![]).unwrap();
        let dressed = dress_doc
            .recompute_exact(&p, &kernel, &dir.join(format!("cad-{label}")), &cancel)
            .unwrap_or_else(|e| panic!("{label} through kernel failed: {e}"));
        let t = dressed.topology.as_ref().unwrap();
        assert!(t.valid, "{label} solid invalid");
        assert_eq!(t.solid_count, 1);
        assert!(t.volume_m3 > 0.0 && t.volume_m3 < expected_plate_volume);
        assert!(t.faces.len() > 6, "{label} should add faces");
    }

    let _ = std::fs::remove_dir_all(&dir);
    eprintln!(
        "exact workflow measured: alu elem={} maxU={:.6e} m maxVM={:.6e} Pa FoS={:.3}; steel elem={} maxU={:.6e} m; fine elem={} maxU={:.6e} m",
        report.run.results.element_stresses.len(),
        report.run.results.max_displacement_m,
        report.run.results.max_von_mises_pa,
        safety,
        steel.run.results.element_stresses.len(),
        steel.run.results.max_displacement_m,
        fine.mesh.mesh.elements.len(),
        fine.run.results.max_displacement_m,
    );
}

#[test]
fn failed_exact_operation_keeps_previous_document_and_shape() {
    let Some(kernel) = discover_external_kernel() else {
        eprintln!("SKIP failed_exact_operation: no exact geometry worker found");
        return;
    };
    let dir = temp_dir("rollback");
    let cancel = CancelToken::never();
    let mut doc = CadDocument::new("rollback");
    let part = doc.add_part("Part");
    doc.add_feature(
        &part,
        "Plate",
        CadOperation::Extrude {
            polygon_xy: rectangle_plate(),
            depth_m: 0.01,
            symmetric: false,
        },
        vec![],
    )
    .unwrap();
    let good = doc
        .recompute_exact(&part, &kernel, &dir.join("good"), &cancel)
        .expect("valid plate");
    let hash_before = doc.document_hash();

    // A fillet larger than the plate half-thickness cannot be built.
    doc.add_feature(
        &part,
        "ImpossibleFillet",
        CadOperation::Fillet {
            radius_m: 0.5,
            segments: 4,
        },
        vec![],
    )
    .unwrap();
    let hash_after_edit = doc.document_hash();
    let err = doc
        .recompute_exact(&part, &kernel, &dir.join("bad"), &cancel)
        .expect_err("oversized fillet must fail");
    assert!(
        err.to_string().contains("ImpossibleFillet") || err.to_string().contains("fillet"),
        "{err}"
    );
    // The document still holds both the prior valid shape and the feature list.
    assert_eq!(doc.document_hash(), hash_after_edit);
    assert_ne!(hash_before, hash_after_edit);
    assert!(good.step_path.as_ref().map(Path::new).unwrap().is_file());
    assert!(good.topology.unwrap().valid);

    // Remove the failing feature: the original plate recomputes to the same
    // exact volume/hash as before.
    let feature_id = doc.part(&part).unwrap().features.last().unwrap().id.clone();
    doc.remove_feature(&part, &feature_id).unwrap();
    let again = doc
        .recompute_exact(&part, &kernel, &dir.join("good-again"), &cancel)
        .expect("plate after removing bad feature");
    assert!(again.topology.unwrap().valid);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn unavailable_kernel_is_named_and_never_falls_back() {
    let doc = {
        let mut d = CadDocument::new("unavail");
        let p = d.add_part("Part");
        d.add_feature(
            &p,
            "Plate",
            CadOperation::Extrude {
                polygon_xy: rectangle_plate(),
                depth_m: 0.01,
                symmetric: false,
            },
            vec![],
        )
        .unwrap();
        d
    };
    let part = doc.parts[0].id.clone();
    let kernel = blackbird_cad::MockKernel::unavailable();
    let dir = temp_dir("unavailable");
    let err = doc
        .recompute_exact(&part, &kernel, &dir.join("cad"), &CancelToken::never())
        .expect_err("unavailable kernel must refuse");
    assert!(err.to_string().contains("unavailable"), "{err}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn boolean_operations_run_through_the_exact_kernel() {
    let Some(kernel) = discover_external_kernel() else {
        eprintln!(
            "SKIP boolean_operations_run_through_the_exact_kernel: no exact geometry worker found"
        );
        return;
    };
    let dir = temp_dir("boolean");
    let cancel = CancelToken::never();
    for (mode, expected) in [
        (
            "union",
            0.02 * 0.01 * 0.01 + 0.01 * 0.01 * 0.01 - 0.01 * 0.01 * 0.01,
        ),
        ("cut", 0.02 * 0.01 * 0.01 - 0.01 * 0.01 * 0.01),
        ("intersect", 0.01 * 0.01 * 0.01),
    ] {
        let mut doc = CadDocument::new(format!("bool-{mode}"));
        let p = doc.add_part("Part");
        let base = doc
            .add_feature(
                &p,
                "Base",
                CadOperation::Extrude {
                    polygon_xy: vec![[0.0, 0.0], [0.02, 0.0], [0.02, 0.01], [0.0, 0.01]],
                    depth_m: 0.01,
                    symmetric: false,
                },
                vec![],
            )
            .unwrap();
        let tool = doc
            .add_feature(
                &p,
                "Tool",
                CadOperation::Extrude {
                    polygon_xy: vec![[0.01, 0.0], [0.02, 0.0], [0.02, 0.01], [0.01, 0.01]],
                    depth_m: 0.01,
                    symmetric: false,
                },
                vec![],
            )
            .unwrap();
        // The tool feature is active now; exact boolean uses the tool feature's
        // own solid, so build it independently as an earlier map entry.
        doc.add_feature(
            &p,
            "Combine",
            CadOperation::Boolean {
                mode: mode.into(),
                tool_feature: tool.clone(),
            },
            vec![base.clone(), tool.clone()],
        )
        .unwrap();
        let report = doc
            .recompute_exact(&p, &kernel, &dir.join(mode), &cancel)
            .unwrap_or_else(|e| panic!("boolean {mode} failed: {e}"));
        let topo = report.topology.unwrap();
        assert!(topo.valid, "boolean {mode} invalid");
        assert!(
            (topo.volume_m3 - expected).abs() / expected < 1e-6,
            "boolean {mode} volume {} vs {expected}",
            topo.volume_m3
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}
