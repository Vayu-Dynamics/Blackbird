// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! End-to-end headless CAD workflow integration test (Milestones 1-4, 7).
//!
//! Exercises the additive modules together through their public APIs:
//! sketch -> feature document recompute -> mesh policy/identity/quality ->
//! assembly mates/interference/BOM/explode -> exchange atomic save/recovery ->
//! geometry-kernel mock seam. No external tool is invoked and no solver
//! physics is claimed.

use std::path::PathBuf;

use blackbird_cad::assembly_document::{AssemblyDocument, MateKind};
use blackbird_cad::document::{CadDocument, CadOperation};
use blackbird_cad::exchange::{
    format_support_matrix, load_json_with_recovery, plan_exchange, save_json_atomic,
    ExchangeDirection, ExchangeError, ExchangeFormat,
};
use blackbird_cad::kernel::{
    BooleanOp, GeometryKernel, GeometryOperation, GeometryRequest, MockKernel, OutputSpec,
};
use blackbird_cad::mesh_pipeline::{
    assess_mesh_quality, ensure_element_supported, plan_gmsh_step_mesh, resolve_entity_map,
    CadFaceRecord, EntityReference, EntityTarget, GmshStepRequest, KnownTargets, MeshElementType,
    MeshIdentity, MeshPolicy, MeshQualityThresholds, QualityElementInput,
};
use blackbird_cad::sketch_advanced::{AdvPoint, AdvancedConstraint, SketchProfile};
use blackbird_core::CancelToken;

fn temp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "blackbird_cad_workflow_{tag}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn rectangle_sketch() -> SketchProfile {
    let pt = |id, x, y, fixed| AdvPoint { id, x, y, fixed };
    SketchProfile {
        points: vec![
            pt(0, 0.0, 0.0, true),
            pt(1, 0.02, 0.0, false),
            pt(2, 0.02, 0.01, false),
            pt(3, 0.0, 0.01, false),
        ],
        lines: vec![[0, 1], [1, 2], [2, 3], [3, 0]],
        circles: vec![],
        arcs: vec![],
        ellipses: vec![],
        splines: vec![],
        constraints: vec![
            AdvancedConstraint::Horizontal { a: 0, b: 1 },
            AdvancedConstraint::DistanceX {
                a: 0,
                b: 1,
                value_m: 0.02,
            },
            AdvancedConstraint::Vertical { a: 1, b: 2 },
            AdvancedConstraint::DistanceY {
                a: 1,
                b: 2,
                value_m: 0.01,
            },
            AdvancedConstraint::Vertical { a: 0, b: 3 },
            AdvancedConstraint::DistanceY {
                a: 0,
                b: 3,
                value_m: 0.01,
            },
        ],
        ..Default::default()
    }
}

#[test]
fn headless_cad_workflow_runs_end_to_end() {
    // 1. Sketch: rectangle solves to fully constrained and closes as one outer profile.
    let mut sketch = rectangle_sketch();
    let solved = sketch.solve(200, 1e-9).expect("rectangle solves");
    assert!(solved.converged, "{solved:?}");
    assert_eq!(solved.status, "fully-constrained");
    let profile = sketch.validate_profile().expect("closed profile");
    assert!(profile.closed && profile.outer_loops == 1 && profile.segments == 4);

    // 2. Feature document: extrude the sketch polygon, then transform it.
    let polygon: Vec<[f64; 2]> = vec![[0.0, 0.0], [0.02, 0.0], [0.02, 0.01], [0.0, 0.01]];
    let mut doc = CadDocument::new("bracket");
    let part = doc.add_part("Plate");
    let base = doc
        .add_feature(
            &part,
            "Extrude",
            CadOperation::Extrude {
                polygon_xy: polygon,
                depth_m: 0.005,
                symmetric: false,
            },
            vec![],
        )
        .unwrap();
    let moved = doc
        .add_feature(
            &part,
            "Move",
            CadOperation::Transform {
                translate_m: [0.01, 0.0, 0.0],
                rotate_deg: [0.0, 0.0, 0.0],
                scale: 1.0,
            },
            vec![base.clone()],
        )
        .unwrap();
    let report = doc.recompute(&part).expect("recompute");
    assert_eq!(report.active_feature_count, 2);
    let shape = report.shape.expect("evaluated shape");
    assert!(shape.closed);
    let expected_volume = 0.02 * 0.01 * 0.005;
    assert!(
        (shape.signed_volume_m3() - expected_volume).abs() < 1e-12,
        "volume {}",
        shape.signed_volume_m3()
    );
    let (min, max) = shape.bounds().unwrap();
    assert!((min[0] - 0.01).abs() < 1e-9, "min {min:?}");
    assert!((max[0] - 0.03).abs() < 1e-9, "max {max:?}");

    // Suppress the move, recompute changes the hash; restore gives the original hash.
    let full_hash = report.body_hash.clone();
    doc.set_suppressed(&part, &moved, true).unwrap();
    let suppressed = doc.recompute(&part).unwrap();
    assert_ne!(suppressed.body_hash, full_hash);
    doc.set_suppressed(&part, &moved, false).unwrap();
    assert_eq!(doc.recompute(&part).unwrap().body_hash, full_hash);

    // Document round-trip preserves identity; design-only booleans are refused by name.
    let json = doc.save_json().unwrap();
    let reloaded = CadDocument::load_json(&json).unwrap();
    assert_eq!(reloaded.document_hash(), doc.document_hash());
    let mut with_boolean = doc.clone();
    with_boolean
        .add_feature(
            &part,
            "Union",
            CadOperation::Boolean {
                mode: "union".into(),
                tool_feature: base.clone(),
            },
            vec![base.clone()],
        )
        .unwrap();
    let err = with_boolean.recompute(&part).unwrap_err();
    assert!(
        format!("{err:?}").contains("UnsupportedFeature") && err.to_string().contains("boolean"),
        "{err:?}"
    );

    // 3. Mesh policy: unsupported elements refused, supported policy validates, Gmsh plan built.
    assert!(ensure_element_supported(MeshElementType::Tet10).is_err());
    let mut policy = MeshPolicy::new(MeshElementType::Tet4, 0.002);
    policy.max_size_m = Some(0.004);
    policy.validate().unwrap();
    let plan = plan_gmsh_step_mesh(&GmshStepRequest {
        input_step: "plate.step".into(),
        output_msh: "plate.msh".into(),
        policy,
    })
    .expect("gmsh plan");
    assert_eq!(plan.program, "gmsh");
    assert!(plan.args.iter().any(|a| a == "-clmax"));

    // Mesh identity tags round-trip and resolve mesh entity -> CAD face.
    let identity = MeshIdentity {
        schema_version: "bb-mesh-identity/1".into(),
        cad_faces: vec![CadFaceRecord {
            face_id: "plate/face-1".into(),
            part_id: part.clone(),
            kernel_face_index: Some(3),
            area_m2: 0.0002,
            centroid_m: [0.01, 0.005, 0.0],
            normal: [0.0, 0.0, -1.0],
        }],
        boundary_faces: vec![blackbird_cad::mesh_pipeline::BoundaryFaceTag {
            mesh_entity_id: 7,
            face_id: "plate/face-1".into(),
            part_id: Some(part.clone()),
        }],
        nodes: vec![],
    };
    let identity_json = identity.to_json_pretty().unwrap();
    let identity_back = MeshIdentity::from_json_str(&identity_json).unwrap();
    assert_eq!(identity_back, identity);
    assert_eq!(
        identity_back.face_id_for_mesh_entity(7),
        Some("plate/face-1")
    );

    // Mesh quality: one valid cube Hex8 passes; threshold defaults are explicit.
    let cube = vec![
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 1.0],
        [1.0, 1.0, 1.0],
        [0.0, 1.0, 1.0],
    ];
    let quality = assess_mesh_quality(
        &[QualityElementInput {
            id: 1,
            kind: MeshElementType::Hex8,
            points: cube,
        }],
        MeshQualityThresholds::default(),
    )
    .unwrap();
    assert!(quality.passed);
    assert_eq!(quality.elements_checked, 1);

    // Named entity resolution reports unattached names instead of dropping them.
    let mut known = KnownTargets::default();
    known.physical_groups.insert("solid".into());
    let resolution = resolve_entity_map(
        &[
            EntityReference {
                name: "body".into(),
                target: EntityTarget::PhysicalGroup {
                    group: "solid".into(),
                },
            },
            EntityReference {
                name: "wall".into(),
                target: EntityTarget::PhysicalGroup {
                    group: "missing_wall".into(),
                },
            },
        ],
        &known,
    );
    assert_eq!(resolution.attached.len(), 1);
    assert_eq!(resolution.unattached.len(), 1);
    assert_eq!(resolution.unattached[0].name, "wall");
    assert!(!resolution.all_attached);

    // 4. Assembly: two plates, base grounded, distance mate, BOM/explode/interference.
    let mut assembly = AssemblyDocument::new("bracket-assembly");
    let a = assembly
        .add_component("plate", "P-101", [0.0, 0.0, 0.0], [0.02, 0.01, 0.005])
        .unwrap();
    let b = assembly
        .add_component("block", "P-202", [0.0, 0.0, 0.0], [0.01, 0.01, 0.01])
        .unwrap();
    string_id_to_index(&mut assembly, &a, 0, true, [0.0, 0.0, 0.0]);
    string_id_to_index(&mut assembly, &b, 1, false, [0.03, 0.0, 0.0]);
    assembly.components[1].mass_kg = Some(0.5);
    let mate = assembly
        .add_mate(MateKind::Coincident {
            a: 0,
            b: 1,
            anchor_a_m: [0.02, 0.0, 0.0],
            anchor_b_m: [0.0, 0.0, 0.0],
            offset_m: 0.0,
        })
        .unwrap();
    assert_eq!(mate, "mate-0001");
    let solved = assembly.solve().expect("assembly solves");
    assert!(solved.converged, "{solved:?}");
    assert!(solved.warnings.is_empty(), "{solved:?}");
    // Coincident aligns the anchors (a anchor at world x = 0.02; b anchor at x = 0.02).
    assert!((assembly.components[1].transform.translation_m[0] - 0.02).abs() < 1e-6);

    let hits = assembly.check_interference();
    // AABB overlap pre-screen is explicit about its method.
    for hit in &hits {
        assert!(
            hit.method.contains("aabb") || hit.method.contains("AABB"),
            "{hit:?}"
        );
    }
    let bom = assembly.bill_of_materials().unwrap();
    assert_eq!(bom.rows.len(), 2);
    assert_eq!(bom.components_without_mass, 1);
    assert!(bom.total_mass_kg.is_none() || bom.components_without_mass > 0);
    let exploded = assembly.exploded_view(0.01).unwrap();
    assert_eq!(exploded.components.len(), 2);
    let asm_json = assembly.to_json_pretty().unwrap();
    let asm_back = AssemblyDocument::from_json_str(&asm_json).unwrap();
    assert_eq!(asm_back.document_hash(), assembly.document_hash());

    // 5. Exchange: exact/tessellated matrix, units required, atomic save + explicit recovery.
    let matrix = format_support_matrix();
    assert!(matrix.iter().any(|r| r.exact_geometry));
    assert!(plan_exchange(ExchangeFormat::Stl, ExchangeDirection::Export, "").is_err());
    let stl_plan = plan_exchange(ExchangeFormat::Stl, ExchangeDirection::Export, "mm").unwrap();
    assert!(!stl_plan.exact_geometry);
    assert!(stl_plan.dropped.iter().any(|d| d == "names"));

    let dir = temp_dir("exchange");
    let path = dir.join("document.json");
    let v1 = serde_json::json!({"name": "v1", "value": 1.0});
    let v2 = serde_json::json!({"name": "v2", "value": 2.0});
    save_json_atomic(&path, &v1).unwrap();
    save_json_atomic(&path, &v2).unwrap();
    let (loaded, rec) = load_json_with_recovery::<serde_json::Value>(&path, false).unwrap();
    assert_eq!(loaded, v2);
    assert!(!rec.recovered_from_backup);
    std::fs::write(&path, b"{broken").unwrap();
    assert!(matches!(
        load_json_with_recovery::<serde_json::Value>(&path, false),
        Err(ExchangeError::Corrupt { .. })
    ));
    let (recovered, rec) = load_json_with_recovery::<serde_json::Value>(&path, true).unwrap();
    assert_eq!(recovered, v1);
    assert!(rec.recovered_from_backup);
    let _ = std::fs::remove_dir_all(&dir);

    // 6. Kernel seam: mock answers make_box and refuses unsupported operations by name.
    let kernel = MockKernel::new();
    let cancel = CancelToken::new();
    let probe = kernel.probe(&cancel).expect("mock probe");
    assert!(probe.health.healthy);
    let mut request = GeometryRequest::new(
        "box-1",
        GeometryOperation::MakeBox {
            width_m: 1.0,
            height_m: 2.0,
            depth_m: 3.0,
        },
    );
    request.output = OutputSpec {
        step_path: Some("C:/bb-test/box-1.step".into()),
        stl_path: None,
    };
    let response = kernel.execute(&request, &cancel).expect("mock make_box");
    assert!(response.ok);
    assert_eq!(
        response.measured.as_ref().and_then(|m| m.volume_m3),
        Some(6.0)
    );
    let limited = MockKernel::unsupported("boolean");
    let mut request = GeometryRequest::new(
        "bool-1",
        GeometryOperation::Boolean {
            mode: BooleanOp::Union,
            base_step: "C:/bb-test/a.step".into(),
            tool_step: "C:/bb-test/b.step".into(),
        },
    );
    request.output = OutputSpec {
        step_path: Some("C:/bb-test/bool-1.step".into()),
        stl_path: None,
    };
    assert!(limited.execute(&request, &cancel).is_err());
}

fn string_id_to_index(
    assembly: &mut AssemblyDocument,
    id: &str,
    index: usize,
    grounded: bool,
    translation: [f64; 3],
) {
    assert_eq!(assembly.components[index].id, id);
    assembly.components[index].grounded = grounded;
    assembly.components[index].transform.translation_m = translation;
}
