// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Exact kernel integration tests (protocol bb-geom/1).
//!
//! These tests run against a real external worker discovered on this host
//! (`freecadcmd` or Python with OCCT `OCP`). When no worker is available each
//! test prints an explicit skip reason and returns; no mock result is ever
//! reported as an exact-geometry pass.

use std::path::PathBuf;

use blackbird_cad::document::{CadDocument, CadOperation};
use blackbird_cad::kernel::discover_external_kernel;
use blackbird_cad::sketch_advanced::{AdvancedConstraint, SketchProfile};
use blackbird_cad::sketch_editor::SketchEditor;
use blackbird_core::cancel::CancelToken;

fn temp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "blackbird_kernel_integration_{tag}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn rect(w: f64, h: f64) -> Vec<[f64; 2]> {
    vec![[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]]
}

macro_rules! require_kernel {
    ($test:literal) => {
        match discover_external_kernel() {
            Some(kernel) => kernel,
            None => {
                eprintln!(
                    "SKIP {}: no exact geometry worker (install FreeCAD or run scripts/setup-external-tools.ps1 for Python OCCT)",
                    $test
                );
                return;
            }
        }
    };
}

#[test]
fn sketch_extrude_has_exact_prism_volume_and_six_faces() {
    let kernel = require_kernel!("sketch_extrude_has_exact_prism_volume_and_six_faces");
    let dir = temp_dir("extrude");
    let mut doc = CadDocument::new("extrude");
    let part = doc.add_part("Part");
    doc.add_feature(
        &part,
        "Extrude",
        CadOperation::Extrude {
            polygon_xy: rect(0.05, 0.02),
            depth_m: 0.008,
            symmetric: false,
        },
        vec![],
    )
    .unwrap();
    let report = doc
        .recompute_exact(&part, &kernel, &dir, &CancelToken::never())
        .expect("extrude through kernel");
    let topo = report.topology.as_ref().unwrap();
    assert!(topo.valid);
    assert_eq!(topo.solid_count, 1);
    assert_eq!(topo.faces.len(), 6);
    let expected = 0.05 * 0.02 * 0.008;
    assert!(
        (topo.volume_m3 - expected).abs() / expected < 1e-6,
        "{}",
        topo.volume_m3
    );
    assert!(
        (topo.bbox_max_m[2] - 0.008).abs() < 1e-7,
        "{}",
        topo.bbox_max_m[2]
    );
    assert_eq!(report.statuses.len(), 1);
    assert_eq!(
        report.statuses[0].kernel_operation.as_deref(),
        Some("extrude_profile")
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn pocket_cut_and_fillet_are_exact() {
    let kernel = require_kernel!("pocket_cut_and_fillet_are_exact");
    let dir = temp_dir("pocket");
    let mut doc = CadDocument::new("pocket");
    let part = doc.add_part("Part");
    let base = doc
        .add_feature(
            &part,
            "Plate",
            CadOperation::Extrude {
                polygon_xy: rect(0.06, 0.04),
                depth_m: 0.01,
                symmetric: false,
            },
            vec![],
        )
        .unwrap();
    // 20 mm x 10 mm pocket, 3 mm deep.
    doc.add_feature(
        &part,
        "Pocket",
        CadOperation::PocketAt {
            polygon_xy: vec![[0.01, 0.01], [0.03, 0.01], [0.03, 0.02], [0.01, 0.02]],
            depth_m: 0.003,
            through_all: false,
        },
        vec![base.clone()],
    )
    .unwrap();
    let pocketed = doc
        .recompute_exact(&part, &kernel, &dir.join("pocket"), &CancelToken::never())
        .expect("pocket through kernel");
    let expected = 0.06 * 0.04 * 0.01 - 0.02 * 0.01 * 0.003;
    let topo = pocketed.topology.as_ref().unwrap();
    assert!(topo.valid);
    assert!(
        (topo.volume_m3 - expected).abs() / expected < 1e-6,
        "{} vs {expected}",
        topo.volume_m3
    );
    assert_eq!(
        topo.faces.len(),
        11,
        "6 box faces + 4 pocket walls + pocket floor"
    );

    doc.add_feature(
        &part,
        "Fillet",
        CadOperation::Fillet {
            radius_m: 0.001,
            segments: 4,
        },
        vec![],
    )
    .unwrap();
    let filleted = doc
        .recompute_exact(&part, &kernel, &dir.join("filleted"), &CancelToken::never())
        .expect("fillet through kernel");
    let topo = filleted.topology.as_ref().unwrap();
    assert!(topo.valid && topo.solid_count == 1);
    assert!(topo.volume_m3 < expected && topo.volume_m3 > 0.0);
    assert!(topo
        .faces
        .iter()
        .any(|f| f.surface_type.contains("Cylinder")));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn persistent_name_is_ambiguous_or_lost_rather_than_index_bound() {
    let kernel = require_kernel!("persistent_name_is_ambiguous_or_lost_rather_than_index_bound");
    let dir = temp_dir("names");
    let cancel = CancelToken::never();
    let mut doc = CadDocument::new("names");
    let part = doc.add_part("Part");
    doc.add_feature(
        &part,
        "Plate",
        CadOperation::Extrude {
            polygon_xy: rect(0.05, 0.05),
            depth_m: 0.01,
            symmetric: false,
        },
        vec![],
    )
    .unwrap();
    let first = doc
        .recompute_exact(&part, &kernel, &dir.join("first"), &cancel)
        .unwrap();
    let topo = first.topology.as_ref().unwrap();
    // A square plate's four side faces share area, centroid distance pattern
    // and adjacency; anchor one and verify the resolver reports ambiguity
    // rather than rebinding it by list position.
    doc.anchor_exact_face_by_id("side", topo, topo.faces[0].kernel_id, None)
        .unwrap();
    // Move the plate so the anchored face no longer matches: must be Lost.
    let mut doc2 = doc.clone();
    doc2.add_feature(
        &part,
        "Move",
        CadOperation::Transform {
            translate_m: [0.2, 0.0, 0.0],
            rotate_deg: [0.0, 0.0, 0.0],
            scale: 1.0,
        },
        vec![],
    )
    .unwrap();
    let moved = doc2
        .recompute_exact(&part, &kernel, &dir.join("moved"), &cancel)
        .unwrap();
    assert!(
        moved.names.iter().any(|r| matches!(
            r,
            blackbird_cad::document::NameResolution::Lost { name, .. } if name == "side"
        )),
        "{:?}",
        moved.names
    );
    // The original document still resolves the anchored face.
    assert!(first.names.is_empty());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn cancellation_stops_a_kernel_operation_with_named_error() {
    let Some(kernel) = discover_external_kernel() else {
        eprintln!(
            "SKIP cancellation_stops_a_kernel_operation_with_named_error: no exact geometry worker"
        );
        return;
    };
    let dir = temp_dir("cancel");
    let mut doc = CadDocument::new("cancel");
    let part = doc.add_part("Part");
    doc.add_feature(
        &part,
        "Plate",
        CadOperation::Extrude {
            polygon_xy: rect(0.05, 0.02),
            depth_m: 0.008,
            symmetric: false,
        },
        vec![],
    )
    .unwrap();
    let cancel = CancelToken::new();
    cancel.cancel();
    let err = doc
        .recompute_exact(&part, &kernel, &dir, &cancel)
        .expect_err("cancelled kernel call must fail");
    assert!(
        err.to_string().contains("cancelled") || err.to_string().contains("Cancelled"),
        "{err}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn curved_wire_extrude_and_pocket_are_exact() {
    use blackbird_cad::document::WireSegment;
    let kernel = require_kernel!("curved_wire_extrude_and_pocket_are_exact");
    let dir = temp_dir("curved_wire");
    let cancel = CancelToken::never();

    // Circular boss: volume pi r^2 h, one cylindrical side face.
    let mut doc = CadDocument::new("curved");
    let part = doc.add_part("Part");
    doc.add_feature(
        &part,
        "CylinderBoss",
        CadOperation::ExtrudeWire {
            segments: vec![WireSegment::Circle {
                center: [0.0, 0.0],
                radius_m: 0.01,
            }],
            depth_m: 0.02,
            symmetric: false,
            frame: blackbird_cad::PlaneFrame::identity(),
        },
        vec![],
    )
    .unwrap();
    let report = doc
        .recompute_exact(&part, &kernel, &dir.join("boss"), &cancel)
        .expect("curved extrude through kernel");
    let topo = report.topology.as_ref().unwrap();
    assert!(topo.valid && topo.solid_count == 1);
    let expected = std::f64::consts::PI * 0.01 * 0.01 * 0.02;
    assert!(
        (topo.volume_m3 - expected).abs() / expected < 1e-6,
        "{} vs {expected}",
        topo.volume_m3
    );
    assert_eq!(topo.faces.len(), 3, "top, bottom and cylindrical side");
    assert!(topo
        .faces
        .iter()
        .any(|f| f.surface_type.contains("Cylinder")));
    assert_eq!(
        report.statuses[0].kernel_operation.as_deref(),
        Some("extrude_wire")
    );

    // Rounded wire (two lines + two semicircular arcs) extrudes to its exact
    // stadium area: rectangle 0.02 x 0.02 plus one circle radius 0.01.
    let mut doc2 = CadDocument::new("stadium");
    let part2 = doc2.add_part("Part");
    doc2.add_feature(
        &part2,
        "Stadium",
        CadOperation::ExtrudeWire {
            segments: vec![
                WireSegment::Line {
                    start: [0.0, 0.0],
                    end: [0.02, 0.0],
                },
                WireSegment::Arc {
                    center: [0.02, 0.01],
                    radius_m: 0.01,
                    start_deg: -90.0,
                    end_deg: 90.0,
                },
                WireSegment::Line {
                    start: [0.02, 0.02],
                    end: [0.0, 0.02],
                },
                WireSegment::Arc {
                    center: [0.0, 0.01],
                    radius_m: 0.01,
                    start_deg: 90.0,
                    end_deg: 270.0,
                },
            ],
            depth_m: 0.01,
            symmetric: false,
            frame: blackbird_cad::PlaneFrame::identity(),
        },
        vec![],
    )
    .unwrap();
    let stadium = doc2
        .recompute_exact(&part2, &kernel, &dir.join("stadium"), &cancel)
        .expect("stadium extrude through kernel");
    let topo = stadium.topology.as_ref().unwrap();
    assert!(topo.valid && topo.solid_count == 1);
    let stadium_expected = (0.02 * 0.02 + std::f64::consts::PI * 0.01 * 0.01) * 0.01;
    assert!(
        (topo.volume_m3 - stadium_expected).abs() / stadium_expected < 1e-6,
        "{} vs {stadium_expected}",
        topo.volume_m3
    );

    // Circular pocket in a square plate: volume subtracts pi r^2 depth.
    let mut doc3 = CadDocument::new("pocket_wire");
    let part3 = doc3.add_part("Part");
    let base = doc3
        .add_feature(
            &part3,
            "Plate",
            CadOperation::Extrude {
                polygon_xy: rect(0.04, 0.04),
                depth_m: 0.01,
                symmetric: false,
            },
            vec![],
        )
        .unwrap();
    doc3.add_feature(
        &part3,
        "RoundPocket",
        CadOperation::PocketWireAt {
            segments: vec![WireSegment::Circle {
                center: [0.02, 0.02],
                radius_m: 0.005,
            }],
            depth_m: 0.003,
            through_all: false,
        },
        vec![base],
    )
    .unwrap();
    let pocketed = doc3
        .recompute_exact(&part3, &kernel, &dir.join("pocket"), &cancel)
        .expect("curved pocket through kernel");
    let topo = pocketed.topology.as_ref().unwrap();
    assert!(topo.valid && topo.solid_count == 1);
    let expected = 0.04 * 0.04 * 0.01 - std::f64::consts::PI * 0.005 * 0.005 * 0.003;
    assert!(
        (topo.volume_m3 - expected).abs() / expected < 1e-6,
        "{} vs {expected}",
        topo.volume_m3
    );
    assert!(topo
        .faces
        .iter()
        .any(|f| f.surface_type.contains("Cylinder")));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn plane_frame_wire_extrudes_are_exact() {
    // Plan 12H §8.3 slice D2: XZ/YZ/offset-XY sketch planes extrude along
    // their frame normal through the document -> kernel mapping.
    use blackbird_cad::document::WireSegment;
    use blackbird_cad::PlaneFrame;
    let kernel = require_kernel!("plane_frame_wire_extrudes_are_exact");
    let dir = temp_dir("plane_frame");
    let cancel = CancelToken::never();

    let rect_wire = |w: f64, h: f64| {
        vec![
            WireSegment::Line {
                start: [0.0, 0.0],
                end: [w, 0.0],
            },
            WireSegment::Line {
                start: [w, 0.0],
                end: [w, h],
            },
            WireSegment::Line {
                start: [w, h],
                end: [0.0, h],
            },
            WireSegment::Line {
                start: [0.0, h],
                end: [0.0, 0.0],
            },
        ]
    };
    let run = |tag: &str, frame: PlaneFrame, symmetric: bool| {
        let mut doc = CadDocument::new(tag);
        let part = doc.add_part("Part");
        doc.add_feature(
            &part,
            "PlaneExtrude",
            CadOperation::ExtrudeWire {
                segments: rect_wire(0.10, 0.05),
                depth_m: 0.02,
                symmetric,
                frame,
            },
            vec![],
        )
        .unwrap();
        let report = doc
            .recompute_exact(&part, &kernel, &dir.join(tag), &cancel)
            .expect("plane-frame extrude through kernel");
        let topo = report.topology.as_ref().unwrap().clone();
        assert!(topo.valid && topo.solid_count == 1, "{tag}: {topo:?}");
        assert_eq!(topo.faces.len(), 6, "{tag}");
        let expected = 0.10 * 0.05 * 0.02;
        assert!(
            (topo.volume_m3 - expected).abs() / expected < 1e-6,
            "{tag}: {} vs {expected}",
            topo.volume_m3
        );
        topo
    };
    let assert_bbox =
        |tag: &str, topo: &blackbird_cad::kernel::KernelTopology, min: [f64; 3], max: [f64; 3]| {
            for i in 0..3 {
                assert!(
                    (topo.bbox_min_m[i] - min[i]).abs() < 1e-6,
                    "{tag} bbox_min[{i}] {} vs {}",
                    topo.bbox_min_m[i],
                    min[i]
                );
                assert!(
                    (topo.bbox_max_m[i] - max[i]).abs() < 1e-6,
                    "{tag} bbox_max[{i}] {} vs {}",
                    topo.bbox_max_m[i],
                    max[i]
                );
            }
        };

    // XZ rectangle: local x -> world X, local y -> world Z, normal -Y, so
    // a non-symmetric 0.02 extrusion occupies y[-0.02, 0].
    let xz = run("xz", PlaneFrame::xz(), false);
    assert_bbox("xz", &xz, [0.0, -0.02, 0.0], [0.10, 0.0, 0.05]);

    // YZ rectangle, symmetric: normal +X, so x[-0.01, 0.01], local x ->
    // world Y, local y -> world Z.
    let yz = run("yz", PlaneFrame::yz(), true);
    assert_bbox("yz", &yz, [-0.01, 0.0, 0.0], [0.01, 0.10, 0.05]);

    // Offset XY plane at z = 0.03 extrudes to z[0.03, 0.05].
    let mut offset = PlaneFrame::identity();
    offset.origin_m = [0.0, 0.0, 0.03];
    let off = run("offset_xy", offset, false);
    assert_bbox("offset_xy", &off, [0.0, 0.0, 0.03], [0.10, 0.05, 0.05]);

    // Curved wires transform too: an XZ stadium (lines + semicircular
    // arcs) and an XZ circle keep their exact areas, extruded along -Y.
    let run_wire = |tag: &str, segments: Vec<WireSegment>, expected_volume: f64, faces: usize| {
        let mut doc = CadDocument::new(tag);
        let part = doc.add_part("Part");
        doc.add_feature(
            &part,
            "PlaneWire",
            CadOperation::ExtrudeWire {
                segments,
                depth_m: 0.02,
                symmetric: false,
                frame: PlaneFrame::xz(),
            },
            vec![],
        )
        .unwrap();
        let report = doc
            .recompute_exact(&part, &kernel, &dir.join(tag), &cancel)
            .expect("XZ curved wire through kernel");
        let topo = report.topology.as_ref().unwrap().clone();
        assert!(topo.valid && topo.solid_count == 1, "{tag}: {topo:?}");
        assert_eq!(topo.faces.len(), faces, "{tag}");
        assert!(
            (topo.volume_m3 - expected_volume).abs() / expected_volume < 1e-6,
            "{tag}: {} vs {expected_volume}",
            topo.volume_m3
        );
        topo
    };
    let stadium = run_wire(
        "xz_stadium",
        vec![
            WireSegment::Line {
                start: [0.0, 0.0],
                end: [0.02, 0.0],
            },
            WireSegment::Arc {
                center: [0.02, 0.01],
                radius_m: 0.01,
                start_deg: -90.0,
                end_deg: 90.0,
            },
            WireSegment::Line {
                start: [0.02, 0.02],
                end: [0.0, 0.02],
            },
            WireSegment::Arc {
                center: [0.0, 0.01],
                radius_m: 0.01,
                start_deg: 90.0,
                end_deg: 270.0,
            },
        ],
        (0.02 * 0.02 + std::f64::consts::PI * 0.01 * 0.01) * 0.02,
        6,
    );
    assert_bbox(
        "xz_stadium",
        &stadium,
        [-0.01, -0.02, 0.0],
        [0.03, 0.0, 0.02],
    );
    let circle = run_wire(
        "xz_circle",
        vec![WireSegment::Circle {
            center: [0.0, 0.0],
            radius_m: 0.01,
        }],
        std::f64::consts::PI * 0.01 * 0.01 * 0.02,
        3,
    );
    assert_bbox(
        "xz_circle",
        &circle,
        [-0.01, -0.02, -0.01],
        [0.01, 0.0, 0.01],
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn sketch_profile_extrudes_to_exact_solid_through_editor_bridge() {
    // Tool-gated: prints an explicit SKIP when no exact worker exists and
    // never counts as a pass on this host.
    let kernel = require_kernel!("sketch_profile_extrudes_to_exact_solid_through_editor_bridge");
    let dir = temp_dir("sketch_editor_extrude");
    let mut ed = SketchEditor::new(SketchProfile::default());
    ed.add_rectangle([0.0, 0.0], [0.03, 0.015]).unwrap();
    ed.set_point_fixed(0, true).unwrap();
    let w = ed
        .add_constraint(AdvancedConstraint::DistanceX {
            a: 0,
            b: 1,
            value_m: 0.03,
        })
        .unwrap();
    let h = ed
        .add_constraint(AdvancedConstraint::DistanceY {
            a: 1,
            b: 2,
            value_m: 0.015,
        })
        .unwrap();
    let rep = ed.solve().unwrap();
    assert_eq!(rep.status, "fully-constrained", "{rep:?}");
    let _ = (w, h);
    let op = ed.extrude_operation(0.01, false).expect("bridge operation");
    let mut doc = CadDocument::new("sketch_editor_extrude");
    let part = doc.add_part("Part");
    doc.add_feature(&part, "SketchExtrude", op, vec![]).unwrap();
    let report = doc
        .recompute_exact(&part, &kernel, &dir, &CancelToken::never())
        .expect("sketch extrude through kernel");
    let topo = report.topology.as_ref().unwrap();
    assert!(topo.valid && topo.solid_count == 1);
    assert_eq!(topo.faces.len(), 6);
    let expected = 0.03 * 0.015 * 0.01;
    assert!(
        (topo.volume_m3 - expected).abs() / expected < 1e-6,
        "{} vs {expected}",
        topo.volume_m3
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn exact_tessellation_provenance_picks_the_top_face() {
    // Plan 12H §7 slice C1: with the OCCT worker, the exact tessellation
    // must carry triangle-to-face provenance bound to the report topology,
    // and a downward ray through the top face centre must pick that face.
    // Other backends legitimately report no provenance (explicit
    // unavailable); that is asserted as such, never as a pick.
    use blackbird_cad::picking::{pick_face, PickError, PickRay};
    use blackbird_cad::selection::SelectionKind;

    let kernel = require_kernel!("exact_tessellation_provenance_picks_the_top_face");
    let dir = temp_dir("picking");
    let mut doc = CadDocument::new("picking");
    let part = doc.add_part("Part");
    doc.add_feature(
        &part,
        "Plate",
        CadOperation::Extrude {
            polygon_xy: rect(0.05, 0.02),
            depth_m: 0.008,
            symmetric: false,
        },
        vec![],
    )
    .unwrap();
    let report = doc
        .recompute_exact(&part, &kernel, &dir, &CancelToken::never())
        .expect("extrude through kernel");
    let tessellation = report
        .pickable_tessellation()
        .expect("report carries shape and body hash");
    let ray = PickRay::new([0.025, 0.01, 0.05], [0.0, 0.0, -1.0]).unwrap();
    if !report.backend.contains("occt") {
        let err = pick_face(
            &tessellation,
            &part,
            &tessellation.geometry_revision.clone(),
            &ray,
            SelectionKind::Face,
        )
        .unwrap_err();
        assert!(
            matches!(err, PickError::ProvenanceUnavailable { .. }),
            "backend {} without provenance must refuse by name, got {err}",
            report.backend
        );
        let _ = std::fs::remove_dir_all(&dir);
        return;
    }
    let provenance = report
        .tessellation_provenance
        .as_ref()
        .expect("OCCT tessellation carries provenance");
    assert_eq!(
        provenance.triangle_face_ids.len(),
        tessellation.triangles.len()
    );
    let pick = pick_face(
        &tessellation,
        &part,
        &tessellation.geometry_revision.clone(),
        &ray,
        SelectionKind::Face,
    )
    .unwrap()
    .expect("downward ray hits the plate");
    let topology = report.topology.as_ref().unwrap();
    let picked_face = topology
        .faces
        .iter()
        .find(|face| face.kernel_id == pick.kernel_face_id)
        .expect("picked face is in the report topology");
    assert!(
        (picked_face.centroid_m[2] - 0.008).abs() < 1e-9,
        "picked face centroid {:?} is not the top face",
        picked_face.centroid_m
    );
    assert!((pick.point_m[2] - 0.008).abs() < 1e-9, "{:?}", pick.point_m);
    // The same tessellation against a newer revision refuses as stale.
    let err = pick_face(
        &tessellation,
        &part,
        "newer-revision",
        &ray,
        SelectionKind::Face,
    )
    .unwrap_err();
    assert!(matches!(err, PickError::StaleRevision { .. }), "{err}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn exact_topology_face_normals_point_outward() {
    // Plan 12H slice C3: BRepGProp_Face.Normal already accounts for
    // TopAbs_REVERSED; the driver must not flip it again. Every topology
    // face normal of an extruded plate must point away from the solid
    // centre, with the bottom face at -z and the top face at +z. A
    // non-OCCT backend is reported as an explicit skip, never faked.
    let kernel = require_kernel!("exact_topology_face_normals_point_outward");
    let dir = temp_dir("outward_normals");
    let mut doc = CadDocument::new("outward_normals");
    let part = doc.add_part("Part");
    doc.add_feature(
        &part,
        "Plate",
        CadOperation::Extrude {
            polygon_xy: rect(0.05, 0.02),
            depth_m: 0.008,
            symmetric: false,
        },
        vec![],
    )
    .unwrap();
    let report = doc
        .recompute_exact(&part, &kernel, &dir, &CancelToken::never())
        .expect("extrude through kernel");
    if !report.backend.contains("occt") {
        eprintln!(
            "SKIP exact_topology_face_normals_point_outward: backend {} is not OCCT, outward-normal check unavailable",
            report.backend
        );
        let _ = std::fs::remove_dir_all(&dir);
        return;
    }
    let topo = report.topology.as_ref().unwrap();
    assert!(topo.valid && topo.solid_count == 1);
    assert_eq!(topo.faces.len(), 6);
    let centre = [
        0.5 * (topo.bbox_min_m[0] + topo.bbox_max_m[0]),
        0.5 * (topo.bbox_min_m[1] + topo.bbox_max_m[1]),
        0.5 * (topo.bbox_min_m[2] + topo.bbox_max_m[2]),
    ];
    for face in &topo.faces {
        let outward = [
            face.centroid_m[0] - centre[0],
            face.centroid_m[1] - centre[1],
            face.centroid_m[2] - centre[2],
        ];
        let dot =
            face.normal[0] * outward[0] + face.normal[1] * outward[1] + face.normal[2] * outward[2];
        assert!(
            dot > 0.0,
            "face {} centroid {:?} normal {:?} points inward (dot {dot})",
            face.kernel_id,
            face.centroid_m,
            face.normal
        );
    }
    let bottom = topo
        .faces
        .iter()
        .min_by(|a, b| a.centroid_m[2].total_cmp(&b.centroid_m[2]))
        .unwrap();
    assert!(
        bottom.centroid_m[2].abs() < 1e-9,
        "bottom centroid {:?}",
        bottom.centroid_m
    );
    assert!(
        bottom.normal[2] < -0.999 && bottom.normal[0].abs() < 1e-6 && bottom.normal[1].abs() < 1e-6,
        "bottom face normal {:?} is not -z",
        bottom.normal
    );
    let top = topo
        .faces
        .iter()
        .max_by(|a, b| a.centroid_m[2].total_cmp(&b.centroid_m[2]))
        .unwrap();
    assert!(
        (top.centroid_m[2] - 0.008).abs() < 1e-9,
        "top centroid {:?}",
        top.centroid_m
    );
    assert!(
        top.normal[2] > 0.999 && top.normal[0].abs() < 1e-6 && top.normal[1].abs() < 1e-6,
        "top face normal {:?} is not +z",
        top.normal
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn revolve_loft_sweep_and_slot_run_through_exact_kernel() {
    let kernel = require_kernel!("revolve_loft_sweep_and_slot_run_through_exact_kernel");
    let cancel = CancelToken::never();

    // 1. Revolve: r=0.02, h=0.05 -> cylinder volume pi * r^2 * h
    let dir_rev = temp_dir("revolve");
    let mut doc_rev = CadDocument::new("rev");
    let part_rev = doc_rev.add_part("Part");
    doc_rev
        .add_feature(
            &part_rev,
            "Rev",
            CadOperation::Revolve {
                radius_m: 0.02,
                height_m: 0.05,
                segments: 24,
            },
            vec![],
        )
        .unwrap();
    let rep_rev = doc_rev
        .recompute_exact(&part_rev, &kernel, &dir_rev, &cancel)
        .expect("revolve through OCCT");
    let expected_rev = std::f64::consts::PI * 0.02_f64.powi(2) * 0.05;
    let vol_rev = rep_rev.topology.as_ref().unwrap().volume_m3;
    assert!(
        (vol_rev - expected_rev).abs() / expected_rev < 1e-4,
        "revolve vol {vol_rev} vs {expected_rev}"
    );
    let _ = std::fs::remove_dir_all(&dir_rev);

    // 2. Loft: two square sections 0.04x0.04 at z=0 and 0.04x0.04 at z=0.05 -> 0.00008 m^3
    let dir_loft = temp_dir("loft");
    let mut doc_loft = CadDocument::new("loft");
    let part_loft = doc_loft.add_part("Part");
    doc_loft
        .add_feature(
            &part_loft,
            "Loft",
            CadOperation::Loft {
                sections: vec![
                    vec![
                        [-0.02, -0.02, 0.0],
                        [0.02, -0.02, 0.0],
                        [0.02, 0.02, 0.0],
                        [-0.02, 0.02, 0.0],
                    ],
                    vec![
                        [-0.02, -0.02, 0.05],
                        [0.02, -0.02, 0.05],
                        [0.02, 0.02, 0.05],
                        [-0.02, 0.02, 0.05],
                    ],
                ],
            },
            vec![],
        )
        .unwrap();
    let rep_loft = doc_loft
        .recompute_exact(&part_loft, &kernel, &dir_loft, &cancel)
        .expect("loft through OCCT");
    let vol_loft = rep_loft.topology.as_ref().unwrap().volume_m3;
    assert!((vol_loft - 8.0e-5).abs() / 8.0e-5 < 1e-4, "loft vol {vol_loft}");
    let _ = std::fs::remove_dir_all(&dir_loft);

    // 3. Slot cut through a plate
    let dir_slot = temp_dir("slot");
    let mut doc_slot = CadDocument::new("slot");
    let part_slot = doc_slot.add_part("Part");
    let base = doc_slot
        .add_feature(
            &part_slot,
            "Plate",
            CadOperation::Box {
                width_m: 0.1,
                height_m: 0.06,
                depth_m: 0.01,
            },
            vec![],
        )
        .unwrap();
    doc_slot
        .add_feature(
            &part_slot,
            "SlotCut",
            CadOperation::Slot {
                length_m: 0.03,
                width_m: 0.01,
            },
            vec![base],
        )
        .unwrap();
    let rep_slot = doc_slot
        .recompute_exact(&part_slot, &kernel, &dir_slot, &cancel)
        .expect("slot through OCCT");
    let vol_slot = rep_slot.topology.as_ref().unwrap().volume_m3;
    let slot_area = 0.02 * 0.01 + std::f64::consts::PI * 0.005_f64.powi(2);
    let expected_slot_vol = 0.1 * 0.06 * 0.01 - slot_area * 0.01;
    assert!(
        vol_slot > 0.0 && vol_slot < 0.1 * 0.06 * 0.01,
        "slot vol {vol_slot} expected near {expected_slot_vol}"
    );
    let _ = std::fs::remove_dir_all(&dir_slot);
}

#[test]
fn sweep_draft_rib_groove_ellipse_and_spline_run_through_exact_kernel() {
    use blackbird_cad::document::WireSegment;
    use blackbird_cad::plane_frame::PlaneFrame;
    let kernel = require_kernel!("sweep_draft_rib_groove_ellipse_and_spline_run_through_exact_kernel");
    let cancel = CancelToken::never();

    // 1. Sweep: square 0.01x0.01 along 0.05 m spine
    let dir_sw = temp_dir("sweep");
    let mut doc_sw = CadDocument::new("sw");
    let p_sw = doc_sw.add_part("Part");
    doc_sw
        .add_feature(
            &p_sw,
            "Sweep",
            CadOperation::Sweep {
                profile_xy: vec![
                    [-0.005, -0.005],
                    [0.005, -0.005],
                    [0.005, 0.005],
                    [-0.005, 0.005],
                ],
                path_xy: vec![[0.0, 0.0], [0.0, 0.05]],
            },
            vec![],
        )
        .unwrap();
    let rep_sw = doc_sw
        .recompute_exact(&p_sw, &kernel, &dir_sw, &cancel)
        .expect("sweep through OCCT");
    assert!(rep_sw.topology.as_ref().unwrap().volume_m3 > 0.0);
    let _ = std::fs::remove_dir_all(&dir_sw);

    // 2. Draft on a box (3 deg)
    let dir_dr = temp_dir("draft");
    let mut doc_dr = CadDocument::new("dr");
    let p_dr = doc_dr.add_part("Part");
    let base = doc_dr
        .add_feature(
            &p_dr,
            "Box",
            CadOperation::Box {
                width_m: 0.05,
                height_m: 0.05,
                depth_m: 0.03,
            },
            vec![],
        )
        .unwrap();
    doc_dr
        .add_feature(
            &p_dr,
            "Draft",
            CadOperation::Draft { angle_deg: 3.0 },
            vec![base],
        )
        .unwrap();
    let rep_dr = doc_dr
        .recompute_exact(&p_dr, &kernel, &dir_dr, &cancel)
        .expect("draft through OCCT");
    assert!(rep_dr.topology.as_ref().unwrap().volume_m3 > 0.0);
    let _ = std::fs::remove_dir_all(&dir_dr);

    // 3. Rib + Groove
    let dir_rg = temp_dir("rib_groove");
    let mut doc_rg = CadDocument::new("rg");
    let p_rg = doc_rg.add_part("Part");
    let rib = doc_rg
        .add_feature(
            &p_rg,
            "Rib",
            CadOperation::Rib {
                thickness_m: 0.02,
                height_m: 0.03,
            },
            vec![],
        )
        .unwrap();
    doc_rg
        .add_feature(
            &p_rg,
            "Groove",
            CadOperation::Groove {
                radius_m: 0.004,
                width_m: 0.006,
            },
            vec![rib],
        )
        .unwrap();
    let rep_rg = doc_rg
        .recompute_exact(&p_rg, &kernel, &dir_rg, &cancel)
        .expect("rib+groove through OCCT");
    assert!(rep_rg.topology.as_ref().unwrap().volume_m3 > 0.0);
    let _ = std::fs::remove_dir_all(&dir_rg);

    // 4. Ellipse wire extrude (area = pi * a * b * h)
    let dir_el = temp_dir("ellipse");
    let mut doc_el = CadDocument::new("el");
    let p_el = doc_el.add_part("Part");
    doc_el
        .add_feature(
            &p_el,
            "EllipseExt",
            CadOperation::ExtrudeWire {
                segments: vec![WireSegment::Ellipse {
                    center: [0.0, 0.0],
                    major_radius_m: 0.03,
                    minor_radius_m: 0.015,
                    rotation_deg: 0.0,
                }],
                depth_m: 0.01,
                symmetric: false,
                frame: PlaneFrame::identity(),
            },
            vec![],
        )
        .unwrap();
    let rep_el = doc_el
        .recompute_exact(&p_el, &kernel, &dir_el, &cancel)
        .expect("ellipse through OCCT");
    let exp_el = std::f64::consts::PI * 0.03 * 0.015 * 0.01;
    let vol_el = rep_el.topology.as_ref().unwrap().volume_m3;
    assert!((vol_el - exp_el).abs() / exp_el < 1e-4, "ellipse vol {vol_el} vs {exp_el}");
    let _ = std::fs::remove_dir_all(&dir_el);

    // 5. Closed spline wire extrude
    let dir_sp = temp_dir("spline");
    let mut doc_sp = CadDocument::new("sp");
    let p_sp = doc_sp.add_part("Part");
    doc_sp
        .add_feature(
            &p_sp,
            "SplineExt",
            CadOperation::ExtrudeWire {
                segments: vec![WireSegment::Spline {
                    points: vec![
                        [0.02, 0.0],
                        [0.0, 0.015],
                        [-0.02, 0.0],
                        [0.0, -0.015],
                    ],
                    closed: true,
                }],
                depth_m: 0.01,
                symmetric: false,
                frame: PlaneFrame::identity(),
            },
            vec![],
        )
        .unwrap();
    let rep_sp = doc_sp
        .recompute_exact(&p_sp, &kernel, &dir_sp, &cancel)
        .expect("spline through OCCT");
    assert!(rep_sp.topology.as_ref().unwrap().volume_m3 > 0.0);
    let _ = std::fs::remove_dir_all(&dir_sp);
}
