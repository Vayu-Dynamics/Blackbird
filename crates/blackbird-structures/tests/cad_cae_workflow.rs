// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! CAD -> CAE linkage test (Milestones 5-6): real material record -> failure
//! assessment -> postprocess view/probes -> DOF budget -> extended material
//! packet. Headless, deterministic, no solver run and no fabricated data.

use std::path::PathBuf;

use blackbird_structures::dof_estimator::{
    estimate_structural_dofs, DofEstimateError, DofEstimateRequest,
};
use blackbird_structures::failure::{
    assess_failure, ElementStressDemand, FailureCriterion, FailureError, FailurePolicy,
};
use blackbird_structures::material::MaterialRecord;
use blackbird_structures::material_v2::{
    engineering_to_true_plastic, EngineeringPoint, MaterialExtension, MaterialV2Error,
    PropertyProvenance, TemperatureTable, TemperatureValue,
};
use blackbird_structures::mesh::{ElementKind, ElementRecord, StructMesh};
use blackbird_structures::postprocess::{
    build_postprocess_view, probe_element, probe_node, AveragingPolicy, DeformationScale,
    PostprocessError, StressDisplayBand,
};
use blackbird_structures::recover::{ElementStressResult, LoadPathSummary, StructResults};

fn material_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../materials/al_7075_t6.json")
}

fn bar_mesh() -> StructMesh {
    StructMesh {
        nodes: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
        elements: vec![
            ElementRecord {
                id: 10,
                kind: ElementKind::Bar2,
                nodes: vec![0, 1],
                physical_tag: None,
            },
            ElementRecord {
                id: 11,
                kind: ElementKind::Bar2,
                nodes: vec![1, 2],
                physical_tag: None,
            },
        ],
        node_sets: Default::default(),
        element_sets: Default::default(),
    }
}

fn element_result(element_id: usize, von_mises_pa: f64) -> ElementStressResult {
    ElementStressResult {
        element_id,
        axial_strain: 1e-4,
        axial_stress_pa: von_mises_pa,
        von_mises_pa,
        principal_stresses_pa: [von_mises_pa, 0.0, 0.0],
        tresca_pa: von_mises_pa,
        voigt_stress_pa: [von_mises_pa, 0.0, 0.0, 0.0, 0.0, 0.0],
    }
}

fn results() -> StructResults {
    StructResults {
        max_displacement_m: 0.02,
        max_abs_axial_stress_pa: 120.0,
        max_von_mises_pa: 120.0,
        min_safety_factor_yield: Some(2.0),
        reaction_sum_n: [0.0; 3],
        applied_load_sum_n: [0.0; 3],
        reaction_moment_sum_nm: [0.0; 3],
        applied_load_moment_sum_nm: [0.0; 3],
        nodal_displacements_m: vec![[0.0, 0.0, 0.0], [0.01, 0.0, 0.0], [0.02, 0.0, 0.0]],
        element_stresses: vec![element_result(10, 120.0), element_result(11, 80.0)],
        load_path: LoadPathSummary {
            top_element_ids: vec![10, 11],
            peak_von_mises_pa: 120.0,
            summary: "synthetic unit fixture".into(),
        },
    }
}

fn extension() -> MaterialExtension {
    MaterialExtension {
        schema_version: "bb-material-ext/1".into(),
        material_name: "Ti-6Al-4V".into(),
        provenance: vec![PropertyProvenance {
            field: "elastic.e_pa".into(),
            source: "unit-test citation".into(),
            standard: Some("ASTM E8".into()),
            table: Some("table 2".into()),
            note: None,
            uncertainty: Some(0.02),
        }],
        temperature_tables: vec![TemperatureTable {
            property: "elastic.e_pa".into(),
            unit: "Pa".into(),
            points: vec![
                TemperatureValue {
                    temperature_k: 293.15,
                    value: 114e9,
                },
                TemperatureValue {
                    temperature_k: 573.15,
                    value: 100e9,
                },
            ],
        }],
        engineering_curve: Some(vec![
            EngineeringPoint {
                engineering_strain: 0.01,
                engineering_stress_pa: 900e6,
            },
            EngineeringPoint {
                engineering_strain: 0.1,
                engineering_stress_pa: 950e6,
            },
        ]),
    }
}

#[test]
fn cad_cae_linkage_walks_material_failure_postprocess_dof_and_material_v2() {
    // 1. Real material record drives the failure assessment.
    let material = MaterialRecord::load_from_file(&material_path()).expect("shipped material");
    assert_eq!(material.name, "Al 7075-T6");
    assert!(material.source.contains("MMPDS"));

    let policy = FailurePolicy {
        criterion: FailureCriterion::VonMisesYield,
        required_safety_factor: Some(1.5),
        display_bands: vec![],
    };
    let demands = vec![
        ElementStressDemand {
            element_id: 10,
            voigt_stress_pa: [100e6, 0.0, 0.0, 0.0, 0.0, 0.0],
        },
        ElementStressDemand {
            element_id: 11,
            voigt_stress_pa: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        },
    ];
    let report = assess_failure(&material, &demands, &policy).expect("assessment");
    assert_eq!(report.elements.len(), 2);
    assert_eq!(report.criterion, FailureCriterion::VonMisesYield);
    let first = &report.elements[0];
    let expected_sf = material.require_strength().unwrap().yield_pa / 100e6;
    assert!((first.safety_factor.unwrap() - expected_sf).abs() < 1e-9);
    assert_eq!(first.accepted, Some(true));
    assert!(!first.allowables.is_empty());
    assert_eq!(first.allowables[0].material, "Al 7075-T6");
    assert!(first.allowables[0].source.contains("MMPDS"));
    assert_eq!(report.all_accepted, Some(true));
    assert!(report.min_safety_factor.unwrap() >= 1.5);

    // Laminate criterion is refused by name rather than silently assessed here.
    let laminate_policy = FailurePolicy {
        criterion: FailureCriterion::CompositeLaminate,
        ..policy.clone()
    };
    assert!(matches!(
        assess_failure(&material, &demands, &laminate_policy).unwrap_err(),
        FailureError::CriterionUnavailable { .. }
    ));

    // 2. Postprocess: elemental vs nodal-averaged transparency, probes, deformation.
    let mesh = bar_mesh();
    let res = results();
    let bands = vec![StressDisplayBand {
        label: "steady".into(),
        min_pa: 0.0,
        max_pa: 1000.0,
        color_rgb: [0, 255, 0],
    }];
    let elemental = build_postprocess_view(
        &mesh,
        &res,
        DeformationScale::Real,
        AveragingPolicy::Elemental,
        bands.clone(),
    )
    .expect("elemental view");
    assert!(elemental.nodal_averaged_von_mises_pa.is_none());
    assert_eq!(elemental.element_von_mises_pa.len(), 2);
    assert!(elemental.averaging_note.to_lowercase().contains("nodal"));

    let averaged = build_postprocess_view(
        &mesh,
        &res,
        DeformationScale::Auto {
            target_fraction: 0.1,
        },
        AveragingPolicy::NodalAveraged,
        bands.clone(),
    )
    .expect("nodal view");
    let nodal = averaged
        .nodal_averaged_von_mises_pa
        .as_ref()
        .expect("nodal field present");
    assert_eq!(nodal.len(), 3);
    assert!((nodal[0].unwrap() - 120.0).abs() < 1e-9);
    assert!((nodal[1].unwrap() - 100.0).abs() < 1e-9);
    assert!((nodal[2].unwrap() - 80.0).abs() < 1e-9);
    assert!(averaged.deformation.applied_factor.is_finite());
    assert!(averaged.deformation.applied_factor > 0.0);

    let node = probe_node(&mesh, &res, &averaged, 1).expect("node probe");
    assert_eq!(node.node_id, 1);
    assert!((node.nodal_averaged_von_mises_pa.unwrap() - 100.0).abs() < 1e-9);
    let elem = probe_element(&res, 10).expect("element probe");
    assert!((elem.von_mises_pa - 120.0).abs() < 1e-9);
    assert!(matches!(
        probe_node(&mesh, &res, &averaged, 3).unwrap_err(),
        PostprocessError::NodeOutOfRange(3, 3)
    ));
    assert!(matches!(
        probe_element(&res, 99).unwrap_err(),
        PostprocessError::ElementNotFound(99, 2)
    ));

    // 3. DOF budget: exact dense figure, named refusals for memory and cap.
    let request = DofEstimateRequest {
        dof_per_node: 3,
        available_memory_bytes: 1_000_000,
        max_dof: None,
        bytes_per_entry: 8,
    };
    let estimate = estimate_structural_dofs(&mesh, 2, &request).expect("fits");
    assert_eq!(estimate.node_count, 3);
    assert_eq!(estimate.dof_total, 9);
    assert_eq!(estimate.free_dof_estimate, 7);
    assert_eq!(estimate.dense_matrix_bytes, 7 * 7 * 8);
    assert!(estimate.fits_memory);
    assert!(estimate.refusal.is_none());

    let tight = DofEstimateRequest {
        available_memory_bytes: 100,
        ..request.clone()
    };
    let err = estimate_structural_dofs(&mesh, 2, &tight).unwrap_err();
    assert!(matches!(err, DofEstimateError::Refused { .. }));
    assert!(err.to_string().contains("shortfall"));

    let capped = DofEstimateRequest {
        max_dof: Some(4),
        ..request.clone()
    };
    let err = estimate_structural_dofs(&mesh, 2, &capped).unwrap_err();
    assert!(matches!(err, DofEstimateError::Refused { .. }));
    assert!(err.to_string().contains("max_dof"));

    // 4. Material extension: round-trip, temperature interpolation inside range,
    //    extrapolation refusal, engineering -> true/plastic conversion.
    let ext = extension();
    let json = ext.to_json_pretty().expect("serialize");
    let back = MaterialExtension::from_json_str(&json).expect("parse");
    assert_eq!(back, ext);
    let mid = back
        .lookup_temperature("elastic.e_pa", 433.15)
        .expect("inside range");
    assert!((mid - 107e9).abs() < 1.0);
    let out = back.lookup_temperature("elastic.e_pa", 700.0).unwrap_err();
    assert!(matches!(out, MaterialV2Error::TemperatureOutOfRange { .. }));
    assert!(out.to_string().contains("extrapolation is refused"));

    let curve = extension().engineering_curve.unwrap();
    let converted = engineering_to_true_plastic(&curve, 110e9).expect("post-yield curve");
    assert_eq!(converted.len(), 2);
    assert!(converted[0].plastic_strain > 0.0);
    assert!((converted[0].true_strain - 1.01_f64.ln()).abs() < 1e-15);
    let elastic_only = vec![EngineeringPoint {
        engineering_strain: 1e-6,
        engineering_stress_pa: 1e6,
    }];
    assert!(matches!(
        engineering_to_true_plastic(&elastic_only, 110e9).unwrap_err(),
        MaterialV2Error::CurveConversion { index: 0, .. }
    ));
}
