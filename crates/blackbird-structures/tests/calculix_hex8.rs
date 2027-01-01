// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Hex8 independent comparison against CalculiX (`ccx`, C3D8).
//!
//! Blackbird's own solver supports Hex8 natively (`hex8_stiffness_3d`,
//! full integration) and the CalculiX deck export maps Hex8 -> C3D8, so
//! the same structured mesh / BCs / point loads are solved by both and
//! compared, following the Tet4 pattern in `exact_workflow.rs`.
//!
//! C3D8 is the plain full-integration trilinear brick (incompatible
//! modes would be C3D8I), the same formulation as Blackbird's Hex8, so
//! displacements must agree to the ~7-significant-digit precision of
//! the ccx `.dat` file in both tension and bending; the 1% bounds below
//! are guards against a deck/scene mismatch, not fitted to the
//! measurement. Stress peaks are like-for-like: Blackbird's headline
//! Hex8 peak is the maximum over the element Gauss points, ccx reports
//! integration-point stresses, so the peaks compare directly. The
//! centre value Blackbird keeps separately is checked against each
//! element's ccx integration-point stress components averaged -- for a
//! trilinear element that average is the centre value.
//!
//! Skips with an explicit reason when no `ccx` is found
//! (`BLACKBIRD_CCX` or PATH); never substitutes a mock.

use std::path::PathBuf;

use blackbird_structures::assemble::{ConstraintPreset, PointLoad, SectionConfig};
use blackbird_structures::{
    discover_calculix, generate_hex8_box, load_material, run_calculix, run_struct_scene,
    von_mises_pa, write_calculix_deck, ElementKind, StructAnalysisKind, StructScene,
};

fn temp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "blackbird_calculix_hex8_{tag}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn materials_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../materials")
}

/// Structured Hex8 box, fixed at x=0, total tip force `force_n` split
/// equally over the x=L face nodes (identical nodal loads in both
/// solvers; traction consistency is not what is being compared).
fn hex8_scene(
    case_name: &str,
    dims_m: [f64; 3],
    divisions: [usize; 3],
    force_n: [f64; 3],
) -> StructScene {
    let mesh = generate_hex8_box(
        dims_m[0],
        dims_m[1],
        dims_m[2],
        divisions[0],
        divisions[1],
        divisions[2],
    )
    .unwrap();
    assert!(mesh.elements.iter().all(|e| e.kind == ElementKind::Hex8));
    let fixed = mesh.node_sets["x_min"].clone();
    let tip = mesh.node_sets["x_max"].clone();
    let per_node = [
        force_n[0] / tip.len() as f64,
        force_n[1] / tip.len() as f64,
        force_n[2] / tip.len() as f64,
    ];
    StructScene {
        schema_version: "0.1.0".into(),
        case_name: case_name.into(),
        seed: 0,
        analysis: StructAnalysisKind::LinearStatic,
        material: "Al 7075-T6".into(),
        bar_area_m2: 1.0e-4,
        sections: SectionConfig::default(),
        mesh,
        dirichlet_bcs: Vec::new(),
        constraint_presets: vec![ConstraintPreset::Fixed { nodes: fixed }],
        point_loads: tip
            .iter()
            .map(|&node| PointLoad {
                node,
                force: per_node,
                moment: [0.0; 3],
            })
            .collect(),
        beam_loads: Vec::new(),
        face_pressures: Vec::new(),
        aero_field: None,
        gravity_mps2: None,
        centrifugal: None,
    }
}

struct Comparison {
    blackbird_max_u_m: f64,
    ccx_max_u_m: f64,
    disp_rel: f64,
    worst_node_rel: f64,
    blackbird_max_vm_pa: f64,
    /// Max over elements of von Mises of the element's integration-point
    /// averaged ccx stress (the centre-value equivalent).
    ccx_centre_max_vm_pa: f64,
    /// Blackbird's separately reported centre-value peak.
    blackbird_centre_max_vm_pa: f64,
    centre_vm_rel: f64,
    vm_rel: f64,
    ccx_force_sum_n: [f64; 3],
    element_count: usize,
    node_count: usize,
}

fn compare(scene: &StructScene, tag: &str) -> Option<Comparison> {
    let Some(ccx) = discover_calculix() else {
        eprintln!(
            "SKIP calculix_hex8 {tag}: no CalculiX ccx found (set BLACKBIRD_CCX to the ccx executable or put ccx on PATH)"
        );
        return None;
    };
    let material_dir = materials_dir();
    let blackbird = run_struct_scene(scene, Some(&material_dir))
        .expect("Blackbird Hex8 solve")
        .results;
    assert!(blackbird.max_displacement_m > 0.0);
    assert!(blackbird.max_von_mises_pa > 0.0);

    let material = load_material(&scene.material, Some(&material_dir)).expect("load material");
    let dir = temp_dir(tag);
    let deck_path = dir.join(format!("{tag}.inp"));
    let summary = write_calculix_deck(scene, &material, &deck_path).expect("write ccx deck");
    assert_eq!(summary.node_count, scene.mesh.nodes.len());
    assert_eq!(summary.element_count, scene.mesh.elements.len());
    let ccx_results = run_calculix(&ccx, &deck_path, scene.mesh.nodes.len()).expect("run real ccx");

    let disp_rel = (ccx_results.max_displacement_m - blackbird.max_displacement_m).abs()
        / blackbird.max_displacement_m;
    let ccx_peak_vm = ccx_results
        .max_von_mises_pa
        .expect("ccx .dat must report element stresses");
    // Centre check: average each
    // element's integration-point stress components, then von Mises.
    let mut centre_vm_by_element = vec![[0.0_f64; 6]; scene.mesh.elements.len()];
    let mut ip_count = vec![0_usize; scene.mesh.elements.len()];
    for row in &ccx_results.element_stresses {
        for (slot, value) in centre_vm_by_element[row.element_index]
            .iter_mut()
            .zip(row.stress_pa.iter())
        {
            *slot += value;
        }
        ip_count[row.element_index] += 1;
    }
    assert!(
        ip_count.iter().all(|&n| n > 0),
        "every element must report integration-point stresses"
    );
    let ccx_centre_max_vm = centre_vm_by_element
        .iter()
        .zip(ip_count.iter())
        .map(|(sum, &n)| von_mises_pa(sum.map(|v| v / n as f64)))
        .fold(0.0_f64, f64::max);
    // Headline peaks: Gauss/integration-point max on both sides.
    let vm_rel = (ccx_peak_vm - blackbird.max_von_mises_pa).abs() / blackbird.max_von_mises_pa;
    let blackbird_centre_max_vm = blackbird
        .element_stresses
        .iter()
        .filter_map(|e| e.centre_von_mises_pa)
        .fold(0.0_f64, f64::max);
    let centre_vm_rel =
        (ccx_centre_max_vm - blackbird_centre_max_vm).abs() / blackbird_centre_max_vm;
    let worst_node_rel = ccx_results
        .nodal_displacements_m
        .iter()
        .zip(blackbird.nodal_displacements_m.iter())
        .map(|(a, b)| {
            ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
                / blackbird.max_displacement_m
        })
        .fold(0.0_f64, f64::max);
    eprintln!(
        "calculix hex8 {tag}: elements={} nodes={} blackbird maxU={:.6e} m gaussPeakVM={:.6e} Pa centreMaxVM={:.6e} Pa; ccx ({}) maxU={:.6e} m ipPeakVM={:.6e} Pa centreMaxVM={:.6e} Pa; rel diff disp={:.3e} peakVM={:.3e} centreVM={:.3e} worst-node={:.3e}",
        scene.mesh.elements.len(),
        scene.mesh.nodes.len(),
        blackbird.max_displacement_m,
        blackbird.max_von_mises_pa,
        blackbird_centre_max_vm,
        ccx.display(),
        ccx_results.max_displacement_m,
        ccx_peak_vm,
        ccx_centre_max_vm,
        disp_rel,
        vm_rel,
        centre_vm_rel,
        worst_node_rel,
    );
    let comparison = Comparison {
        blackbird_max_u_m: blackbird.max_displacement_m,
        ccx_max_u_m: ccx_results.max_displacement_m,
        disp_rel,
        worst_node_rel,
        blackbird_max_vm_pa: blackbird.max_von_mises_pa,
        ccx_centre_max_vm_pa: ccx_centre_max_vm,
        blackbird_centre_max_vm_pa: blackbird_centre_max_vm,
        centre_vm_rel,
        vm_rel,
        ccx_force_sum_n: ccx_results
            .force_sum_n
            .expect("ccx .dat must report nodal forces"),
        element_count: scene.mesh.elements.len(),
        node_count: scene.mesh.nodes.len(),
    };
    let _ = std::fs::remove_dir_all(&dir);
    Some(comparison)
}

/// 100x20x20 mm block, 5x2x2 Hex8, 10 kN axial tip load. The strain state
/// is uniform away from the fixed face and both element formulations
/// represent it, so the only expected differences are solver arithmetic
/// and the ~7 significant digits of the ccx .dat file.
#[test]
fn hex8_tension_block_agrees_with_calculix() {
    let scene = hex8_scene(
        "hex8-tension-block",
        [0.1, 0.02, 0.02],
        [5, 2, 2],
        [10_000.0, 0.0, 0.0],
    );
    let Some(c) = compare(&scene, "tension") else {
        return;
    };
    assert_eq!(c.element_count, 20);
    assert!(
        c.disp_rel < 0.01,
        "ccx vs Blackbird max displacement rel diff {:.3e} exceeds 1% (blackbird {:.6e} m, ccx {:.6e} m)",
        c.disp_rel,
        c.blackbird_max_u_m,
        c.ccx_max_u_m
    );
    assert!(
        c.worst_node_rel < 0.01,
        "worst per-node displacement rel diff {:.3e} exceeds 1% of peak",
        c.worst_node_rel
    );
    assert!(
        c.vm_rel < 0.02,
        "ccx integration-point peak vs Blackbird Gauss peak von Mises rel diff {:.3e} exceeds 2% (blackbird {:.6e} Pa)",
        c.vm_rel,
        c.blackbird_max_vm_pa
    );
    assert!(
        c.centre_vm_rel < 0.02,
        "ccx (IP-averaged centre) vs Blackbird centre von Mises rel diff {:.3e} exceeds 2% (blackbird {:.6e} Pa, ccx {:.6e} Pa)",
        c.centre_vm_rel,
        c.blackbird_centre_max_vm_pa,
        c.ccx_centre_max_vm_pa
    );
    assert!(
        c.ccx_force_sum_n.iter().all(|f| f.abs() < 1e-2),
        "ccx force equilibrium residual {:?} N",
        c.ccx_force_sum_n
    );
}

/// 200x20x20 mm cantilever, 20x4x2 Hex8, 100 N transverse tip load.
/// Same full-integration formulation on both sides (C3D8, not C3D8I),
/// so bending displacements must also agree tightly even though both
/// shear-lock alike on this mesh; this checks the solver, not the
/// element's bending accuracy against beam theory.
#[test]
fn hex8_cantilever_agrees_with_calculix() {
    let scene = hex8_scene(
        "hex8-cantilever",
        [0.2, 0.02, 0.02],
        [20, 4, 2],
        [0.0, -100.0, 0.0],
    );
    let Some(c) = compare(&scene, "cantilever") else {
        return;
    };
    assert_eq!(c.element_count, 160);
    assert_eq!(c.node_count, 21 * 5 * 3);
    assert!(
        c.disp_rel < 0.01,
        "ccx vs Blackbird max displacement rel diff {:.3e} exceeds 1% (blackbird {:.6e} m, ccx {:.6e} m)",
        c.disp_rel,
        c.blackbird_max_u_m,
        c.ccx_max_u_m
    );
    assert!(
        c.worst_node_rel < 0.01,
        "worst per-node displacement rel diff {:.3e} exceeds 1% of peak",
        c.worst_node_rel
    );
    assert!(
        c.vm_rel < 0.02,
        "ccx integration-point peak vs Blackbird Gauss peak von Mises rel diff {:.3e} exceeds 2% (blackbird {:.6e} Pa)",
        c.vm_rel,
        c.blackbird_max_vm_pa
    );
    assert!(
        c.centre_vm_rel < 0.02,
        "ccx (IP-averaged centre) vs Blackbird centre von Mises rel diff {:.3e} exceeds 2% (blackbird {:.6e} Pa, ccx {:.6e} Pa)",
        c.centre_vm_rel,
        c.blackbird_centre_max_vm_pa,
        c.ccx_centre_max_vm_pa
    );
    assert!(
        c.ccx_force_sum_n.iter().all(|f| f.abs() < 1e-3),
        "ccx force equilibrium residual {:?} N",
        c.ccx_force_sum_n
    );
}
