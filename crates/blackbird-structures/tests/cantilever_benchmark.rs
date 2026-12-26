// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Phase Seven: 3D Cantilever Analytical Benchmark & Equilibrium Verification.
//!
//! Uses Blackbird's real `Hex8` box generator (`generate_hex8_box`) and linear
//! static solver (`run_struct_scene`) — no mocks or external tools required.
//! Compares computed tip deflection against Euler-Bernoulli beam theory
//! (`delta = P L^3 / (3 E I)`) and checks both force and moment equilibrium.

use std::path::Path;

use blackbird_core::scene::CURRENT_SCHEMA_VERSION;
use blackbird_structures::assemble::{ConstraintPreset, PointLoad, SectionConfig};
use blackbird_structures::material::load_material;
use blackbird_structures::mesh::generate_hex8_box;
use blackbird_structures::recover::{run_struct_scene, StructAnalysisKind, StructScene};

fn solve_cantilever(nx: usize, ny: usize, nz: usize, length: f64, height: f64, width: f64, force_y: f64) -> (f64, f64, f64, f64) {
    let materials_dir = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("materials");
    let mat_name = "Al 7075-T6";
    let mat = load_material(mat_name, Some(&materials_dir)).expect("load Al 7075-T6");
    let e_pa = mat
        .elastic
        .expect("Al 7075-T6 isotropic elastic properties")
        .e_pa;

    let mesh = generate_hex8_box(length, height, width, nx, ny, nz).expect("hex8 mesh");
    let fixed_nodes: Vec<usize> = mesh
        .nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0].abs() <= 1e-12)
        .map(|(i, _)| i)
        .collect();
    let tip_nodes: Vec<usize> = mesh
        .nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - length).abs() <= 1e-12)
        .map(|(i, _)| i)
        .collect();
    assert!(!fixed_nodes.is_empty());
    assert!(!tip_nodes.is_empty());

    let per_node_fy = force_y / tip_nodes.len() as f64;
    let point_loads: Vec<PointLoad> = tip_nodes
        .iter()
        .map(|&node| PointLoad {
            node,
            force: [0.0, per_node_fy, 0.0],
            moment: [0.0; 3],
        })
        .collect();

    let scene = StructScene {
        schema_version: CURRENT_SCHEMA_VERSION.into(),
        case_name: format!("phase7-cantilever-{nx}x{ny}x{nz}"),
        seed: 0,
        analysis: StructAnalysisKind::LinearStatic,
        material: mat_name.into(),
        bar_area_m2: 1.0e-4,
        sections: SectionConfig::default(),
        mesh,
        dirichlet_bcs: Vec::new(),
        constraint_presets: vec![ConstraintPreset::Fixed { nodes: fixed_nodes }],
        point_loads,
        beam_loads: Vec::new(),
        face_pressures: Vec::new(),
        aero_field: None,
        gravity_mps2: None,
        centrifugal: None,
    };

    let out = run_struct_scene(&scene, Some(&materials_dir)).expect("cantilever linear static solve");
    let res = &out.results;

    let force_res = (0..3)
        .map(|k| res.reaction_sum_n[k] + res.applied_load_sum_n[k])
        .fold(0.0_f64, |acc, v| acc + v * v)
        .sqrt();
    let mom_res = (0..3)
        .map(|k| res.reaction_moment_sum_nm[k] + res.applied_load_moment_sum_nm[k])
        .fold(0.0_f64, |acc, v| acc + v * v)
        .sqrt();
    let i_z = width * height.powi(3) / 12.0;
    let delta_eb = force_y.abs() * length.powi(3) / (3.0 * e_pa * i_z);
    (res.max_displacement_m, delta_eb, force_res, mom_res)
}

#[test]
fn cantilever_hex8_converges_toward_beam_theory_and_satisfies_equilibrium() {
    let length = 1.0_f64;
    let height = 0.05_f64;
    let width = 0.10_f64;
    let force_y = -1000.0_f64;

    let (u_coarse, delta_eb, f_res_c, m_res_c) =
        solve_cantilever(20, 4, 2, length, height, width, force_y);
    let (u_fine, _, f_res_f, m_res_f) =
        solve_cantilever(40, 4, 2, length, height, width, force_y);

    // 1. Exact equilibrium at both refinement levels.
    for (label, f_res, m_res) in [("coarse", f_res_c, m_res_c), ("fine", f_res_f, m_res_f)] {
        assert!(
            f_res < 1e-6 * force_y.abs(),
            "{label} force residual {f_res:.3e} N exceeds 1e-6 relative tolerance"
        );
        assert!(
            m_res < 1e-5 * (force_y * length).abs(),
            "{label} moment residual {m_res:.3e} N*m exceeds 1e-5 relative tolerance"
        );
    }

    // 2. Monotonic convergence under axial refinement (full-integration Hex8
    //    exhibits known shear locking on slender beams, softening toward EB).
    assert!(
        u_fine > u_coarse && u_fine < delta_eb * 1.02,
        "expected monotonic approach toward EB ({delta_eb:.6e} m): coarse={u_coarse:.6e}, fine={u_fine:.6e}"
    );
    let err_fine = (delta_eb - u_fine).abs() / delta_eb;
    assert!(
        err_fine < 0.20,
        "fine Hex8 tip deflection {u_fine:.6e} m vs EB {delta_eb:.6e} m (err {:.2}%)",
        err_fine * 100.0
    );
}
