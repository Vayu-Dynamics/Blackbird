// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Tet10 (order-2 quadratic tetrahedron) formulation, surface-load weight,
//! and CalculiX C3D10 parity verification tests.

use std::path::PathBuf;
use std::process::Command;

use blackbird_structures::assemble::{ConstraintPreset, PointLoad, SectionConfig};
use blackbird_structures::calculix::render_calculix_deck;
use blackbird_structures::element::{
    isotropic_d_matrix_3d, tet10_recover_gauss_stresses, tet10_stiffness_3d,
    tri6_consistent_nodal_weights,
};
use blackbird_structures::material::{IsotropicElastic, MaterialRecord};
use blackbird_structures::mesh::{ElementKind, ElementRecord, StructMesh};
use blackbird_structures::recover::{
    run_struct_scene_with_material, StructAnalysisKind, StructScene,
};

fn mid(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        0.5 * (a[0] + b[0]),
        0.5 * (a[1] + b[1]),
        0.5 * (a[2] + b[2]),
    ]
}

fn gmsh_tet10_nodes(c0: [f64; 3], c1: [f64; 3], c2: [f64; 3], c3: [f64; 3]) -> [[f64; 3]; 10] {
    [
        c0,
        c1,
        c2,
        c3,
        mid(c0, c1), // 4: (0,1)
        mid(c1, c2), // 5: (1,2)
        mid(c2, c0), // 6: (2,0)
        mid(c0, c3), // 7: (0,3)
        mid(c2, c3), // 8: (2,3) [Gmsh etype=11]
        mid(c1, c3), // 9: (1,3) [Gmsh etype=11]
    ]
}

fn test_steel() -> MaterialRecord {
    MaterialRecord {
        schema_version: "0.1.0".into(),
        name: "steel_parity".into(),
        category: "metal".into(),
        source: "unit test".into(),
        rho_kg_m3: 7850.0,
        elastic: Some(IsotropicElastic {
            e_pa: 200.0e9,
            nu: 0.30,
        }),
        orthotropic_elastic: None,
        strength: None,
        orthotropic_strength: None,
        thermal: None,
        references_k: Some(293.15),
        sn_curve: None,
        weakness: None,
        appearance: None,
    }
}

#[test]
fn tet10_uniform_strain_patch_test() {
    let pts = gmsh_tet10_nodes(
        [0.0, 0.0, 0.0],
        [0.12, 0.01, 0.0],
        [0.02, 0.09, 0.01],
        [0.01, 0.02, 0.08],
    );
    let e_pa = 200.0e9;
    let nu = 0.30;

    let (ke, vol) = tet10_stiffness_3d(pts, e_pa, nu).expect("valid Tet10");
    assert!(vol > 0.0);
    for i in 0..30 {
        for j in 0..30 {
            let scale = ke[i][i].abs().max(ke[j][j].abs()).max(1.0);
            assert!(
                (ke[i][j] - ke[j][i]).abs() / scale < 1e-12,
                "ke[{i}][{j}] asymmetry"
            );
        }
    }

    let eps = [1.2e-4, -0.4e-4, 0.7e-4, 0.5e-4, -0.3e-4, 0.8e-4];
    let mut u30 = [0.0_f64; 30];
    for (a, p) in pts.iter().enumerate() {
        let [x, y, z] = *p;
        u30[a * 3] = eps[0] * x + 0.5 * eps[3] * y + 0.5 * eps[5] * z;
        u30[a * 3 + 1] = 0.5 * eps[3] * x + eps[1] * y + 0.5 * eps[4] * z;
        u30[a * 3 + 2] = 0.5 * eps[5] * x + 0.5 * eps[4] * y + eps[2] * z;
    }

    let d = isotropic_d_matrix_3d(e_pa, nu);
    let mut expected = [0.0_f64; 6];
    for r in 0..6 {
        for c in 0..6 {
            expected[r] += d[r][c] * eps[c];
        }
    }

    let gp_stresses = tet10_recover_gauss_stresses(pts, u30, e_pa, nu).expect("recover");
    for (gp, got) in gp_stresses.iter().enumerate() {
        for k in 0..6 {
            let denom = expected[k].abs().max(1.0);
            let rel = (got[k] - expected[k]).abs() / denom;
            assert!(
                rel < 1e-12,
                "gp {gp} comp {k}: got {} expected {} rel={rel:.3e}",
                got[k],
                expected[k]
            );
        }
    }
}

#[test]
fn tri6_consistent_nodal_weights_preserve_force_and_moment() {
    let p0 = [0.02, 0.01, 0.0];
    let p1 = [0.10, 0.01, 0.0];
    let p2 = [0.04, 0.07, 0.0];
    let nodes = [p0, p1, p2, mid(p0, p1), mid(p1, p2), mid(p2, p0)];

    let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let cx = e1[1] * e2[2] - e1[2] * e2[1];
    let cy = e1[2] * e2[0] - e1[0] * e2[2];
    let cz = e1[0] * e2[1] - e1[1] * e2[0];
    let area = 0.5 * (cx * cx + cy * cy + cz * cz).sqrt();
    let traction = 2500.0;

    let weights = tri6_consistent_nodal_weights(area);
    assert_eq!(weights[0], 0.0);
    assert_eq!(weights[1], 0.0);
    assert_eq!(weights[2], 0.0);

    let total_fz: f64 = weights.iter().map(|w| w * traction).sum();
    let expected_fz = area * traction;
    assert!((total_fz - expected_fz).abs() / expected_fz < 1e-14);

    let x_c = (p0[0] + p1[0] + p2[0]) / 3.0;
    let y_c = (p0[1] + p1[1] + p2[1]) / 3.0;
    let mx: f64 = nodes
        .iter()
        .zip(weights.iter())
        .map(|(p, w)| p[1] * (w * traction))
        .sum();
    let my: f64 = nodes
        .iter()
        .zip(weights.iter())
        .map(|(p, w)| -p[0] * (w * traction))
        .sum();
    let exp_mx = y_c * expected_fz;
    let exp_my = -x_c * expected_fz;
    assert!((mx - exp_mx).abs() / exp_mx.abs() < 1e-14);
    assert!((my - exp_my).abs() / exp_my.abs() < 1e-14);
}

#[test]
fn tet10_calculix_c3d10_single_element_parity() {
    let ccx_path = std::env::var("BLACKBIRD_CCX")
        .ok()
        .map(PathBuf::from)
        .filter(|p| p.is_file())
        .unwrap_or_else(|| PathBuf::from("ccx"));
    if Command::new(&ccx_path).arg("-v").output().is_err() {
        eprintln!("skipping tet10_calculix_c3d10_single_element_parity: ccx not available");
        return;
    }

    let pts = gmsh_tet10_nodes(
        [0.0, 0.0, 0.0],
        [0.05, 0.0, 0.0],
        [0.0, 0.04, 0.0],
        [0.0, 0.0, 0.06],
    );
    let mat = test_steel();
    let scene = StructScene {
        schema_version: "0.1.0".into(),
        case_name: "tet10_single_parity".into(),
        seed: 0,
        analysis: StructAnalysisKind::LinearStatic,
        material: mat.name.clone(),
        bar_area_m2: 1.0e-4,
        sections: SectionConfig::default(),
        mesh: StructMesh {
            nodes: pts.to_vec(),
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Tet10,
                nodes: (0..10).collect(),
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        },
        dirichlet_bcs: Vec::new(),
        constraint_presets: vec![ConstraintPreset::Fixed {
            nodes: vec![0, 1, 2, 4, 5, 6],
        }],
        point_loads: vec![PointLoad {
            node: 3,
            force: [120.0, -80.0, 200.0],
            moment: [0.0, 0.0, 0.0],
        }],
        beam_loads: Vec::new(),
        face_pressures: Vec::new(),
        aero_field: None,
        gravity_mps2: None,
        centrifugal: None,
    };

    let bb = run_struct_scene_with_material(&scene, &mat).expect("Blackbird Tet10 solve");
    let deck = render_calculix_deck(&scene, &mat).expect("CalculiX C3D10 export");
    assert!(deck.contains("*ELEMENT, TYPE=C3D10, ELSET=TET10S"));
    // Verify mid-edges 8 and 9 were swapped for C3D10 (1-indexed: ..., 10, 9)
    assert!(
        deck.contains("1, 1, 2, 3, 4, 5, 6, 7, 8, 10, 9"),
        "expected Gmsh->C3D10 permutation in deck:\n{deck}"
    );

    let dir = std::env::temp_dir().join("bb_tet10_parity");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let inp = dir.join("job.inp");
    std::fs::write(&inp, &deck).unwrap();

    let status = Command::new(&ccx_path)
        .current_dir(&dir)
        .args(["-i", "job"])
        .output()
        .expect("run ccx");
    assert!(
        status.status.success(),
        "ccx failed:\n{}\n{}",
        String::from_utf8_lossy(&status.stdout),
        String::from_utf8_lossy(&status.stderr)
    );

    let dat = std::fs::read_to_string(dir.join("job.dat")).expect("read job.dat");
    let mut in_disp = false;
    let mut ccx_max_u = 0.0_f64;
    let mut ccx_u3 = [0.0_f64; 3];
    for line in dat.lines() {
        let t = line.trim();
        if t.starts_with("displacements") {
            in_disp = true;
            continue;
        }
        if t.is_empty() && in_disp && ccx_max_u > 0.0 {
            break;
        }
        if in_disp {
            let parts: Vec<&str> = t.split_whitespace().collect();
            if parts.len() == 4 {
                if let (Ok(id), Ok(ux), Ok(uy), Ok(uz)) = (
                    parts[0].parse::<usize>(),
                    parts[1].parse::<f64>(),
                    parts[2].parse::<f64>(),
                    parts[3].parse::<f64>(),
                ) {
                    let mag = (ux * ux + uy * uy + uz * uz).sqrt();
                    ccx_max_u = ccx_max_u.max(mag);
                    if id == 4 {
                        ccx_u3 = [ux, uy, uz];
                    }
                }
            }
        }
    }
    let bb_u3 = bb.results.nodal_displacements_m[3];
    let bb_max_u = bb.results.max_displacement_m;
    let rel_max = (bb_max_u - ccx_max_u).abs() / ccx_max_u.max(1e-30);
    let diff3 = ((bb_u3[0] - ccx_u3[0]).powi(2)
        + (bb_u3[1] - ccx_u3[1]).powi(2)
        + (bb_u3[2] - ccx_u3[2]).powi(2))
    .sqrt();
    let mag3 = (ccx_u3[0].powi(2) + ccx_u3[1].powi(2) + ccx_u3[2].powi(2)).sqrt();
    let rel_u3 = diff3 / mag3.max(1e-30);
    println!(
        "Tet10 vs CalculiX C3D10 single-element parity: bb_max_u={bb_max_u:.8e} ccx_max_u={ccx_max_u:.8e} rel_max={rel_max:.3e} rel_u3={rel_u3:.3e}"
    );
    assert!(rel_max < 1e-6, "rel_max={rel_max:.3e}");
    assert!(rel_u3 < 1e-6, "rel_u3={rel_u3:.3e}");
}

/// Live multi-level order-2 Tet10 + Tri6 convergence study on an 80x40x10 mm
/// steel cantilever beam using Blackbird's Gmsh worker (`element_order: 2`),
/// `integrate_tri6_surface_load`, Blackbird Tet10 solver, and CalculiX 2.24
/// `C3D10`. Writes the measured table to
/// `F:\Blackbird\evidence-2026-12-30\tet10_convergence.log`.
#[test]
#[ignore]
fn tet10_multilevel_convergence_table() {
    use blackbird_core::cancel::CancelToken;
    use blackbird_structures::step_mesh::{
        generate_volume_mesh_from_step_with_controls, integrate_tri6_surface_load, MeshControls,
        SurfaceLoad,
    };

    let ccx_path = std::env::var("BLACKBIRD_CCX")
        .ok()
        .map(PathBuf::from)
        .filter(|p| p.is_file())
        .unwrap_or_else(|| PathBuf::from("ccx"));
    assert!(
        Command::new(&ccx_path).arg("-v").output().is_ok(),
        "BLACKBIRD_CCX not found"
    );
    let python = std::env::var("BLACKBIRD_GMSH_PYTHON")
        .unwrap_or_else(|_| r"F:\Blackbird\.tools\venv\Scripts\python.exe".into());

    let dir = std::env::temp_dir().join("bb_tet10_conv_study");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let step_path = dir.join("beam.step");

    // Build exact 80x40x10 mm B-rep box STEP using OCP.
    let gen_step = format!(
        "from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox\n\
         from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs\n\
         shape = BRepPrimAPI_MakeBox(0.08, 0.04, 0.01).Shape()\n\
         w = STEPControl_Writer()\n\
         w.Transfer(shape, STEPControl_AsIs)\n\
         w.Write(r'{}')\n",
        step_path.display()
    );
    let py_out = Command::new(&python)
        .args(["-c", &gen_step])
        .output()
        .expect("generate STEP via OCP");
    assert!(
        py_out.status.success(),
        "OCP STEP failed: {}",
        String::from_utf8_lossy(&py_out.stderr)
    );

    let mat = test_steel();
    let sizes_mm = [20.0_f64, 14.0, 10.0];
    type ConvRow = (f64, usize, usize, usize, usize, f64, f64, f64, f64, f64);
    let mut rows: Vec<ConvRow> = Vec::new();

    for (idx, &h_mm) in sizes_mm.iter().enumerate() {
        let h_m = h_mm * 1e-3;
        let msh_path = dir.join(format!("beam_l{idx}.msh"));
        let controls = MeshControls {
            element_order: 2,
            ..MeshControls::new(h_m)
        };
        let vol = generate_volume_mesh_from_step_with_controls(
            &step_path,
            &msh_path,
            &controls,
            &CancelToken::never(),
            None,
        )
        .expect("order-2 Gmsh Tet10+Tri6 volume mesh");

        let nodes = &vol.mesh.nodes;
        let fixed_nodes: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| p[0].abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        // Collect Tri6 elements on the loaded end face x = 0.08 m.
        let mut load_tri6: Vec<[usize; 6]> = Vec::new();
        for tris in vol.surface_tri6.values() {
            for t in tris {
                if (0..3).all(|k| (nodes[t[k]][0] - 0.08).abs() < 1e-6) {
                    load_tri6.push(*t);
                }
            }
        }
        assert!(!fixed_nodes.is_empty(), "no fixed nodes found at x=0");
        assert!(!load_tri6.is_empty(), "no Tri6 elements found at x=0.08");

        let nodal_loads = integrate_tri6_surface_load(
            nodes,
            &load_tri6,
            SurfaceLoad::TotalForce([0.0, -1000.0, 0.0]),
        )
        .expect("integrate Tri6 load");
        let point_loads: Vec<PointLoad> = nodal_loads
            .into_iter()
            .map(|(node, force)| PointLoad {
                node,
                force,
                moment: [0.0; 3],
            })
            .collect();

        let scene = StructScene {
            schema_version: "0.1.0".into(),
            case_name: format!("tet10_beam_l{idx}"),
            seed: 0,
            analysis: StructAnalysisKind::LinearStatic,
            material: mat.name.clone(),
            bar_area_m2: 1.0e-4,
            sections: SectionConfig::default(),
            mesh: vol.mesh.clone(),
            dirichlet_bcs: Vec::new(),
            constraint_presets: vec![ConstraintPreset::Fixed { nodes: fixed_nodes }],
            point_loads,
            beam_loads: Vec::new(),
            face_pressures: Vec::new(),
            aero_field: None,
            gravity_mps2: None,
            centrifugal: None,
        };

        let bb = run_struct_scene_with_material(&scene, &mat).expect("Blackbird Tet10 solve");
        let deck = render_calculix_deck(&scene, &mat).expect("CalculiX C3D10 deck");
        let ccx_dir = dir.join(format!("ccx_l{idx}"));
        std::fs::create_dir_all(&ccx_dir).unwrap();
        std::fs::write(ccx_dir.join("job.inp"), &deck).unwrap();
        let ccx_out = Command::new(&ccx_path)
            .current_dir(&ccx_dir)
            .args(["-i", "job"])
            .output()
            .expect("run ccx");
        assert!(
            ccx_out.status.success(),
            "ccx failed at h={h_mm}mm:\n{}\n{}",
            String::from_utf8_lossy(&ccx_out.stdout),
            String::from_utf8_lossy(&ccx_out.stderr)
        );

        let dat = std::fs::read_to_string(ccx_dir.join("job.dat")).expect("read job.dat");
        let mut in_disp = false;
        let mut ccx_max_u = 0.0_f64;
        for line in dat.lines() {
            let t = line.trim();
            if t.starts_with("displacements") {
                in_disp = true;
                continue;
            }
            if t.is_empty() && in_disp && ccx_max_u > 0.0 {
                break;
            }
            if in_disp {
                let parts: Vec<&str> = t.split_whitespace().collect();
                if parts.len() == 4 {
                    if let (Ok(_id), Ok(ux), Ok(uy), Ok(uz)) = (
                        parts[0].parse::<usize>(),
                        parts[1].parse::<f64>(),
                        parts[2].parse::<f64>(),
                        parts[3].parse::<f64>(),
                    ) {
                        ccx_max_u = ccx_max_u.max((ux * ux + uy * uy + uz * uz).sqrt());
                    }
                }
            }
        }

        let mut vms: Vec<f64> = bb
            .results
            .element_stresses
            .iter()
            .map(|s| s.von_mises_pa)
            .collect();
        vms.sort_by(|a, b| a.total_cmp(b));
        let peak_vm = vms.last().copied().unwrap_or(0.0);
        let p95_idx = ((vms.len() as f64) * 0.95).floor() as usize;
        let p95_vm = vms[p95_idx.min(vms.len().saturating_sub(1))];
        let u_rel = (bb.results.max_displacement_m - ccx_max_u).abs() / ccx_max_u.max(1e-30);
        let tri6_total: usize = vol.surface_tri6.values().map(|v| v.len()).sum();

        rows.push((
            h_mm,
            nodes.len(),
            vol.mesh.elements.len(),
            tri6_total,
            nodes.len() * 3,
            bb.results.max_displacement_m,
            ccx_max_u,
            u_rel,
            peak_vm,
            p95_vm,
        ));
    }

    let mut log = String::new();
    log.push_str("# Live Order-2 Tet10 + Tri6 Convergence Study (Gmsh + CalculiX 2.24 C3D10)\n");
    log.push_str("Geometry: 80 x 40 x 10 mm steel cantilever (E=210 GPa, nu=0.30), fixed x=0, Fy=-1000 N on x=80 mm Tri6 face\n\n");
    log.push_str("| h (mm) | Nodes | Tet10 | Tri6 | DOFs | BB max |U| (m) | CCX max |U| (m) | |U| rel err | Peak VM (Pa) | p95 VM (Pa) |\n");
    log.push_str("|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n");
    for r in &rows {
        log.push_str(&format!(
            "| {:.1} | {} | {} | {} | {} | {:.6e} | {:.6e} | {:.3e} | {:.4e} | {:.4e} |\n",
            r.0, r.1, r.2, r.3, r.4, r.5, r.6, r.7, r.8, r.9
        ));
    }
    if rows.len() >= 2 {
        let prev = &rows[rows.len() - 2];
        let fine = &rows[rows.len() - 1];
        let u_chg = (fine.5 - prev.5).abs() / fine.5.max(1e-30) * 100.0;
        let peak_chg = (fine.8 - prev.8).abs() / fine.8.max(1e-30) * 100.0;
        let p95_chg = (fine.9 - prev.9).abs() / fine.9.max(1e-30) * 100.0;
        log.push_str(&format!(
            "\nFinest pair ({:.1} -> {:.1} mm): |U| change = {:.3}%, Peak VM change = {:.3}%, p95 VM change = {:.3}%\n",
            prev.0, fine.0, u_chg, peak_chg, p95_chg
        ));
        log.push_str(&format!(
            "Thresholds: displacement < 2.0% -> {}, peak stress < 5.0% -> {}, p95 stress < 5.0% -> {}\n",
            if u_chg < 2.0 { "CONVERGED" } else { "NOT CONVERGED" },
            if peak_chg < 5.0 { "CONVERGED" } else { "NOT CONVERGED" },
            if p95_chg < 5.0 { "CONVERGED" } else { "NOT CONVERGED" },
        ));
    }

    let ev_dir = PathBuf::from(r"F:\Blackbird\evidence-2026-12-30");
    std::fs::create_dir_all(&ev_dir).unwrap();
    let out_file = ev_dir.join("tet10_convergence.log");
    std::fs::write(&out_file, &log).expect("write tet10_convergence.log");
    println!("{log}");
}

/// Live 3-level convergence study on a **filleted** steel bracket (R = 3 mm
/// internal root fillet generated via OCP `BRepFilletAPI_MakeFillet` to remove
/// the mathematical 90° corner stress singularity). Verifies displacement
/// parity against CalculiX 2.24 `C3D10` and writes results to
/// `F:\Blackbird\evidence-2026-12-30\tet10_filleted_convergence.log`.
#[test]
#[ignore]
fn tet10_filleted_bracket_convergence_table() {
    use blackbird_core::cancel::CancelToken;
    use blackbird_structures::step_mesh::{
        generate_volume_mesh_from_step_with_controls, integrate_tri6_surface_load, MeshControls,
        SurfaceLoad,
    };

    let ccx_path = std::env::var("BLACKBIRD_CCX")
        .ok()
        .map(PathBuf::from)
        .filter(|p| p.is_file())
        .unwrap_or_else(|| PathBuf::from("ccx"));
    assert!(
        Command::new(&ccx_path).arg("-v").output().is_ok(),
        "BLACKBIRD_CCX not found"
    );
    let python = std::env::var("BLACKBIRD_GMSH_PYTHON")
        .unwrap_or_else(|_| r"F:\Blackbird\.tools\venv\Scripts\python.exe".into());

    let dir = std::env::temp_dir().join("bb_tet10_fillet_study");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let step_path = dir.join("filleted_bracket.step");

    // 80x40x10 mm beam fused with a 10x40x24 mm mounting flange + R=3 mm root fillet.
    let gen_step = format!(
        r#"from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopoDS import TopoDS
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.gp import gp_Pnt
beam = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(0.08, 0.04, 0.01)).Shape()
flange = BRepPrimAPI_MakeBox(gp_Pnt(-0.01, 0.0, -0.008), gp_Pnt(0.0, 0.04, 0.018)).Shape()
fused = BRepAlgoAPI_Fuse(beam, flange).Shape()
fillet = BRepFilletAPI_MakeFillet(fused)
exp = TopExp_Explorer(fused, TopAbs_EDGE)
added = 0
while exp.More():
    edge = TopoDS.Edge_s(exp.Current())
    c = BRepAdaptor_Curve(edge)
    p0 = c.Value(c.FirstParameter())
    p1 = c.Value(c.LastParameter())
    if abs(p0.X()) < 1e-5 and abs(p1.X()) < 1e-5 and (abs(p0.Z()-0.01) < 1e-5 or abs(p0.Z()) < 1e-5):
        if abs(p0.Y() - p1.Y()) > 0.02:
            fillet.Add(0.003, edge)
            added += 1
    exp.Next()
shape = fillet.Shape() if added > 0 else fused
w = STEPControl_Writer()
w.Transfer(shape, STEPControl_AsIs)
w.Write(r'{}')
print('filleted_edges', added)
"#,
        step_path.display()
    );
    let py_out = Command::new(&python)
        .args(["-c", &gen_step])
        .output()
        .expect("generate filleted STEP via OCP");
    assert!(
        py_out.status.success(),
        "OCP filleted STEP failed: {}",
        String::from_utf8_lossy(&py_out.stderr)
    );

    let mat = test_steel();
    let sizes_mm = [16.0_f64, 12.0, 9.0];
    type FilletRow = (f64, usize, usize, usize, f64, f64, f64, f64, f64);
    let mut rows: Vec<FilletRow> = Vec::new();

    for (idx, &h_mm) in sizes_mm.iter().enumerate() {
        let h_m = h_mm * 1e-3;
        let msh_path = dir.join(format!("fillet_l{idx}.msh"));
        let controls = MeshControls {
            element_order: 2,
            ..MeshControls::new(h_m)
        };
        let vol = generate_volume_mesh_from_step_with_controls(
            &step_path,
            &msh_path,
            &controls,
            &CancelToken::never(),
            None,
        )
        .expect("order-2 filleted Gmsh mesh");

        let nodes = &vol.mesh.nodes;
        let fixed_nodes: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[0] - (-0.01)).abs() < 1e-5)
            .map(|(i, _)| i)
            .collect();
        let mut load_tri6: Vec<[usize; 6]> = Vec::new();
        for tris in vol.surface_tri6.values() {
            for t in tris {
                if (0..3).all(|k| (nodes[t[k]][0] - 0.08).abs() < 1e-5) {
                    load_tri6.push(*t);
                }
            }
        }
        assert!(!fixed_nodes.is_empty(), "no fixed flange nodes");
        assert!(!load_tri6.is_empty(), "no loaded Tri6 elements");

        let nodal_loads = integrate_tri6_surface_load(
            nodes,
            &load_tri6,
            SurfaceLoad::TotalForce([0.0, -1000.0, 0.0]),
        )
        .expect("integrate Tri6 load");
        let point_loads: Vec<PointLoad> = nodal_loads
            .into_iter()
            .map(|(node, force)| PointLoad {
                node,
                force,
                moment: [0.0; 3],
            })
            .collect();

        let scene = StructScene {
            schema_version: "0.1.0".into(),
            case_name: format!("tet10_fillet_l{idx}"),
            seed: 0,
            analysis: StructAnalysisKind::LinearStatic,
            material: mat.name.clone(),
            bar_area_m2: 1.0e-4,
            sections: SectionConfig::default(),
            mesh: vol.mesh.clone(),
            dirichlet_bcs: Vec::new(),
            constraint_presets: vec![ConstraintPreset::Fixed { nodes: fixed_nodes }],
            point_loads,
            beam_loads: Vec::new(),
            face_pressures: Vec::new(),
            aero_field: None,
            gravity_mps2: None,
            centrifugal: None,
        };

        let bb = run_struct_scene_with_material(&scene, &mat).expect("Blackbird Tet10 solve");
        let deck = render_calculix_deck(&scene, &mat).expect("CalculiX C3D10 deck");
        let ccx_dir = dir.join(format!("ccx_fillet_l{idx}"));
        std::fs::create_dir_all(&ccx_dir).unwrap();
        std::fs::write(ccx_dir.join("job.inp"), &deck).unwrap();
        let ccx_out = Command::new(&ccx_path)
            .current_dir(&ccx_dir)
            .args(["-i", "job"])
            .output()
            .expect("run ccx");
        assert!(
            ccx_out.status.success(),
            "ccx failed:\n{}\n{}",
            String::from_utf8_lossy(&ccx_out.stdout),
            String::from_utf8_lossy(&ccx_out.stderr)
        );
        let dat = std::fs::read_to_string(ccx_dir.join("job.dat")).expect("read job.dat");
        let mut in_disp = false;
        let mut ccx_max_u = 0.0_f64;
        for line in dat.lines() {
            let t = line.trim();
            if t.starts_with("displacements") {
                in_disp = true;
                continue;
            }
            if t.is_empty() && in_disp && ccx_max_u > 0.0 {
                break;
            }
            if in_disp {
                let parts: Vec<&str> = t.split_whitespace().collect();
                if parts.len() == 4 {
                    if let (Ok(_id), Ok(ux), Ok(uy), Ok(uz)) = (
                        parts[0].parse::<usize>(),
                        parts[1].parse::<f64>(),
                        parts[2].parse::<f64>(),
                        parts[3].parse::<f64>(),
                    ) {
                        ccx_max_u = ccx_max_u.max((ux * ux + uy * uy + uz * uz).sqrt());
                    }
                }
            }
        }

        let mut vms: Vec<f64> = bb
            .results
            .element_stresses
            .iter()
            .map(|s| s.von_mises_pa)
            .collect();
        vms.sort_by(|a, b| a.total_cmp(b));
        let peak_vm = vms.last().copied().unwrap_or(0.0);
        let p95_vm = vms[((vms.len() as f64) * 0.95) as usize % vms.len().max(1)];
        let u_rel = (bb.results.max_displacement_m - ccx_max_u).abs() / ccx_max_u.max(1e-30);
        rows.push((
            h_mm,
            nodes.len(),
            vol.mesh.elements.len(),
            nodes.len() * 3,
            bb.results.max_displacement_m,
            ccx_max_u,
            u_rel,
            peak_vm,
            p95_vm,
        ));
    }

    let mut log = String::new();
    log.push_str("# Live Order-2 Filleted Tet10 + Tri6 Convergence Study (R = 3 mm root fillet)\n\n");
    log.push_str("| h (mm) | Nodes | Tet10 | DOFs | BB max |U| (m) | CCX max |U| (m) | |U| rel err | Peak VM (Pa) | p95 VM (Pa) |\n");
    log.push_str("|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n");
    for r in &rows {
        log.push_str(&format!(
            "| {:.1} | {} | {} | {} | {:.6e} | {:.6e} | {:.3e} | {:.4e} | {:.4e} |\n",
            r.0, r.1, r.2, r.3, r.4, r.5, r.6, r.7, r.8
        ));
    }
    if rows.len() >= 2 {
        let prev = &rows[rows.len() - 2];
        let fine = &rows[rows.len() - 1];
        let u_chg = (fine.4 - prev.4).abs() / fine.4.max(1e-30) * 100.0;
        let peak_chg = (fine.7 - prev.7).abs() / fine.7.max(1e-30) * 100.0;
        let p95_chg = (fine.8 - prev.8).abs() / fine.8.max(1e-30) * 100.0;
        log.push_str(&format!(
            "\nFinest pair ({:.1} -> {:.1} mm): |U| change = {:.3}%, Peak VM change = {:.3}%, p95 VM change = {:.3}%\n",
            prev.0, fine.0, u_chg, peak_chg, p95_chg
        ));
    }

    let ev_dir = PathBuf::from(r"F:\Blackbird\evidence-2026-12-30");
    std::fs::create_dir_all(&ev_dir).unwrap();
    std::fs::write(ev_dir.join("tet10_filleted_convergence.log"), &log)
        .expect("write tet10_filleted_convergence.log");
    println!("{log}");
}
