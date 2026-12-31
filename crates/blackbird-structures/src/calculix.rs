// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — CalculiX (ccx) Independent External Validator Bridge.

    Oracle boundary & formulation parity:
    - Invokes CalculiX strictly as an external child process communicating via Abaqus-format
      `.inp` decks and `.dat` text outputs; zero GPL code is linked or vendored.
    - Maps `Tet4` -> `C3D4` and `Hex8` -> `C3D8` (standard Abaqus node ordering). Any load,
      element, or material property not faithfully representable fails loudly by name.
    - Note: `.dat` outputs carry ~7 significant digits; Blackbird reports `Hex8`
      element-center stress whereas `ccx` reports integration-point stresses.
*/

//! CalculiX (`ccx`) independent-comparison support: export a structural
//! scene as an Abaqus-format `.inp` deck, run the external `ccx` solver as a
//! separate process, and parse its `.dat` output.
//!
//! CalculiX is an external validator only (oracle boundary): nothing of it
//! is linked or vendored. The deck carries exactly the scene's mesh,
//! isotropic elastic material, translational boundary conditions and point
//! loads, so a comparison against Blackbird's own solve is same-mesh /
//! same-BCs / same-loads. Anything the deck cannot represent faithfully
//! (other element kinds, beam/face/aero/gravity/centrifugal loads, point
//! moments, rotational DOFs, a material without isotropic elastic data) is
//! refused by name rather than dropped silently.
//!
//! Supported elements: `Tet4` -> `C3D4`, `Hex8` -> `C3D8` (Blackbird's Hex8
//! node ordering is the standard Abaqus ordering). `C3D4` and Blackbird's
//! Tet4 are both constant-strain tetrahedra, and `C3D8` is the plain
//! full-integration trilinear brick (the incompatible-modes variant is
//! `C3D8I`), matching Blackbird's Hex8 formulation: measured displacement
//! agreement on tension and bending Hex8 cases is at the `.dat` precision
//! limit (see `tests/calculix_hex8.rs`). Stress peaks are not directly
//! comparable, though: Blackbird reports Hex8 element-centre stress while
//! ccx reports integration-point stresses, whose peak sits closer to the
//! outer fibre / fixed face and reads higher in bending.
//!
//! Output requests use `*NODE PRINT` / `*EL PRINT`, which write the `.dat`
//! file. (`*NODE FILE` / `*EL FILE` write the binary-ish `.frd` instead and
//! leave `.dat` empty; verified against CalculiX 2.24.) The `.dat` values
//! carry about 7 significant digits, which bounds how closely a comparison
//! can agree.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::time::Duration;

use blackbird_core::cancel::CancelToken;
use thiserror::Error;

use crate::assemble::ConstraintPreset;
use crate::failure::von_mises_pa;
use crate::material::MaterialRecord;
use crate::mesh::ElementKind;
use crate::recover::StructScene;

/// Environment variable naming the `ccx` executable for
/// [`discover_calculix`].
pub const BLACKBIRD_CCX_ENV: &str = "BLACKBIRD_CCX";

#[derive(Debug, Error)]
pub enum CalculixError {
    #[error("I/O error writing/reading '{path}': {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("scene mesh has no nodes")]
    EmptyMesh,
    #[error("scene mesh has no elements")]
    NoElements,
    #[error(
        "element {element_index} has kind {kind:?}; CalculiX export supports Tet4 (C3D4) and Hex8 (C3D8) only"
    )]
    UnsupportedElementKind {
        element_index: usize,
        kind: ElementKind,
    },
    #[error("element {element_index} ({kind:?}) has {got} nodes, expected {expected}")]
    BadElementNodeCount {
        element_index: usize,
        kind: ElementKind,
        got: usize,
        expected: usize,
    },
    #[error("{what} references node {node}, but the mesh has {node_count} nodes")]
    NodeOutOfRange {
        what: String,
        node: usize,
        node_count: usize,
    },
    #[error("{what} has non-finite value {value}")]
    NonFinite { what: String, value: f64 },
    #[error(
        "material '{name}' has no isotropic elastic data (elastic.e_pa/nu); CalculiX export refuses to guess"
    )]
    MissingElastic { name: String },
    #[error("material '{name}' elastic property {property} is invalid: {reason}")]
    InvalidElastic {
        name: String,
        property: &'static str,
        reason: String,
    },
    #[error(
        "scene has no boundary conditions (constraint_presets and dirichlet_bcs are both empty)"
    )]
    NoBoundaryConditions,
    #[error("scene has no non-zero point loads to apply")]
    NoLoads,
    #[error(
        "scene feature '{feature}' cannot be represented in the CalculiX deck and would be silently dropped; refusing"
    )]
    UnsupportedSceneFeature { feature: &'static str },
    #[error("conflicting boundary conditions on node {node} dof {dof}: {first} vs {second}")]
    ConflictingBoundaryCondition {
        node: usize,
        dof: usize,
        first: f64,
        second: f64,
    },
    #[error("{what} uses dof {dof}; solid CalculiX elements have translational dofs 0..=2 only")]
    UnsupportedDof { what: String, dof: usize },
    #[error("deck path '{0}' must end in .inp (ccx -i <job> reads <job>.inp)")]
    BadDeckPath(String),
    #[error("CalculiX executable '{path}' could not be run: {source}")]
    SpawnFailed {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("CalculiX exited with status {status} for job '{job}'; stdout tail: {stdout_tail}")]
    NonZeroExit {
        job: String,
        status: String,
        stdout_tail: String,
    },
    #[error(
        "CalculiX output for job '{job}' does not contain 'Job finished'; stdout tail: {stdout_tail}"
    )]
    JobNotFinished { job: String, stdout_tail: String },
    #[error("CalculiX .dat output unparseable: {0}")]
    UnparseableDat(String),
}

/// What a written deck contains, for receipts/logging.
#[derive(Debug, Clone, PartialEq)]
pub struct CalculixDeckSummary {
    pub path: PathBuf,
    pub node_count: usize,
    pub element_count: usize,
    pub boundary_condition_count: usize,
    pub load_component_count: usize,
}

/// One element integration-point stress row from the `.dat` file.
#[derive(Debug, Clone, PartialEq)]
pub struct CalculixElementStress {
    /// 0-based element index in scene order (deck element id minus one).
    pub element_index: usize,
    /// 1-based integration point as reported by CalculiX.
    pub integration_point: usize,
    /// Stress components in Blackbird order `[sxx, syy, szz, txy, tyz, tzx]`
    /// (Pa). The `.dat` order is `sxx,syy,szz,sxy,sxz,syz`; the last two
    /// shear components are swapped on parse.
    pub stress_pa: [f64; 6],
    pub von_mises_pa: f64,
}

/// Parsed CalculiX results, aligned to scene node order.
#[derive(Debug, Clone, PartialEq)]
pub struct CalculixResults {
    /// Per-node displacements (m), index-aligned with `scene.mesh.nodes`.
    pub nodal_displacements_m: Vec<[f64; 3]>,
    pub max_displacement_m: f64,
    /// Per-node nodal forces (N) from the `forces` block, if present.
    /// Includes both applied loads and reactions, so the sum over all
    /// nodes is the equilibrium residual and the sum over constrained
    /// nodes is the reaction sum.
    pub nodal_forces_n: Option<Vec<[f64; 3]>>,
    /// Sum of `nodal_forces_n` over all nodes, if forces were reported.
    pub force_sum_n: Option<[f64; 3]>,
    pub element_stresses: Vec<CalculixElementStress>,
    /// Max von Mises over all reported integration points, if any.
    pub max_von_mises_pa: Option<f64>,
}

/// Finds the `ccx` executable: `$BLACKBIRD_CCX` if set (returned as-is even
/// if it does not exist, so a wrong setting fails by name at run time
/// instead of silently falling back), else `ccx` on `PATH`.
pub fn discover_calculix() -> Option<PathBuf> {
    if let Ok(raw) = std::env::var(BLACKBIRD_CCX_ENV) {
        let trimmed = raw.trim();
        if !trimmed.is_empty() {
            return Some(PathBuf::from(trimmed));
        }
    }
    let exe = if cfg!(windows) { "ccx.exe" } else { "ccx" };
    let path_var = std::env::var_os("PATH")?;
    std::env::split_paths(&path_var)
        .map(|dir| dir.join(exe))
        .find(|candidate| candidate.is_file())
}

fn fmt_f64(value: f64) -> String {
    // 13 significant digits in Fortran-style exponent form. Full f64
    // round-trip precision (17 digits) is not usable here: CalculiX 2.24's
    // input parser rejects numeric fields longer than ~20 characters and
    // exponents without a sign (measured: "1.0000000000000000E-01" and
    // "-2.74740729959050345E0" both fail with *ERROR reading the card).
    // 13 digits is still far beyond the ~7 significant digits ccx writes
    // back in .dat, so deck formatting is never the comparison limit.
    let raw = format!("{value:.12e}");
    let (mantissa, exponent) = raw.split_once('e').expect("scientific format has e");
    let exponent: i32 = exponent.parse().expect("exponent is an integer");
    format!("{mantissa}E{exponent:+03}")
}

fn check_node(what: &str, node: usize, node_count: usize) -> Result<(), CalculixError> {
    if node >= node_count {
        return Err(CalculixError::NodeOutOfRange {
            what: what.to_string(),
            node,
            node_count,
        });
    }
    Ok(())
}

/// Renders the `.inp` deck text for `scene` with `material`'s isotropic
/// elastic properties. Deterministic: nodes/elements in scene order,
/// boundary conditions and loads sorted by (node, dof).
pub fn render_calculix_deck(
    scene: &StructScene,
    material: &MaterialRecord,
) -> Result<String, CalculixError> {
    Ok(render_deck_counted(scene, material)?.0)
}

fn render_deck_counted(
    scene: &StructScene,
    material: &MaterialRecord,
) -> Result<(String, usize, usize), CalculixError> {
    let node_count = scene.mesh.nodes.len();
    if node_count == 0 {
        return Err(CalculixError::EmptyMesh);
    }
    if scene.mesh.elements.is_empty() {
        return Err(CalculixError::NoElements);
    }
    // Refuse anything the deck would otherwise drop silently.
    if !scene.beam_loads.is_empty() {
        return Err(CalculixError::UnsupportedSceneFeature {
            feature: "beam_loads",
        });
    }
    if !scene.face_pressures.is_empty() {
        return Err(CalculixError::UnsupportedSceneFeature {
            feature: "face_pressures",
        });
    }
    if scene.aero_field.is_some() {
        return Err(CalculixError::UnsupportedSceneFeature {
            feature: "aero_field",
        });
    }
    if scene.gravity_mps2.is_some() {
        return Err(CalculixError::UnsupportedSceneFeature {
            feature: "gravity_mps2",
        });
    }
    if scene.centrifugal.is_some() {
        return Err(CalculixError::UnsupportedSceneFeature {
            feature: "centrifugal",
        });
    }

    let elastic = material
        .elastic
        .ok_or_else(|| CalculixError::MissingElastic {
            name: material.name.clone(),
        })?;
    if !elastic.e_pa.is_finite() || elastic.e_pa <= 0.0 {
        return Err(CalculixError::InvalidElastic {
            name: material.name.clone(),
            property: "elastic.e_pa",
            reason: format!("must be finite and positive, got {}", elastic.e_pa),
        });
    }
    if !elastic.nu.is_finite() || elastic.nu <= -1.0 || elastic.nu >= 0.5 {
        return Err(CalculixError::InvalidElastic {
            name: material.name.clone(),
            property: "elastic.nu",
            reason: format!("must be finite and in (-1, 0.5), got {}", elastic.nu),
        });
    }

    for (i, node) in scene.mesh.nodes.iter().enumerate() {
        for (axis, &coord) in node.iter().enumerate() {
            if !coord.is_finite() {
                return Err(CalculixError::NonFinite {
                    what: format!("node {i} coordinate {axis}"),
                    value: coord,
                });
            }
        }
    }

    // Boundary conditions: (node, dof) -> value, conflicts refused.
    let mut bcs: BTreeMap<(usize, usize), f64> = BTreeMap::new();
    let mut add_bc = |node: usize, dof: usize, value: f64, what: &str| {
        check_node(what, node, node_count)?;
        if dof > 2 {
            return Err(CalculixError::UnsupportedDof {
                what: what.to_string(),
                dof,
            });
        }
        if !value.is_finite() {
            return Err(CalculixError::NonFinite {
                what: format!("{what} node {node} dof {dof} value"),
                value,
            });
        }
        match bcs.get(&(node, dof)) {
            Some(&existing) if existing != value => {
                Err(CalculixError::ConflictingBoundaryCondition {
                    node,
                    dof,
                    first: existing,
                    second: value,
                })
            }
            _ => {
                bcs.insert((node, dof), value);
                Ok(())
            }
        }
    };
    for preset in &scene.constraint_presets {
        match preset {
            // For solid elements Fixed and Pinned both constrain the three
            // translational DOFs (assemble.rs: Fixed = all dofs of the
            // element family, Pinned = dofs 0..3; solids have only 0..3).
            ConstraintPreset::Fixed { nodes } | ConstraintPreset::Pinned { nodes } => {
                for &node in nodes {
                    for dof in 0..3 {
                        add_bc(node, dof, 0.0, "constraint preset")?;
                    }
                }
            }
            ConstraintPreset::Symmetry { nodes, axis } => {
                // Refuse an axis above 2 by name, matching assemble.rs,
                // instead of constraining a different axis than named.
                if *axis > 2 {
                    return Err(CalculixError::UnsupportedDof {
                        what: "symmetry constraint preset axis".to_string(),
                        dof: *axis,
                    });
                }
                for &node in nodes {
                    add_bc(node, *axis, 0.0, "symmetry constraint preset")?;
                }
            }
        }
    }
    for bc in &scene.dirichlet_bcs {
        add_bc(bc.node, bc.dof, bc.value, "dirichlet_bc")?;
    }
    if bcs.is_empty() {
        return Err(CalculixError::NoBoundaryConditions);
    }

    // Point loads aggregated per (node, dof); exact zeros skipped.
    let mut loads: BTreeMap<(usize, usize), f64> = BTreeMap::new();
    for load in &scene.point_loads {
        check_node("point_load", load.node, node_count)?;
        if load.moment.iter().any(|&moment| moment != 0.0) {
            return Err(CalculixError::UnsupportedSceneFeature {
                feature: "point_load moment (solid nodes have no rotational dofs)",
            });
        }
        for (dof, &force) in load.force.iter().enumerate() {
            if !force.is_finite() {
                return Err(CalculixError::NonFinite {
                    what: format!("point_load node {} force component {dof}", load.node),
                    value: force,
                });
            }
            if force != 0.0 {
                *loads.entry((load.node, dof)).or_insert(0.0) += force;
            }
        }
    }
    loads.retain(|_, &mut force| force != 0.0);
    if loads.is_empty() {
        return Err(CalculixError::NoLoads);
    }

    // Elements grouped by kind, scene order preserved within each group;
    // deck element id is scene index + 1 so .dat rows map back directly.
    let mut tet4: Vec<usize> = Vec::new();
    let mut tet10: Vec<usize> = Vec::new();
    let mut hex8: Vec<usize> = Vec::new();
    for (index, element) in scene.mesh.elements.iter().enumerate() {
        let group = match element.kind {
            ElementKind::Tet4 => &mut tet4,
            ElementKind::Tet10 => &mut tet10,
            ElementKind::Hex8 => &mut hex8,
            other => {
                return Err(CalculixError::UnsupportedElementKind {
                    element_index: index,
                    kind: other,
                })
            }
        };
        let expected = element.kind.expected_node_count();
        if element.nodes.len() != expected {
            return Err(CalculixError::BadElementNodeCount {
                element_index: index,
                kind: element.kind,
                got: element.nodes.len(),
                expected,
            });
        }
        for &node in &element.nodes {
            check_node(&format!("element {index}"), node, node_count)?;
        }
        group.push(index);
    }

    let mut deck = String::new();
    let _ = writeln!(
        deck,
        "** Blackbird CalculiX independent-comparison deck; scene '{}', material '{}'",
        scene.case_name, material.name
    );
    let _ = writeln!(deck, "*HEADING");
    let _ = writeln!(deck, "Blackbird scene {}", scene.case_name);
    let _ = writeln!(deck, "*NODE, NSET=ALLNODES");
    for (i, node) in scene.mesh.nodes.iter().enumerate() {
        let _ = writeln!(
            deck,
            "{}, {}, {}, {}",
            i + 1,
            fmt_f64(node[0]),
            fmt_f64(node[1]),
            fmt_f64(node[2])
        );
    }
    let mut elsets: Vec<&str> = Vec::new();
    for (indices, ccx_type, elset) in [
        (&tet4, "C3D4", "TETS"),
        (&tet10, "C3D10", "TET10S"),
        (&hex8, "C3D8", "HEXES"),
    ] {
        if indices.is_empty() {
            continue;
        }
        elsets.push(elset);
        let _ = writeln!(deck, "*ELEMENT, TYPE={ccx_type}, ELSET={elset}");
        for &index in indices {
            let element = &scene.mesh.elements[index];
            let ordered: Vec<usize> = if element.kind == ElementKind::Tet10 {
                // Gmsh etype=11 has mid-edges 8=(2,3) and 9=(1,3);
                // Abaqus/CalculiX C3D10 expects 8=(1,3) and 9=(2,3).
                let n = &element.nodes;
                vec![n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7], n[9], n[8]]
            } else {
                element.nodes.clone()
            };
            let nodes: Vec<String> = ordered.iter().map(|n| (n + 1).to_string()).collect();
            let _ = writeln!(deck, "{}, {}", index + 1, nodes.join(", "));
        }
    }
    let _ = writeln!(deck, "*MATERIAL, NAME=BLACKBIRD_MAT");
    let _ = writeln!(deck, "*ELASTIC");
    let _ = writeln!(deck, "{}, {}", fmt_f64(elastic.e_pa), fmt_f64(elastic.nu));
    for elset in &elsets {
        let _ = writeln!(
            deck,
            "*SOLID SECTION, ELSET={elset}, MATERIAL=BLACKBIRD_MAT"
        );
    }
    let _ = writeln!(deck, "*BOUNDARY");
    for ((node, dof), value) in &bcs {
        // CalculiX dofs are 1-based: 1=ux, 2=uy, 3=uz.
        let _ = writeln!(
            deck,
            "{}, {}, {}, {}",
            node + 1,
            dof + 1,
            dof + 1,
            fmt_f64(*value)
        );
    }
    let _ = writeln!(deck, "*STEP");
    let _ = writeln!(deck, "*STATIC");
    let _ = writeln!(deck, "*CLOAD");
    for ((node, dof), force) in &loads {
        let _ = writeln!(deck, "{}, {}, {}", node + 1, dof + 1, fmt_f64(*force));
    }
    let _ = writeln!(deck, "*NODE PRINT, NSET=ALLNODES");
    let _ = writeln!(deck, "U, RF");
    for elset in &elsets {
        let _ = writeln!(deck, "*EL PRINT, ELSET={elset}");
        let _ = writeln!(deck, "S");
    }
    let _ = writeln!(deck, "*END STEP");
    Ok((deck, bcs.len(), loads.len()))
}

/// Writes [`render_calculix_deck`] output to `path` (must end in `.inp`).
pub fn write_calculix_deck(
    scene: &StructScene,
    material: &MaterialRecord,
    path: &Path,
) -> Result<CalculixDeckSummary, CalculixError> {
    if path.extension().and_then(|e| e.to_str()) != Some("inp") {
        return Err(CalculixError::BadDeckPath(path.display().to_string()));
    }
    let (deck, boundary_condition_count, load_component_count) =
        render_deck_counted(scene, material)?;
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|source| CalculixError::Io {
                path: parent.display().to_string(),
                source,
            })?;
        }
    }
    std::fs::write(path, &deck).map_err(|source| CalculixError::Io {
        path: path.display().to_string(),
        source,
    })?;
    Ok(CalculixDeckSummary {
        path: path.to_path_buf(),
        node_count: scene.mesh.nodes.len(),
        element_count: scene.mesh.elements.len(),
        boundary_condition_count,
        load_component_count,
    })
}

/// Default wall-clock timeout for an external CalculiX run.
pub const DEFAULT_CALCULIX_TIMEOUT: Duration = Duration::from_secs(300);

/// Runs `ccx -i <job>` for the deck at `deck_path` (job = file stem, working
/// directory = deck's directory) using the default timeout and no cancel token.
pub fn run_calculix(
    ccx_path: &Path,
    deck_path: &Path,
    expected_nodes: usize,
) -> Result<CalculixResults, CalculixError> {
    let cancel = CancelToken::never();
    run_calculix_managed(
        ccx_path,
        deck_path,
        expected_nodes,
        DEFAULT_CALCULIX_TIMEOUT,
        &cancel,
    )
}

/// Runs `ccx -i <job>` through [`blackbird_core::job_runner::run_subprocess_managed`]
/// so cancellation, wall-clock timeouts, and process-tree termination share one
/// implementation with Gmsh and cargo builds.
pub fn run_calculix_managed(
    ccx_path: &Path,
    deck_path: &Path,
    expected_nodes: usize,
    timeout: Duration,
    cancel: &CancelToken,
) -> Result<CalculixResults, CalculixError> {
    if deck_path.extension().and_then(|e| e.to_str()) != Some("inp") {
        return Err(CalculixError::BadDeckPath(deck_path.display().to_string()));
    }
    let job = deck_path
        .file_stem()
        .and_then(|s| s.to_str())
        .ok_or_else(|| CalculixError::BadDeckPath(deck_path.display().to_string()))?
        .to_string();
    let work_dir = deck_path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .map(Path::to_path_buf)
        .unwrap_or_else(|| PathBuf::from("."));
    let args = vec!["-i".to_string(), job.clone()];
    let outcome = blackbird_core::job_runner::run_subprocess_managed(
        &format!("calculix-{job}"),
        ccx_path,
        &args,
        &work_dir,
        cancel,
        Some(timeout),
    )
    .map_err(|err| CalculixError::SpawnFailed {
        path: ccx_path.display().to_string(),
        source: std::io::Error::other(err.to_string()),
    })?;
    let stdout = String::from_utf8_lossy(&outcome.stdout).into_owned();
    let tail: String = stdout
        .lines()
        .rev()
        .take(8)
        .collect::<Vec<_>>()
        .into_iter()
        .rev()
        .collect::<Vec<_>>()
        .join(" | ");
    if outcome.exit_code != Some(0) {
        return Err(CalculixError::NonZeroExit {
            job,
            status: format!("exit code {:?}", outcome.exit_code),
            stdout_tail: tail,
        });
    }
    if !stdout.contains("Job finished") {
        return Err(CalculixError::JobNotFinished {
            job,
            stdout_tail: tail,
        });
    }
    let dat_path = work_dir.join(format!("{job}.dat"));
    let dat = std::fs::read_to_string(&dat_path).map_err(|source| CalculixError::Io {
        path: dat_path.display().to_string(),
        source,
    })?;
    parse_calculix_dat(&dat, expected_nodes)
}

#[derive(Clone, Copy, PartialEq)]
enum DatBlock {
    None,
    Displacements,
    Forces,
    Stresses,
}

fn parse_dat_f64(token: &str, line: &str) -> Result<f64, CalculixError> {
    let value: f64 = token.parse().map_err(|_| {
        CalculixError::UnparseableDat(format!("bad number '{token}' in line '{line}'"))
    })?;
    if !value.is_finite() {
        return Err(CalculixError::UnparseableDat(format!(
            "non-finite number '{token}' in line '{line}'"
        )));
    }
    Ok(value)
}

/// Parses CalculiX `.dat` text (the `*NODE PRINT` / `*EL PRINT` format:
/// `displacements (vx,vy,vz) ...`, `forces (fx,fy,fz) ...`,
/// `stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) ...` blocks).
/// Displacement rows must cover every one of `expected_nodes` nodes exactly
/// once; anything else is refused by name.
pub fn parse_calculix_dat(
    dat: &str,
    expected_nodes: usize,
) -> Result<CalculixResults, CalculixError> {
    let mut displacements: Vec<Option<[f64; 3]>> = vec![None; expected_nodes];
    let mut forces: Vec<Option<[f64; 3]>> = vec![None; expected_nodes];
    let mut saw_forces = false;
    let mut element_stresses: Vec<CalculixElementStress> = Vec::new();
    let mut block = DatBlock::None;

    for raw_line in dat.lines() {
        let line = raw_line.trim();
        if line.contains("displacements (vx,vy,vz)") {
            block = DatBlock::Displacements;
            continue;
        }
        if line.contains("forces (fx,fy,fz)") {
            block = DatBlock::Forces;
            saw_forces = true;
            continue;
        }
        if line.contains("stresses (elem") {
            block = DatBlock::Stresses;
            continue;
        }
        if line.is_empty() {
            continue;
        }
        if block == DatBlock::None {
            continue;
        }
        let tokens: Vec<&str> = line.split_whitespace().collect();
        // A data row starts with an integer id; anything else ends the block
        // (e.g. the next STEP/INCREMENT banner).
        let Ok(id) = tokens[0].parse::<usize>() else {
            block = DatBlock::None;
            continue;
        };
        match block {
            DatBlock::Displacements | DatBlock::Forces => {
                if tokens.len() != 4 {
                    return Err(CalculixError::UnparseableDat(format!(
                        "expected 'node vx vy vz' row, got '{line}'"
                    )));
                }
                if id == 0 || id > expected_nodes {
                    return Err(CalculixError::UnparseableDat(format!(
                        "node id {id} outside 1..={expected_nodes} in line '{line}'"
                    )));
                }
                let row = [
                    parse_dat_f64(tokens[1], line)?,
                    parse_dat_f64(tokens[2], line)?,
                    parse_dat_f64(tokens[3], line)?,
                ];
                let slot = if block == DatBlock::Displacements {
                    &mut displacements[id - 1]
                } else {
                    &mut forces[id - 1]
                };
                if slot.is_some() {
                    return Err(CalculixError::UnparseableDat(format!(
                        "duplicate row for node {id}"
                    )));
                }
                *slot = Some(row);
            }
            DatBlock::Stresses => {
                if tokens.len() != 8 {
                    return Err(CalculixError::UnparseableDat(format!(
                        "expected 'elem integ.pnt. sxx syy szz sxy sxz syz' row, got '{line}'"
                    )));
                }
                if id == 0 {
                    return Err(CalculixError::UnparseableDat(format!(
                        "element id 0 in line '{line}'"
                    )));
                }
                let integration_point: usize = tokens[1].parse().map_err(|_| {
                    CalculixError::UnparseableDat(format!(
                        "bad integration point '{}' in line '{line}'",
                        tokens[1]
                    ))
                })?;
                let mut s = [0.0_f64; 6];
                for (i, token) in tokens[2..8].iter().enumerate() {
                    s[i] = parse_dat_f64(token, line)?;
                }
                // .dat order sxx,syy,szz,sxy,sxz,syz -> Blackbird
                // [sxx,syy,szz,txy,tyz,tzx].
                let stress_pa = [s[0], s[1], s[2], s[3], s[5], s[4]];
                element_stresses.push(CalculixElementStress {
                    element_index: id - 1,
                    integration_point,
                    stress_pa,
                    von_mises_pa: von_mises_pa(stress_pa),
                });
            }
            DatBlock::None => unreachable!(),
        }
    }

    let mut nodal_displacements_m = Vec::with_capacity(expected_nodes);
    let mut max_displacement_m = 0.0_f64;
    for (i, slot) in displacements.into_iter().enumerate() {
        let u = slot.ok_or_else(|| {
            CalculixError::UnparseableDat(format!(
                "no displacement row for node {} of {expected_nodes}",
                i + 1
            ))
        })?;
        let mag = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
        max_displacement_m = max_displacement_m.max(mag);
        nodal_displacements_m.push(u);
    }

    let (nodal_forces_n, force_sum_n) = if saw_forces {
        let mut rows = Vec::with_capacity(expected_nodes);
        let mut sum = [0.0_f64; 3];
        for (i, slot) in forces.into_iter().enumerate() {
            let f = slot.ok_or_else(|| {
                CalculixError::UnparseableDat(format!(
                    "forces block present but no row for node {} of {expected_nodes}",
                    i + 1
                ))
            })?;
            for axis in 0..3 {
                sum[axis] += f[axis];
            }
            rows.push(f);
        }
        (Some(rows), Some(sum))
    } else {
        (None, None)
    };

    let max_von_mises_pa = element_stresses
        .iter()
        .map(|s| s.von_mises_pa)
        .fold(None::<f64>, |acc, vm| Some(acc.map_or(vm, |a| a.max(vm))));

    Ok(CalculixResults {
        nodal_displacements_m,
        max_displacement_m,
        nodal_forces_n,
        force_sum_n,
        element_stresses,
        max_von_mises_pa,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assemble::{DirichletBc, PointLoad, SectionConfig};
    use crate::material::IsotropicElastic;
    use crate::mesh::{ElementRecord, StructMesh};
    use crate::recover::StructAnalysisKind;

    fn material() -> MaterialRecord {
        MaterialRecord {
            schema_version: "0.1.0".into(),
            name: "Test Al".into(),
            category: "metal".into(),
            source: "unit test".into(),
            rho_kg_m3: 2810.0,
            elastic: Some(IsotropicElastic {
                e_pa: 71.7e9,
                nu: 0.33,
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

    fn tet_scene() -> StructScene {
        StructScene {
            schema_version: "0.1.0".into(),
            case_name: "tet".into(),
            seed: 0,
            analysis: StructAnalysisKind::LinearStatic,
            material: "Test Al".into(),
            bar_area_m2: 1.0e-4,
            sections: SectionConfig::default(),
            mesh: StructMesh {
                nodes: vec![
                    [0.0, 0.0, 0.0],
                    [0.1, 0.0, 0.0],
                    [0.0, 0.1, 0.0],
                    [0.0, 0.0, 0.1],
                ],
                elements: vec![ElementRecord {
                    id: 0,
                    kind: ElementKind::Tet4,
                    nodes: vec![0, 1, 2, 3],
                    physical_tag: None,
                }],
                node_sets: Default::default(),
                element_sets: Default::default(),
            },
            dirichlet_bcs: Vec::new(),
            constraint_presets: vec![ConstraintPreset::Fixed {
                nodes: vec![0, 1, 2],
            }],
            point_loads: vec![PointLoad {
                node: 3,
                force: [0.0, -120.0, 0.0],
                moment: [0.0, 0.0, 0.0],
            }],
            beam_loads: Vec::new(),
            face_pressures: Vec::new(),
            aero_field: None,
            gravity_mps2: None,
            centrifugal: None,
        }
    }

    #[test]
    fn deck_contains_expected_sections_and_counts() {
        let deck = render_calculix_deck(&tet_scene(), &material()).unwrap();
        for needle in [
            "*NODE, NSET=ALLNODES",
            "*ELEMENT, TYPE=C3D4, ELSET=TETS",
            "1, 1, 2, 3, 4",
            "*MATERIAL, NAME=BLACKBIRD_MAT",
            "*ELASTIC",
            "*SOLID SECTION, ELSET=TETS, MATERIAL=BLACKBIRD_MAT",
            "*BOUNDARY",
            "*STEP",
            "*STATIC",
            "*CLOAD",
            "4, 2, -1.200000000000E+02",
            "*NODE PRINT, NSET=ALLNODES",
            "U, RF",
            "*EL PRINT, ELSET=TETS",
            "*END STEP",
        ] {
            assert!(deck.contains(needle), "deck missing '{needle}':\n{deck}");
        }
        // 4 node rows, 9 boundary rows (3 fixed nodes x 3 dofs), 1 load row.
        let boundary = deck
            .split("*BOUNDARY\n")
            .nth(1)
            .unwrap()
            .split("*STEP")
            .next()
            .unwrap();
        assert_eq!(boundary.lines().count(), 9);
        assert!(deck.contains("7.170000000000E+10, 3.300000000000E-01"));
    }

    #[test]
    fn deck_refuses_unsupported_element_kind_by_name() {
        let mut scene = tet_scene();
        scene.mesh.elements[0].kind = ElementKind::Tri3;
        scene.mesh.elements[0].nodes = vec![0, 1, 2];
        let err = render_calculix_deck(&scene, &material()).unwrap_err();
        assert!(
            matches!(
                err,
                CalculixError::UnsupportedElementKind {
                    kind: ElementKind::Tri3,
                    ..
                }
            ),
            "{err}"
        );
    }

    #[test]
    fn deck_refuses_non_finite_and_missing_bcs_and_missing_elastic() {
        let mut scene = tet_scene();
        scene.mesh.nodes[1][0] = f64::NAN;
        let err = render_calculix_deck(&scene, &material()).unwrap_err();
        assert!(matches!(err, CalculixError::NonFinite { .. }), "{err}");

        let mut scene = tet_scene();
        scene.constraint_presets.clear();
        let err = render_calculix_deck(&scene, &material()).unwrap_err();
        assert!(matches!(err, CalculixError::NoBoundaryConditions), "{err}");

        let mut mat = material();
        mat.elastic = None;
        let err = render_calculix_deck(&tet_scene(), &mat).unwrap_err();
        assert!(matches!(err, CalculixError::MissingElastic { .. }), "{err}");

        let mut scene = tet_scene();
        scene.gravity_mps2 = Some([0.0, -9.81, 0.0]);
        let err = render_calculix_deck(&scene, &material()).unwrap_err();
        assert!(
            matches!(
                err,
                CalculixError::UnsupportedSceneFeature {
                    feature: "gravity_mps2"
                }
            ),
            "{err}"
        );

        let mut scene = tet_scene();
        scene.dirichlet_bcs.push(DirichletBc {
            node: 3,
            dof: 4,
            value: 0.0,
        });
        let err = render_calculix_deck(&scene, &material()).unwrap_err();
        assert!(matches!(err, CalculixError::UnsupportedDof { .. }), "{err}");
    }

    /// Parser test on a format-faithful sample transcribed from real
    /// CalculiX 2.24 `.dat` output (single C3D4, -120 N at node 4). This
    /// tests the parser only; it is not a ccx run.
    #[test]
    fn dat_parser_reads_displacements_forces_and_stresses() {
        let dat = "\n                        S T E P       1\n\n\n                                INCREMENT     1\n\n\n displacements (vx,vy,vz) for set ALLNODES and time  0.1000000E+01\n\n         1  0.000000E+00  0.000000E+00  0.000000E+00\n         2  0.000000E+00  0.000000E+00  0.000000E+00\n         3  0.000000E+00  0.000000E+00  0.000000E+00\n         4  0.000000E+00 -2.671130E-07  0.000000E+00\n\n forces (fx,fy,fz) for set ALLNODES and time  0.1000000E+01\n\n         1  0.000000E+00  1.200000E+02  1.200000E+02\n         2  0.000000E+00  0.000000E+00  0.000000E+00\n         3  0.000000E+00  0.000000E+00 -1.200000E+02\n         4  0.000000E+00 -1.200000E+02  0.000000E+00\n\n stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) for set TETS and time  0.1000000E+01\n\n         1   1  0.000000E+00  0.000000E+00  0.000000E+00  0.000000E+00  0.000000E+00 -7.200000E+04\n";
        let results = parse_calculix_dat(dat, 4).unwrap();
        assert_eq!(results.nodal_displacements_m.len(), 4);
        assert!((results.max_displacement_m - 2.671130e-7).abs() < 1e-13);
        let sum = results.force_sum_n.unwrap();
        assert!(sum.iter().all(|f| f.abs() < 1e-9), "force sum {sum:?}");
        assert_eq!(results.element_stresses.len(), 1);
        let stress = &results.element_stresses[0];
        assert_eq!(stress.element_index, 0);
        // syz = -72000 in .dat order lands in Blackbird tyz slot (index 4).
        assert_eq!(stress.stress_pa[4], -72000.0);
        let expected_vm = (3.0_f64).sqrt() * 72000.0;
        assert!((stress.von_mises_pa - expected_vm).abs() < 1e-6);
        assert_eq!(results.max_von_mises_pa, Some(stress.von_mises_pa));

        // Missing a node row is refused, not defaulted to zero.
        let err = parse_calculix_dat(dat, 5).unwrap_err();
        assert!(matches!(err, CalculixError::UnparseableDat(_)), "{err}");
    }
}
