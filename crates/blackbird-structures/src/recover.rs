// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Structures scene contract, preflight-checked run driver, stress/strain
//! recovery (von Mises, principal stresses, Tresca, FoS, load-path summary),
//! and deterministic SHA-256 receipts.

use std::collections::BTreeMap;
use std::path::Path;

use blackbird_core::scene::{sha256_hex, CURRENT_SCHEMA_VERSION};
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::assemble::{
    assemble_static_system, mesh_dof_per_node, AeroPressureField, AssembleError, CentrifugalLoad,
    ConstraintPreset, DirichletBc, DistributedBeamLoad, FacePressureLoad, PointLoad, SectionConfig,
};
use crate::element::{
    bar2_recover_axial, beam2_recover_max_stress, hex8_c3d8i_recover_gauss_stresses,
    hex8_recover_center_stress, stress_invariants, tet10_recover_center_stress,
    tet10_recover_gauss_stresses, tet4_recover_stress, tri3_shell_recover_stress, ElementError,
};
use crate::material::{load_material, MaterialError, MaterialRecord};
use crate::mesh::{ElementKind, ElementRecord, MeshError, StructMesh};
use crate::preflight::{preflight_struct_scene, preflight_struct_scene_with_material};
use crate::solve::{solve_linear_system, SolveError};

#[derive(Debug, Error)]
pub enum RecoverError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("JSON error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("unsupported scene schema_version '{0}' (max supported '{CURRENT_SCHEMA_VERSION}')")]
    UnsupportedSchemaVersion(String),
    #[error(
        "duplicate JSON key `{key}` at line {line}, column {column}: \
         serde keeps only the last occurrence, so the earlier `{key}` \
         would be silently dropped; keep exactly one `{key}` per object"
    )]
    DuplicateJsonKey {
        key: String,
        line: usize,
        column: usize,
    },
    #[error("preflight blocker {code}: {message}")]
    Preflight { code: String, message: String },
    #[error(transparent)]
    Material(#[from] MaterialError),
    #[error(transparent)]
    Mesh(#[from] MeshError),
    #[error(transparent)]
    Assemble(#[from] AssembleError),
    #[error(transparent)]
    Element(#[from] ElementError),
    #[error(transparent)]
    Solve(#[from] SolveError),
    #[error("non-finite structural result field: {0}")]
    NonFiniteResult(String),
    #[error("inconsistent structural result: {0}")]
    InconsistentResult(String),
    #[error(
        "structural result is not in equilibrium: force residual {force_residual_n:?} N, moment residual {moment_residual_nm:?} N*m"
    )]
    EquilibriumResidual {
        force_residual_n: [f64; 3],
        moment_residual_nm: [f64; 3],
    },
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum StructAnalysisKind {
    #[default]
    TrussLinearStatic,
    LinearStatic,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
// Unknown fields are refused, not dropped: a typo'd key beside the
// correct one used to parse and solve as if it had never been written.
#[serde(deny_unknown_fields)]
pub struct StructScene {
    pub schema_version: String,
    pub case_name: String,
    #[serde(default)]
    pub seed: u64,
    #[serde(default)]
    pub analysis: StructAnalysisKind,
    pub material: String,
    #[serde(default = "default_bar_area")]
    pub bar_area_m2: f64,
    #[serde(default)]
    pub sections: SectionConfig,
    pub mesh: StructMesh,
    #[serde(default)]
    pub dirichlet_bcs: Vec<DirichletBc>,
    #[serde(default)]
    pub constraint_presets: Vec<ConstraintPreset>,
    #[serde(default)]
    pub point_loads: Vec<PointLoad>,
    #[serde(default)]
    pub beam_loads: Vec<DistributedBeamLoad>,
    #[serde(default)]
    pub face_pressures: Vec<FacePressureLoad>,
    #[serde(default)]
    pub aero_field: Option<AeroPressureField>,
    #[serde(default)]
    pub gravity_mps2: Option<[f64; 3]>,
    #[serde(default)]
    pub centrifugal: Option<CentrifugalLoad>,
}

fn default_bar_area() -> f64 {
    1.0e-4
}

impl StructScene {
    pub fn from_json_str(raw: &str) -> Result<Self, RecoverError> {
        let scene: Self = serde_json::from_str(raw)?;
        // That parse already dropped any earlier duplicate key
        // silently (node_sets/element_sets are HashMaps, so a second
        // set of the same name replaced the first); refuse the raw
        // text instead of solving a scene the author did not write.
        if let Some((key, line, column)) = blackbird_ext_abi::manifest::duplicate_json_key(raw) {
            return Err(RecoverError::DuplicateJsonKey { key, line, column });
        }
        if scene.schema_version != CURRENT_SCHEMA_VERSION {
            return Err(RecoverError::UnsupportedSchemaVersion(scene.schema_version));
        }
        Ok(scene)
    }

    /// SHA-256 of the canonical serialisation: identical bytes to the
    /// plain `serde_json` serialisation except the mesh
    /// `node_sets`/`element_sets` maps are written in sorted key order.
    /// Those are `HashMap`s, whose iteration order varies per process,
    /// so hashing the plain serialisation made the same scene hash
    /// differently after a save/load round-trip and
    /// `receipt.scene_hash` unverifiable at load. Sorting only the map
    /// entries keeps every existing hash with at most one entry per map
    /// byte-identical; multi-entry scenes take the sorted-order hash
    /// (their previous value was process-dependent, not a contract).
    pub fn canonical_hash(&self) -> Result<String, RecoverError> {
        #[derive(Serialize)]
        struct CanonicalMesh<'a> {
            nodes: &'a [[f64; 3]],
            elements: &'a [ElementRecord],
            node_sets: BTreeMap<&'a str, &'a [usize]>,
            element_sets: BTreeMap<&'a str, &'a [usize]>,
        }
        #[derive(Serialize)]
        struct CanonicalScene<'a> {
            schema_version: &'a str,
            case_name: &'a str,
            seed: u64,
            analysis: StructAnalysisKind,
            material: &'a str,
            bar_area_m2: f64,
            sections: &'a SectionConfig,
            mesh: CanonicalMesh<'a>,
            dirichlet_bcs: &'a [DirichletBc],
            constraint_presets: &'a [ConstraintPreset],
            point_loads: &'a [PointLoad],
            beam_loads: &'a [DistributedBeamLoad],
            face_pressures: &'a [FacePressureLoad],
            aero_field: &'a Option<AeroPressureField>,
            gravity_mps2: Option<[f64; 3]>,
            centrifugal: &'a Option<CentrifugalLoad>,
        }
        fn sorted(
            sets: &std::collections::HashMap<String, Vec<usize>>,
        ) -> BTreeMap<&str, &[usize]> {
            sets.iter()
                .map(|(name, ids)| (name.as_str(), ids.as_slice()))
                .collect()
        }
        let canonical = CanonicalScene {
            schema_version: &self.schema_version,
            case_name: &self.case_name,
            seed: self.seed,
            analysis: self.analysis,
            material: &self.material,
            bar_area_m2: self.bar_area_m2,
            sections: &self.sections,
            mesh: CanonicalMesh {
                nodes: &self.mesh.nodes,
                elements: &self.mesh.elements,
                node_sets: sorted(&self.mesh.node_sets),
                element_sets: sorted(&self.mesh.element_sets),
            },
            dirichlet_bcs: &self.dirichlet_bcs,
            constraint_presets: &self.constraint_presets,
            point_loads: &self.point_loads,
            beam_loads: &self.beam_loads,
            face_pressures: &self.face_pressures,
            aero_field: &self.aero_field,
            gravity_mps2: self.gravity_mps2,
            centrifugal: &self.centrifugal,
        };
        let bytes = serde_json::to_vec(&canonical)?;
        Ok(sha256_hex(&bytes))
    }

    pub fn effective_sections(&self) -> SectionConfig {
        let mut s = self.sections.clone();
        if s.bar_area_m2.is_none() {
            s.bar_area_m2 = Some(self.bar_area_m2);
        }
        s
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ElementStressResult {
    pub element_id: usize,
    pub axial_strain: f64,
    pub axial_stress_pa: f64,
    /// Element peak von Mises stress. For Tet10/Hex8 this is the maximum
    /// over the element's Gauss (integration) points — the same points
    /// CalculiX reports — with `voigt_stress_pa`, principals, Tresca and
    /// axial stress all taken from that argmax point. It is still below
    /// a nodal-extrapolated surface peak in bending; it is not labelled
    /// as one. For constant-stress kinds it is that constant value.
    pub von_mises_pa: f64,
    /// Von Mises stress at the element centre, kept as a separate
    /// labelled quantity: in bending the centre sits near the neutral
    /// axis and can read an order of magnitude below `von_mises_pa`, so
    /// it must never headline a peak, FoS or convergence quantity.
    /// Equals `von_mises_pa` for constant-stress kinds. `None` in
    /// results written before this field existed (unrecorded, not zero).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub centre_von_mises_pa: Option<f64>,
    pub principal_stresses_pa: [f64; 3],
    pub tresca_pa: f64,
    pub voigt_stress_pa: [f64; 6],
}

/// Pick the Gauss point with maximum von Mises as the element's reported
/// stress tensor, returning `(voigt, von_mises, centre_von_mises)`. The
/// whole tensor comes from the argmax point so the derived invariants
/// stay mutually consistent (validation recomputes them from the Voigt
/// row). For straight-sided elements the Gauss max is never below the
/// centre value: von Mises is a convex norm of an affine stress field
/// and the Gauss points average/symmetrise to the centre.
fn gauss_peak_voigt(centre: [f64; 6], gauss: &[[f64; 6]]) -> ([f64; 6], f64, f64) {
    let centre_vm = stress_invariants(centre).0;
    let mut best = centre;
    let mut best_vm = centre_vm;
    for point in gauss {
        let vm = stress_invariants(*point).0;
        if vm > best_vm {
            best = *point;
            best_vm = vm;
        }
    }
    (best, best_vm, centre_vm)
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct LoadPathSummary {
    pub top_element_ids: Vec<usize>,
    pub peak_von_mises_pa: f64,
    pub summary: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct StructResults {
    pub max_displacement_m: f64,
    pub max_abs_axial_stress_pa: f64,
    pub max_von_mises_pa: f64,
    pub min_safety_factor_yield: Option<f64>,
    pub reaction_sum_n: [f64; 3],
    pub applied_load_sum_n: [f64; 3],
    /// Sum of reaction moments about the origin, including `r × F` from
    /// translational reactions and any rotational reaction components.
    /// `#[serde(default)]` keeps pre-M0 saved results loadable (zero until
    /// recomputed).
    #[serde(default)]
    pub reaction_moment_sum_nm: [f64; 3],
    /// Sum of applied moments about the origin, including `r × F` from
    /// translational loads and any applied point-moment components.
    #[serde(default)]
    pub applied_load_moment_sum_nm: [f64; 3],
    pub nodal_displacements_m: Vec<[f64; 3]>,
    pub element_stresses: Vec<ElementStressResult>,
    pub load_path: LoadPathSummary,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct StructReceipt {
    pub run_id: String,
    pub scene_hash: String,
    /// Material record actually solved with. The scene stores only the
    /// material name, so without this an edited material file changed
    /// the physics under an identical scene hash/run id. Additive:
    /// legacy receipts load with empty strings (unverified material).
    #[serde(default)]
    pub material_name: String,
    #[serde(default)]
    pub material_hash: String,
    /// `sha256(scene_hash || material_hash)` — the full input identity
    /// `run_id` is derived from. Empty on legacy receipts.
    #[serde(default)]
    pub input_hash: String,
    pub solver: String,
    pub solver_version: String,
    pub seed: u64,
    pub status: String,
    pub results_hash: String,
    pub max_displacement_m: f64,
    pub max_abs_axial_stress_pa: f64,
    pub max_von_mises_pa: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct StructRunOutput {
    pub receipt: StructReceipt,
    pub results: StructResults,
}

/// PLAN_55 P3 result-integrity gate for the direct scene path, mirroring
/// the CAD workflow's equilibrium check: every reported quantity must be
/// finite (NaN/Inf would serialise as JSON `null` under a "completed"
/// receipt, and `f64::max` folds NaN away in the headline maxima), and
/// reaction resultants must cancel the applied resultants within the
/// same scale-aware relative tolerance the workflow uses
/// (`workflow::EQUILIBRIUM_REL_TOL`, force scale `max(|applied|, 1 N)`,
/// moment scale `max(|applied moment|, |applied force|, 1)`).
///
/// Derived stress fields are also bound to the stored Voigt row by
/// exact recomputation (`stress_invariants(voigt)`, axial ==
/// `voigt[0]`): every producer writes them that way (thermal's
/// uniaxial row is the same identity), and serde_json round-trips
/// `f64` exactly, so a negated/zeroed von Mises, shuffled principals,
/// or altered Tresca/axial in a grafted file refuses by element and
/// field instead of displaying a false peak. Headline maxima and the
/// load-path peak must be non-negative and a present safety factor
/// positive, for the same reason.
pub fn validate_struct_results(results: &StructResults) -> Result<(), RecoverError> {
    fn finite(field: &str, value: f64) -> Result<(), RecoverError> {
        if value.is_finite() {
            Ok(())
        } else {
            Err(RecoverError::NonFiniteResult(format!("{field} = {value}")))
        }
    }
    finite("max_displacement_m", results.max_displacement_m)?;
    finite("max_abs_axial_stress_pa", results.max_abs_axial_stress_pa)?;
    finite("max_von_mises_pa", results.max_von_mises_pa)?;
    if let Some(fos) = results.min_safety_factor_yield {
        finite("min_safety_factor_yield", fos)?;
    }
    for (name, v) in [
        ("reaction_sum_n", results.reaction_sum_n),
        ("applied_load_sum_n", results.applied_load_sum_n),
        ("reaction_moment_sum_nm", results.reaction_moment_sum_nm),
        (
            "applied_load_moment_sum_nm",
            results.applied_load_moment_sum_nm,
        ),
    ] {
        for (d, x) in v.iter().enumerate() {
            finite(&format!("{name}[{d}]"), *x)?;
        }
    }
    for (i, u) in results.nodal_displacements_m.iter().enumerate() {
        for (d, x) in u.iter().enumerate() {
            finite(&format!("nodal_displacements_m[{i}][{d}]"), *x)?;
        }
    }
    for e in &results.element_stresses {
        finite(
            &format!("element {} axial_strain", e.element_id),
            e.axial_strain,
        )?;
        finite(
            &format!("element {} axial_stress_pa", e.element_id),
            e.axial_stress_pa,
        )?;
        finite(
            &format!("element {} von_mises_pa", e.element_id),
            e.von_mises_pa,
        )?;
        if let Some(centre_vm) = e.centre_von_mises_pa {
            finite(
                &format!("element {} centre_von_mises_pa", e.element_id),
                centre_vm,
            )?;
            if centre_vm < 0.0 {
                return Err(RecoverError::InconsistentResult(format!(
                    "element {} centre_von_mises_pa = {centre_vm} is negative; \
                     a von Mises stress cannot be",
                    e.element_id
                )));
            }
        }
        finite(&format!("element {} tresca_pa", e.element_id), e.tresca_pa)?;
        for (d, x) in e.principal_stresses_pa.iter().enumerate() {
            finite(
                &format!("element {} principal_stresses_pa[{d}]", e.element_id),
                *x,
            )?;
        }
        for (d, x) in e.voigt_stress_pa.iter().enumerate() {
            finite(
                &format!("element {} voigt_stress_pa[{d}]", e.element_id),
                *x,
            )?;
        }
    }
    finite(
        "load_path.peak_von_mises_pa",
        results.load_path.peak_von_mises_pa,
    )?;

    for (field, value) in [
        ("max_displacement_m", results.max_displacement_m),
        ("max_abs_axial_stress_pa", results.max_abs_axial_stress_pa),
        ("max_von_mises_pa", results.max_von_mises_pa),
        (
            "load_path.peak_von_mises_pa",
            results.load_path.peak_von_mises_pa,
        ),
    ] {
        if value < 0.0 {
            return Err(RecoverError::InconsistentResult(format!(
                "{field} = {value} is negative; a maximum cannot be"
            )));
        }
    }
    if let Some(fos) = results.min_safety_factor_yield {
        if fos <= 0.0 {
            return Err(RecoverError::InconsistentResult(format!(
                "min_safety_factor_yield = {fos} is not positive"
            )));
        }
    }
    for e in &results.element_stresses {
        let (von_mises, principal, tresca) = stress_invariants(e.voigt_stress_pa);
        for (field, stored, recomputed) in [
            ("axial_stress_pa", e.axial_stress_pa, e.voigt_stress_pa[0]),
            ("von_mises_pa", e.von_mises_pa, von_mises),
            ("tresca_pa", e.tresca_pa, tresca),
        ] {
            if stored != recomputed {
                return Err(RecoverError::InconsistentResult(format!(
                    "element {} {field} = {stored} does not equal the value \
                     recomputed from voigt_stress_pa ({recomputed})",
                    e.element_id
                )));
            }
        }
        if e.principal_stresses_pa != principal {
            return Err(RecoverError::InconsistentResult(format!(
                "element {} principal_stresses_pa = {:?} does not equal the \
                 value recomputed from voigt_stress_pa ({principal:?})",
                e.element_id, e.principal_stresses_pa
            )));
        }
    }

    let report = crate::workflow::EquilibriumReport::new(
        results.applied_load_sum_n,
        results.reaction_sum_n,
        results.applied_load_moment_sum_nm,
        results.reaction_moment_sum_nm,
    );
    if !report.passed {
        return Err(RecoverError::EquilibriumResidual {
            force_residual_n: report.force_residual_n,
            moment_residual_nm: report.moment_residual_nm,
        });
    }
    Ok(())
}

pub fn run_struct_scene(
    scene: &StructScene,
    materials_dir: Option<&Path>,
) -> Result<StructRunOutput, RecoverError> {
    // Load once. Preflight and the solve see this one record; previously
    // preflight loaded it, then the solve reloaded by name, so a file
    // edited between the two split the checked record from the solved
    // one. Error shape is preserved: an unknown/invalid material
    // surfaces as the preflight blocker (`missing_material` /
    // `invalid_material`), exactly as `struct validate` reports it.
    let mat = match load_material(&scene.material, materials_dir) {
        Ok(mat) => mat,
        Err(_) => {
            let report = preflight_struct_scene(scene, materials_dir);
            if let Some(first) = report.blockers.first() {
                return Err(RecoverError::Preflight {
                    code: first.code.clone(),
                    message: first.message.clone(),
                });
            }
            // Unreachable: a load failure always produces a blocker.
            return Err(RecoverError::Preflight {
                code: "missing_material".to_string(),
                message: format!(
                    "material '{}' could not be loaded; choose a valid material from materials/",
                    scene.material
                ),
            });
        }
    };
    // Canonicalise an alias request to the record that actually runs,
    // so the scene hash/receipt name the solved material. Exact-name
    // requests are bit-identical to before.
    if scene.material == mat.name {
        run_struct_scene_with_material(scene, &mat)
    } else {
        let mut canonical = scene.clone();
        canonical.material = mat.name.clone();
        run_struct_scene_with_material(&canonical, &mat)
    }
}

/// Solve from a caller-supplied record: the single-record path. No
/// material file is read, so the record preflight checks is the record
/// assembled, recovered and FoS'd. `scene.material` must be the
/// record's canonical name exactly (`material_name_mismatch`
/// otherwise); resolve aliases at the boundary via `load_material`.
pub fn run_struct_scene_with_material(
    scene: &StructScene,
    mat: &MaterialRecord,
) -> Result<StructRunOutput, RecoverError> {
    let report = preflight_struct_scene_with_material(scene, mat);
    if let Some(first) = report.blockers.first() {
        return Err(RecoverError::Preflight {
            code: first.code.clone(),
            message: first.message.clone(),
        });
    }

    let el = mat.require_isotropic_elastic()?;
    let sec = scene.effective_sections();
    let dof_per_node = mesh_dof_per_node(&scene.mesh);

    let sys = assemble_static_system(
        &scene.mesh,
        mat,
        &sec,
        &scene.dirichlet_bcs,
        &scene.constraint_presets,
        &scene.point_loads,
        &scene.beam_loads,
        &scene.face_pressures,
        scene.aero_field.as_ref(),
        scene.gravity_mps2,
        scene.centrifugal.as_ref(),
    )?;
    let sol = solve_linear_system(&sys)?;

    let mut nodal_displacements_m = Vec::with_capacity(scene.mesh.nodes.len());
    let mut max_displacement_m = 0.0_f64;
    for i in 0..scene.mesh.nodes.len() {
        let u = [
            sol.displacements[i * dof_per_node],
            sol.displacements[i * dof_per_node + 1],
            sol.displacements[i * dof_per_node + 2],
        ];
        let mag = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
        max_displacement_m = max_displacement_m.max(mag);
        nodal_displacements_m.push(u);
    }

    let mut element_stresses = Vec::with_capacity(scene.mesh.elements.len());
    let mut max_abs_axial_stress_pa = 0.0_f64;
    let mut max_von_mises_pa = 0.0_f64;

    for elem in &scene.mesh.elements {
        match elem.kind {
            ElementKind::Bar2 => {
                let n0 = elem.nodes[0];
                let n1 = elem.nodes[1];
                let (strain, stress) = bar2_recover_axial(
                    scene.mesh.nodes[n0],
                    scene.mesh.nodes[n1],
                    nodal_displacements_m[n0],
                    nodal_displacements_m[n1],
                    el.e_pa,
                )?;
                let voigt = [stress, 0.0, 0.0, 0.0, 0.0, 0.0];
                let (vm, prin, tresca) = stress_invariants(voigt);
                let centre_vm = vm;
                max_abs_axial_stress_pa = max_abs_axial_stress_pa.max(stress.abs());
                max_von_mises_pa = max_von_mises_pa.max(vm);
                element_stresses.push(ElementStressResult {
                    element_id: elem.id,
                    axial_strain: strain,
                    axial_stress_pa: stress,
                    von_mises_pa: vm,
                    centre_von_mises_pa: Some(centre_vm),
                    principal_stresses_pa: prin,
                    tresca_pa: tresca,
                    voigt_stress_pa: voigt,
                });
            }
            ElementKind::Beam2 => {
                let bsec = sec
                    .beam_section
                    .ok_or(AssembleError::MissingSection("beam_section"))?;
                let n0 = elem.nodes[0];
                let n1 = elem.nodes[1];
                let mut u12 = [0.0_f64; 12];
                for d in 0..6 {
                    u12[d] = sol.displacements[n0 * 6 + d];
                    u12[6 + d] = sol.displacements[n1 * 6 + d];
                }
                let sigma = beam2_recover_max_stress(
                    scene.mesh.nodes[n0],
                    scene.mesh.nodes[n1],
                    u12,
                    el.e_pa,
                    bsec,
                )?;
                let voigt = [sigma, 0.0, 0.0, 0.0, 0.0, 0.0];
                let (vm, prin, tresca) = stress_invariants(voigt);
                let centre_vm = vm;
                max_abs_axial_stress_pa = max_abs_axial_stress_pa.max(sigma.abs());
                max_von_mises_pa = max_von_mises_pa.max(vm);
                element_stresses.push(ElementStressResult {
                    element_id: elem.id,
                    axial_strain: sigma / el.e_pa,
                    axial_stress_pa: sigma,
                    von_mises_pa: vm,
                    centre_von_mises_pa: Some(centre_vm),
                    principal_stresses_pa: prin,
                    tresca_pa: tresca,
                    voigt_stress_pa: voigt,
                });
            }
            ElementKind::Tet4 => {
                let pts = [
                    scene.mesh.nodes[elem.nodes[0]],
                    scene.mesh.nodes[elem.nodes[1]],
                    scene.mesh.nodes[elem.nodes[2]],
                    scene.mesh.nodes[elem.nodes[3]],
                ];
                let mut u12 = [0.0_f64; 12];
                for (a, &nid) in elem.nodes.iter().enumerate() {
                    for d in 0..3 {
                        u12[a * 3 + d] = sol.displacements[nid * dof_per_node + d];
                    }
                }
                let voigt = tet4_recover_stress(pts, u12, el.e_pa, el.nu)?;
                let (vm, prin, tresca) = stress_invariants(voigt);
                let centre_vm = vm;
                max_abs_axial_stress_pa = max_abs_axial_stress_pa.max(voigt[0].abs());
                max_von_mises_pa = max_von_mises_pa.max(vm);
                element_stresses.push(ElementStressResult {
                    element_id: elem.id,
                    axial_strain: voigt[0] / el.e_pa,
                    axial_stress_pa: voigt[0],
                    von_mises_pa: vm,
                    centre_von_mises_pa: Some(centre_vm),
                    principal_stresses_pa: prin,
                    tresca_pa: tresca,
                    voigt_stress_pa: voigt,
                });
            }
            ElementKind::Tet10 => {
                let mut pts = [[0.0_f64; 3]; 10];
                let mut u30 = [0.0_f64; 30];
                for (a, &nid) in elem.nodes.iter().enumerate() {
                    pts[a] = scene.mesh.nodes[nid];
                    for d in 0..3 {
                        u30[a * 3 + d] = sol.displacements[nid * dof_per_node + d];
                    }
                }
                let centre = tet10_recover_center_stress(pts, u30, el.e_pa, el.nu)?;
                let gauss = tet10_recover_gauss_stresses(pts, u30, el.e_pa, el.nu)?;
                let (voigt, vm, centre_vm) = gauss_peak_voigt(centre, &gauss);
                let (_, prin, tresca) = stress_invariants(voigt);
                max_abs_axial_stress_pa = max_abs_axial_stress_pa.max(voigt[0].abs());
                max_von_mises_pa = max_von_mises_pa.max(vm);
                element_stresses.push(ElementStressResult {
                    element_id: elem.id,
                    axial_strain: voigt[0] / el.e_pa,
                    axial_stress_pa: voigt[0],
                    von_mises_pa: vm,
                    centre_von_mises_pa: Some(centre_vm),
                    principal_stresses_pa: prin,
                    tresca_pa: tresca,
                    voigt_stress_pa: voigt,
                });
            }
            ElementKind::Hex8 => {
                let mut pts = [[0.0_f64; 3]; 8];
                let mut u24 = [0.0_f64; 24];
                for (a, &nid) in elem.nodes.iter().enumerate() {
                    pts[a] = scene.mesh.nodes[nid];
                    for d in 0..3 {
                        u24[a * 3 + d] = sol.displacements[nid * dof_per_node + d];
                    }
                }
                let centre = hex8_recover_center_stress(pts, u24, el.e_pa, el.nu)?;
                let gauss = hex8_c3d8i_recover_gauss_stresses(pts, u24, el.e_pa, el.nu)?;
                let (voigt, vm, centre_vm) = gauss_peak_voigt(centre, &gauss);
                let (_, prin, tresca) = stress_invariants(voigt);
                max_abs_axial_stress_pa = max_abs_axial_stress_pa.max(voigt[0].abs());
                max_von_mises_pa = max_von_mises_pa.max(vm);
                element_stresses.push(ElementStressResult {
                    element_id: elem.id,
                    axial_strain: voigt[0] / el.e_pa,
                    axial_stress_pa: voigt[0],
                    von_mises_pa: vm,
                    centre_von_mises_pa: Some(centre_vm),
                    principal_stresses_pa: prin,
                    tresca_pa: tresca,
                    voigt_stress_pa: voigt,
                });
            }
            ElementKind::Tri3 => {
                let thickness = sec
                    .shell_thickness_m
                    .ok_or(AssembleError::MissingSection("shell_thickness_m"))?;
                let n0 = elem.nodes[0];
                let n1 = elem.nodes[1];
                let n2 = elem.nodes[2];
                let mut u18 = [0.0_f64; 18];
                for (a, nid) in [n0, n1, n2].iter().enumerate() {
                    for d in 0..6 {
                        u18[a * 6 + d] = sol.displacements[nid * dof_per_node + d];
                    }
                }
                let (voigt, eps_axial) = tri3_shell_recover_stress(
                    scene.mesh.nodes[n0],
                    scene.mesh.nodes[n1],
                    scene.mesh.nodes[n2],
                    u18,
                    el.e_pa,
                    el.nu,
                    thickness,
                )?;
                let (vm, prin, tresca) = stress_invariants(voigt);
                let centre_vm = vm;
                max_abs_axial_stress_pa = max_abs_axial_stress_pa.max(voigt[0].abs());
                max_von_mises_pa = max_von_mises_pa.max(vm);
                element_stresses.push(ElementStressResult {
                    element_id: elem.id,
                    axial_strain: eps_axial,
                    axial_stress_pa: voigt[0],
                    von_mises_pa: vm,
                    centre_von_mises_pa: Some(centre_vm),
                    principal_stresses_pa: prin,
                    tresca_pa: tresca,
                    voigt_stress_pa: voigt,
                });
            }
            ElementKind::Quad4 => {
                let thickness = sec
                    .shell_thickness_m
                    .ok_or(AssembleError::MissingSection("shell_thickness_m"))?;
                // Average plane-stress + outer-fiber bending stress over the two
                // triangles forming the MITC4 quad (consistent shell recovery).
                let n0 = elem.nodes[0];
                let n1 = elem.nodes[1];
                let n2 = elem.nodes[2];
                let n3 = elem.nodes[3];
                let mut u18_a = [0.0_f64; 18];
                let mut u18_b = [0.0_f64; 18];
                for (a, &nid) in [n0, n1, n2].iter().enumerate() {
                    for d in 0..6 {
                        u18_a[a * 6 + d] = sol.displacements[nid * dof_per_node + d];
                    }
                }
                for (a, &nid) in [n0, n2, n3].iter().enumerate() {
                    for d in 0..6 {
                        u18_b[a * 6 + d] = sol.displacements[nid * dof_per_node + d];
                    }
                }
                let (va, ea) = tri3_shell_recover_stress(
                    scene.mesh.nodes[n0],
                    scene.mesh.nodes[n1],
                    scene.mesh.nodes[n2],
                    u18_a,
                    el.e_pa,
                    el.nu,
                    thickness,
                )?;
                let (vb, eb) = tri3_shell_recover_stress(
                    scene.mesh.nodes[n0],
                    scene.mesh.nodes[n2],
                    scene.mesh.nodes[n3],
                    u18_b,
                    el.e_pa,
                    el.nu,
                    thickness,
                )?;
                let mut voigt = [0.0_f64; 6];
                for k in 0..6 {
                    voigt[k] = 0.5 * (va[k] + vb[k]);
                }
                let (vm, prin, tresca) = stress_invariants(voigt);
                max_abs_axial_stress_pa = max_abs_axial_stress_pa.max(voigt[0].abs());
                max_von_mises_pa = max_von_mises_pa.max(vm);
                element_stresses.push(ElementStressResult {
                    element_id: elem.id,
                    axial_strain: 0.5 * (ea + eb),
                    axial_stress_pa: voigt[0],
                    von_mises_pa: vm,
                    principal_stresses_pa: prin,
                    tresca_pa: tresca,
                    voigt_stress_pa: voigt,
                    centre_von_mises_pa: None,
                });
            }
            ElementKind::Tri6 => {
                let thickness = sec
                    .shell_thickness_m
                    .ok_or(AssembleError::MissingSection("shell_thickness_m"))?;
                let n0 = elem.nodes[0];
                let n1 = elem.nodes[1];
                let n2 = elem.nodes[2];
                let mut u18 = [0.0_f64; 18];
                for (a, &nid) in [n0, n1, n2].iter().enumerate() {
                    for d in 0..6 {
                        u18[a * 6 + d] = sol.displacements[nid * dof_per_node + d];
                    }
                }
                let (voigt, eps_axial) = tri3_shell_recover_stress(
                    scene.mesh.nodes[n0],
                    scene.mesh.nodes[n1],
                    scene.mesh.nodes[n2],
                    u18,
                    el.e_pa,
                    el.nu,
                    thickness,
                )?;
                let (vm, prin, tresca) = stress_invariants(voigt);
                max_abs_axial_stress_pa = max_abs_axial_stress_pa.max(voigt[0].abs());
                max_von_mises_pa = max_von_mises_pa.max(vm);
                element_stresses.push(ElementStressResult {
                    element_id: elem.id,
                    axial_strain: eps_axial,
                    axial_stress_pa: voigt[0],
                    von_mises_pa: vm,
                    principal_stresses_pa: prin,
                    tresca_pa: tresca,
                    voigt_stress_pa: voigt,
                    centre_von_mises_pa: None,
                });
            }
        }
    }

    let mut reaction_sum_n = [0.0_f64; 3];
    for i in 0..scene.mesh.nodes.len() {
        reaction_sum_n[0] += sol.reactions[i * dof_per_node];
        reaction_sum_n[1] += sol.reactions[i * dof_per_node + 1];
        reaction_sum_n[2] += sol.reactions[i * dof_per_node + 2];
    }

    let mut applied_load_sum_n = [0.0_f64; 3];
    for i in 0..scene.mesh.nodes.len() {
        applied_load_sum_n[0] += sys.f_global[i * dof_per_node];
        applied_load_sum_n[1] += sys.f_global[i * dof_per_node + 1];
        applied_load_sum_n[2] += sys.f_global[i * dof_per_node + 2];
    }

    // Moment equilibrium about the global origin. For a 6-DOF node the
    // rotational slots carry applied/reaction couples; for a 3-DOF node they
    // do not exist.
    let mut reaction_moment_sum_nm = [0.0_f64; 3];
    let mut applied_load_moment_sum_nm = [0.0_f64; 3];
    for i in 0..scene.mesh.nodes.len() {
        let p = scene.mesh.nodes[i];
        let r = [
            sol.reactions[i * dof_per_node],
            sol.reactions[i * dof_per_node + 1],
            sol.reactions[i * dof_per_node + 2],
        ];
        let f = [
            sys.f_global[i * dof_per_node],
            sys.f_global[i * dof_per_node + 1],
            sys.f_global[i * dof_per_node + 2],
        ];
        reaction_moment_sum_nm[0] += p[1] * r[2] - p[2] * r[1];
        reaction_moment_sum_nm[1] += p[2] * r[0] - p[0] * r[2];
        reaction_moment_sum_nm[2] += p[0] * r[1] - p[1] * r[0];
        applied_load_moment_sum_nm[0] += p[1] * f[2] - p[2] * f[1];
        applied_load_moment_sum_nm[1] += p[2] * f[0] - p[0] * f[2];
        applied_load_moment_sum_nm[2] += p[0] * f[1] - p[1] * f[0];
        if dof_per_node == 6 {
            for d in 0..3 {
                reaction_moment_sum_nm[d] += sol.reactions[i * dof_per_node + 3 + d];
                applied_load_moment_sum_nm[d] += sys.f_global[i * dof_per_node + 3 + d];
            }
        }
    }

    let peak_stress = max_von_mises_pa.max(max_abs_axial_stress_pa);
    // §9.2: a present strength block must be valid before its yield is
    // divided into a factor of safety (a non-positive yield used to yield
    // a negative FoS). Absent strength stays absent: FoS is None.
    let yield_pa = if mat.strength.is_some() {
        Some(mat.require_strength()?.yield_pa)
    } else {
        None
    };
    let min_safety_factor_yield = yield_pa.and_then(|yield_pa| {
        if peak_stress > 0.0 {
            Some(yield_pa / peak_stress)
        } else {
            None
        }
    });

    let mut ranked: Vec<(usize, f64)> = element_stresses
        .iter()
        .map(|e| (e.element_id, e.von_mises_pa))
        .collect();
    ranked.sort_by(|a, b| b.1.total_cmp(&a.1));
    let top_element_ids: Vec<usize> = ranked.iter().take(5).map(|x| x.0).collect();
    let load_path = LoadPathSummary {
        top_element_ids: top_element_ids.clone(),
        peak_von_mises_pa: max_von_mises_pa,
        summary: format!(
            "peak von Mises {:.3} MPa; primary load path carried by elements {:?}",
            max_von_mises_pa * 1e-6,
            top_element_ids
        ),
    };

    let results = StructResults {
        max_displacement_m,
        max_abs_axial_stress_pa,
        max_von_mises_pa,
        min_safety_factor_yield,
        reaction_sum_n,
        applied_load_sum_n,
        reaction_moment_sum_nm,
        applied_load_moment_sum_nm,
        nodal_displacements_m,
        element_stresses,
        load_path,
    };

    // No "completed" receipt for non-finite or unbalanced results.
    validate_struct_results(&results)?;

    let scene_hash = scene.canonical_hash()?;
    let material_hash = sha256_hex(&serde_json::to_vec(&mat)?);
    let input_hash = sha256_hex(format!("{scene_hash}{material_hash}").as_bytes());
    let results_hash = sha256_hex(&serde_json::to_vec(&results)?);
    let run_id = format!("struct-{}", &input_hash[..12]);
    let solver_name = match scene.analysis {
        StructAnalysisKind::TrussLinearStatic => "truss_linear_static",
        StructAnalysisKind::LinearStatic => "linear_static",
    };
    let receipt = StructReceipt {
        run_id,
        scene_hash,
        material_name: scene.material.clone(),
        material_hash,
        input_hash,
        solver: solver_name.to_string(),
        solver_version: env!("CARGO_PKG_VERSION").to_string(),
        seed: scene.seed,
        status: "completed".to_string(),
        results_hash,
        max_displacement_m,
        max_abs_axial_stress_pa,
        max_von_mises_pa,
    };

    Ok(StructRunOutput { receipt, results })
}

/// Exports structural mesh, nodal displacements, and element von Mises stress
/// to an ASCII Legacy VTK (`UNSTRUCTURED_GRID`) file for ParaView.
pub fn export_struct_vtk_legacy(mesh: &StructMesh, results: &StructResults, title: &str) -> String {
    use std::fmt::Write;
    let mut out = String::new();
    let _ = writeln!(out, "# vtk DataFile Version 3.0");
    let _ = writeln!(out, "{title}");
    let _ = writeln!(out, "ASCII");
    let _ = writeln!(out, "DATASET UNSTRUCTURED_GRID");
    let _ = writeln!(out, "POINTS {} double", mesh.nodes.len());
    for p in &mesh.nodes {
        let _ = writeln!(out, "{:.8e} {:.8e} {:.8e}", p[0], p[1], p[2]);
    }
    let total_ints: usize = mesh.elements.iter().map(|e| 1 + e.nodes.len()).sum();
    let _ = writeln!(out, "CELLS {} {}", mesh.elements.len(), total_ints);
    for e in &mesh.elements {
        let _ = write!(out, "{}", e.nodes.len());
        for &nid in &e.nodes {
            let _ = write!(out, " {nid}");
        }
        let _ = writeln!(out);
    }
    let _ = writeln!(out, "CELL_TYPES {}", mesh.elements.len());
    for e in &mesh.elements {
        let vtk_type = match e.kind {
            ElementKind::Bar2 | ElementKind::Beam2 => 3,
            ElementKind::Tri3 => 5,
            ElementKind::Tri6 => 22,
            ElementKind::Quad4 => 9,
            ElementKind::Tet4 => 10,
            ElementKind::Tet10 => 24,
            ElementKind::Hex8 => 12,
        };
        let _ = writeln!(out, "{vtk_type}");
    }
    let _ = writeln!(out, "POINT_DATA {}", mesh.nodes.len());
    let _ = writeln!(out, "VECTORS displacement_m double");
    for u in &results.nodal_displacements_m {
        let _ = writeln!(out, "{:.8e} {:.8e} {:.8e}", u[0], u[1], u[2]);
    }
    let _ = writeln!(out, "CELL_DATA {}", mesh.elements.len());
    let _ = writeln!(out, "SCALARS von_mises_pa double 1");
    let _ = writeln!(out, "LOOKUP_TABLE default");
    for es in &results.element_stresses {
        let _ = writeln!(out, "{:.8e}", es.von_mises_pa);
    }
    out
}

/// Zienkiewicz-Zhu nodal patch-recovery stress report and energy-norm error
/// indicator (Phase 2 FEA), ready to feed adaptive h-refinement sizing fields.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ZzSprReport {
    /// Smoothed von Mises stress per mesh node (Pa).
    pub nodal_von_mises_pa: Vec<f64>,
    /// Per-element energy-norm stress jump `||sigma* - sigma_h||_E` (same order as `element_stresses`).
    pub element_error_energy: Vec<f64>,
    /// Global relative error indicator `||e|| / ||sigma_h||` in `[0, ∞)`.
    pub global_error_fraction: f64,
}

/// Compute nodal averaged stress recovery (Zienkiewicz-Zhu patch smoothing) and
/// elemental energy-norm error indicators `eta_e` across `mesh`.
pub fn compute_zz_spr_report(
    mesh: &StructMesh,
    element_stresses: &[ElementStressResult],
    e_pa: f64,
) -> ZzSprReport {
    let n_nodes = mesh.nodes.len();
    let mut sum_s = vec![[0.0_f64; 6]; n_nodes];
    let mut count = vec![0usize; n_nodes];
    let elem_by_id: BTreeMap<usize, &ElementRecord> =
        mesh.elements.iter().map(|e| (e.id, e)).collect();

    for es in element_stresses {
        if let Some(el) = elem_by_id.get(&es.element_id) {
            for &nid in &el.nodes {
                if nid < n_nodes {
                    for (k, slot) in sum_s[nid].iter_mut().enumerate() {
                        *slot += es.voigt_stress_pa[k];
                    }
                    count[nid] += 1;
                }
            }
        }
    }

    let mut nodal_s = vec![[0.0_f64; 6]; n_nodes];
    let mut nodal_vm = vec![0.0_f64; n_nodes];
    for nid in 0..n_nodes {
        if count[nid] > 0 {
            let inv = 1.0 / (count[nid] as f64);
            for k in 0..6 {
                nodal_s[nid][k] = sum_s[nid][k] * inv;
            }
            nodal_vm[nid] = stress_invariants(nodal_s[nid]).0;
        }
    }

    let inv_e = if e_pa.is_finite() && e_pa > 0.0 {
        1.0 / e_pa
    } else {
        1.0
    };
    let mut elem_err = Vec::with_capacity(element_stresses.len());
    let mut total_e2 = 0.0_f64;
    let mut total_s2 = 0.0_f64;

    for es in element_stresses {
        let mut s_star = [0.0_f64; 6];
        let mut n_hit = 0usize;
        if let Some(el) = elem_by_id.get(&es.element_id) {
            for &nid in &el.nodes {
                if nid < n_nodes && count[nid] > 0 {
                    for k in 0..6 {
                        s_star[k] += nodal_s[nid][k];
                    }
                    n_hit += 1;
                }
            }
        }
        if n_hit > 0 {
            let inv = 1.0 / (n_hit as f64);
            for val in &mut s_star {
                *val *= inv;
            }
        } else {
            s_star = es.voigt_stress_pa;
        }
        let mut diff2 = 0.0_f64;
        let mut sig2 = 0.0_f64;
        for (k, &ss) in s_star.iter().enumerate() {
            let w = if k < 3 { 1.0 } else { 2.0 };
            let d = ss - es.voigt_stress_pa[k];
            diff2 += w * d * d;
            sig2 += w * es.voigt_stress_pa[k] * es.voigt_stress_pa[k];
        }
        let ee = (diff2 * inv_e).sqrt();
        elem_err.push(ee);
        total_e2 += diff2;
        total_s2 += sig2;
    }

    let global_error_fraction = if total_s2 > 0.0 {
        (total_e2 / total_s2).sqrt()
    } else {
        0.0
    };
    ZzSprReport {
        nodal_von_mises_pa: nodal_vm,
        element_error_energy: elem_err,
        global_error_fraction,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// S1 acceptance: the checked-in cantilever case against beam theory
    /// derived independently in cases/structures_cantilever/README.md
    /// (L=1 m, b=0.05 m, h=0.10 m, P=1000 N in -z, E=200 GPa):
    /// I_y = 0.05*0.10^3/12 = 4.1667e-6 m^4,
    /// delta = P L^3/(3 E I_y) = 4.0e-4 m, sigma = P L c_z/I_y = 1.2e7 Pa.
    /// Band 1%: Beam2 is Euler-Bernoulli with cubic shape functions, the
    /// exact solution for a prismatic tip-loaded beam (no shear term), so
    /// anything beyond rounding is a defect, not discretisation error.
    /// The non-square section also pins the iy/iz and cy/cz axes: a swap
    /// moves both numbers by 4x, which the square-section verify gate
    /// cannot see.
    #[test]
    fn checked_in_cantilever_case_matches_independent_beam_theory() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let raw = std::fs::read_to_string(root.join("cases/structures_cantilever/scene.json"))
            .expect("checked-in cantilever case");
        let scene = StructScene::from_json_str(&raw).unwrap();
        let out = run_struct_scene(&scene, Some(&root.join("materials"))).unwrap();

        let tip_z = out.results.nodal_displacements_m[10][2];
        let ref_delta = 4.0e-4_f64;
        let ref_sigma = 1.2e7_f64;
        assert!(
            (tip_z.abs() - ref_delta).abs() / ref_delta < 0.01,
            "tip deflection {tip_z:e} m vs beam theory -{ref_delta:e} m"
        );
        assert!(tip_z < 0.0, "tip must deflect in -z, got {tip_z:e}");
        let sigma = out.results.max_abs_axial_stress_pa;
        assert!(
            (sigma - ref_sigma).abs() / ref_sigma < 0.01,
            "peak stress {sigma:e} Pa vs beam theory {ref_sigma:e} Pa"
        );
        // Equilibrium: reactions balance the applied -1000 N in z.
        assert!((out.results.reaction_sum_n[2] - 1000.0).abs() < 1e-6);
        assert!((out.results.applied_load_sum_n[2] + 1000.0).abs() < 1e-9);

        // Moment equilibrium about the origin: the applied tip force has
        // r x F = (L, 0, 0) x (0, 0, -P) = (0, +P*L, 0). The root reactions
        // must supply the opposite moment; the rotational reaction slots
        // plus r x F sum to -P*L.
        let residual_m = [
            out.results.reaction_moment_sum_nm[0] + out.results.applied_load_moment_sum_nm[0],
            out.results.reaction_moment_sum_nm[1] + out.results.applied_load_moment_sum_nm[1],
            out.results.reaction_moment_sum_nm[2] + out.results.applied_load_moment_sum_nm[2],
        ];
        for d in 0..3 {
            assert!(
                residual_m[d].abs() < 1e-6,
                "moment residual {residual_m:?} (reaction {:?}, applied {:?})",
                out.results.reaction_moment_sum_nm,
                out.results.applied_load_moment_sum_nm
            );
        }
        assert!(
            out.results.applied_load_moment_sum_nm[1] > 0.0,
            "tip load moment about y must be positive: {:?}",
            out.results.applied_load_moment_sum_nm
        );
    }

    /// The direct scene entry point must apply the §9.5 meaningful-loading
    /// gate, not only the CAD workflow: a load moved onto the fixed root
    /// node is refused by preflight code, and cancelling tip loads are
    /// refused too, instead of completing with a zero field.
    #[test]
    fn direct_scene_run_refuses_load_on_fixed_and_cancelling_loads() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let raw = std::fs::read_to_string(root.join("cases/structures_cantilever/scene.json"))
            .expect("checked-in cantilever case");
        let materials = root.join("materials");

        let mut scene = StructScene::from_json_str(&raw).unwrap();
        assert_eq!(scene.point_loads.len(), 1);
        scene.point_loads[0].node = 0; // the fixed root node
        let err = run_struct_scene(&scene, Some(&materials)).unwrap_err();
        match err {
            RecoverError::Preflight { code, message } => {
                assert_eq!(code, "load_on_constrained_dofs", "{message}");
            }
            other => panic!("expected preflight refusal, got {other:?}"),
        }

        // Partial overlap: fixed-root load plus the original tip load acts.
        let mut scene = StructScene::from_json_str(&raw).unwrap();
        let mut root_load = scene.point_loads[0].clone();
        root_load.node = 0;
        scene.point_loads.push(root_load);
        let out = run_struct_scene(&scene, Some(&materials))
            .expect("partial load/fixed overlap must solve");
        assert!(out.results.max_displacement_m > 0.0);

        // Cancelling tip loads refuse by name.
        let mut scene = StructScene::from_json_str(&raw).unwrap();
        let mut opposed = scene.point_loads[0].clone();
        opposed.force = [0.0, 0.0, 1000.0];
        scene.point_loads.push(opposed);
        let err = run_struct_scene(&scene, Some(&materials)).unwrap_err();
        match err {
            RecoverError::Preflight { code, message } => {
                assert_eq!(code, "loads_cancel_at_every_node", "{message}");
            }
            other => panic!("expected preflight refusal, got {other:?}"),
        }
    }

    /// PLAN_55 P3: a finite but overflowing load must not produce a
    /// "completed" receipt whose NaN/Inf fields serialise as JSON null
    /// and whose maxima fold the non-finite values away.
    #[test]
    fn overflowing_load_is_refused_not_completed_with_non_finite_results() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let raw = std::fs::read_to_string(root.join("cases/structures_cantilever/scene.json"))
            .expect("checked-in cantilever case");
        let mut scene = StructScene::from_json_str(&raw).unwrap();
        // Finite prescribed tip displacement; recovered stress/reactions
        // overflow past f64 while displacements stay finite, so the
        // solver's own finite check does not catch this path.
        scene.dirichlet_bcs.push(crate::assemble::DirichletBc {
            node: 10,
            dof: 2,
            value: 1.0e298,
        });
        let err = run_struct_scene(&scene, Some(&root.join("materials"))).unwrap_err();
        assert!(
            matches!(err, RecoverError::NonFiniteResult(_)),
            "expected non-finite refusal, got {err:?}"
        );
    }

    /// PLAN_55 P3: the direct path gates equilibrium with the same
    /// scale-aware 1e-6 report as the CAD workflow, and the finite
    /// validator names the offending field.
    #[test]
    fn validate_struct_results_refuses_non_finite_and_unbalanced() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let raw = std::fs::read_to_string(root.join("cases/structures_cantilever/scene.json"))
            .expect("checked-in cantilever case");
        let scene = StructScene::from_json_str(&raw).unwrap();
        let out = run_struct_scene(&scene, Some(&root.join("materials"))).unwrap();
        validate_struct_results(&out.results).expect("balanced finite results pass");

        let mut bad = out.results.clone();
        bad.nodal_displacements_m[1][0] = f64::NAN;
        assert!(matches!(
            validate_struct_results(&bad),
            Err(RecoverError::NonFiniteResult(_))
        ));

        let mut bad = out.results.clone();
        bad.reaction_sum_n[2] = 0.0;
        assert!(matches!(
            validate_struct_results(&bad),
            Err(RecoverError::EquilibriumResidual { .. })
        ));
    }

    /// Stress-row invariant binding: derived stress fields must be the
    /// exact `stress_invariants(voigt)` of the stored Voigt row (and
    /// axial its first component), maxima must be non-negative, and a
    /// present safety factor must be positive. A grafted/legacy file
    /// with a zeroed or negated von Mises used to load clean and
    /// display a false peak.
    #[test]
    fn validate_struct_results_refuses_inconsistent_stress_rows_and_maxima() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let raw = std::fs::read_to_string(root.join("cases/structures_cantilever/scene.json"))
            .expect("checked-in cantilever case");
        let scene = StructScene::from_json_str(&raw).unwrap();
        let out = run_struct_scene(&scene, Some(&root.join("materials"))).unwrap();
        validate_struct_results(&out.results).expect("producer results pass");
        // A row with a non-zero von Mises to mutate.
        let row = out
            .results
            .element_stresses
            .iter()
            .position(|e| e.von_mises_pa > 0.0)
            .expect("cantilever has stressed elements");
        let element_id = out.results.element_stresses[row].element_id;

        let refuse = |bad: &StructResults, needle: &str| {
            let err = match validate_struct_results(bad) {
                Err(RecoverError::InconsistentResult(msg)) => msg,
                other => panic!("expected InconsistentResult refusal, got {other:?}"),
            };
            assert!(err.contains(needle), "error {err:?} must name {needle:?}");
            err
        };

        // Von Mises negated, then zeroed under a non-zero Voigt row.
        let mut bad = out.results.clone();
        bad.element_stresses[row].von_mises_pa = -bad.element_stresses[row].von_mises_pa;
        let err = refuse(&bad, "von_mises_pa");
        assert!(err.contains(&element_id.to_string()), "{err}");
        let mut bad = out.results.clone();
        bad.element_stresses[row].von_mises_pa = 0.0;
        refuse(&bad, "von_mises_pa");

        // Principal stresses swapped out of invariant order.
        let mut bad = out.results.clone();
        bad.element_stresses[row].principal_stresses_pa.swap(0, 2);
        assert_ne!(
            bad.element_stresses[row].principal_stresses_pa,
            out.results.element_stresses[row].principal_stresses_pa
        );
        refuse(&bad, "principal_stresses_pa");

        // Tresca and axial altered away from the Voigt row.
        let mut bad = out.results.clone();
        bad.element_stresses[row].tresca_pa += 1.0;
        refuse(&bad, "tresca_pa");
        let mut bad = out.results.clone();
        bad.element_stresses[row].axial_stress_pa += 1.0;
        refuse(&bad, "axial_stress_pa");

        // Non-positive present safety factor, negative headline maximum.
        let mut bad = out.results.clone();
        bad.min_safety_factor_yield = Some(-1.0);
        refuse(&bad, "min_safety_factor_yield");
        let mut bad = out.results.clone();
        bad.max_von_mises_pa = -1.0;
        refuse(&bad, "max_von_mises_pa");

        // Positive control, thermal-shaped uniaxial row exactly as
        // thermal.rs writes it (compressive mech stress): von Mises and
        // Tresca are |sigma|, principals [0, 0, sigma], axial == voigt[0].
        let sigma = -120.0e6_f64;
        let mut thermal = out.results.clone();
        thermal.element_stresses = vec![ElementStressResult {
            element_id: 7,
            axial_strain: -6.0e-4,
            axial_stress_pa: sigma,
            von_mises_pa: sigma.abs(),
            centre_von_mises_pa: Some(sigma.abs()),
            principal_stresses_pa: [sigma.max(0.0), 0.0, sigma.min(0.0)],
            tresca_pa: sigma.abs(),
            voigt_stress_pa: [sigma, 0.0, 0.0, 0.0, 0.0, 0.0],
        }];
        thermal.max_abs_axial_stress_pa = sigma.abs();
        thermal.max_von_mises_pa = sigma.abs();
        thermal.load_path.peak_von_mises_pa = sigma.abs();
        thermal.min_safety_factor_yield = Some(2.0);
        validate_struct_results(&thermal).expect("thermal-shaped row passes");
    }

    /// PLAN_55 P3: editing the material record must change the run
    /// identity even though the scene (name only) is byte-identical.
    #[test]
    fn material_edit_changes_input_hash_and_run_id() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let raw = std::fs::read_to_string(root.join("cases/structures_cantilever/scene.json"))
            .expect("checked-in cantilever case");
        let scene = StructScene::from_json_str(&raw).unwrap();
        let base = run_struct_scene(&scene, Some(&root.join("materials"))).unwrap();
        assert_eq!(base.receipt.material_name, "Steel 4340");
        assert_eq!(base.receipt.material_hash.len(), 64);
        assert_eq!(base.receipt.input_hash.len(), 64);

        let dir = std::env::temp_dir().join(format!("bb-p3-material-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mat_raw = std::fs::read_to_string(root.join("materials/steel_4340.json")).unwrap();
        let modified = mat_raw.replace("200000000000.0", "100000000000.0");
        assert_ne!(modified, mat_raw);
        std::fs::write(dir.join("steel_4340.json"), modified).unwrap();
        let other = run_struct_scene(&scene, Some(&dir)).unwrap();
        let _ = std::fs::remove_dir_all(&dir);

        assert_eq!(base.receipt.scene_hash, other.receipt.scene_hash);
        assert_ne!(base.receipt.material_hash, other.receipt.material_hash);
        assert_ne!(base.receipt.input_hash, other.receipt.input_hash);
        assert_ne!(base.receipt.run_id, other.receipt.run_id);
    }

    #[test]
    fn run_with_material_refuses_mismatch_and_solves_from_supplied_record() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let raw = std::fs::read_to_string(root.join("cases/structures_cantilever/scene.json"))
            .expect("checked-in cantilever case");
        let materials = root.join("materials");
        let scene = StructScene::from_json_str(&raw).unwrap();
        let mat = load_material(&scene.material, Some(&materials)).unwrap();

        // Alias at the internal seam is refused: canonical-exact only.
        let mut alias = scene.clone();
        alias.material = "steel_4340".into();
        let err = run_struct_scene_with_material(&alias, &mat).unwrap_err();
        match err {
            RecoverError::Preflight { code, message } => {
                assert_eq!(code, "material_name_mismatch", "{message}");
                assert!(message.contains(&mat.name), "{message}");
            }
            other => panic!("expected mismatch refusal, got {other:?}"),
        }

        // Supplied record is the record solved: stiffening it x10 in
        // memory (file untouched) shrinks displacement ~x10.
        let base = run_struct_scene_with_material(&scene, &mat).unwrap();
        let mut stiff = mat.clone();
        stiff.elastic.as_mut().unwrap().e_pa *= 10.0;
        let stiff_out = run_struct_scene_with_material(&scene, &stiff).unwrap();
        let ratio = base.results.max_displacement_m / stiff_out.results.max_displacement_m;
        assert!((ratio - 10.0).abs() < 0.01, "ratio {ratio}");

        // Unknown material via the public path keeps the preflight shape.
        let mut unknown = scene.clone();
        unknown.material = "unobtanium".into();
        match run_struct_scene(&unknown, Some(&materials)).unwrap_err() {
            RecoverError::Preflight { code, .. } => assert_eq!(code, "missing_material"),
            other => panic!("expected preflight refusal, got {other:?}"),
        }
    }

    #[test]
    fn canonical_hash_is_order_stable_for_mesh_sets() {
        // Same scene, mesh set keys written in opposite orders. The
        // parsed HashMaps may iterate differently; the canonical hash
        // must not (receipt.scene_hash is verified at load).
        let sets = |names: &[&str]| {
            names
                .iter()
                .map(|n| format!("\"{n}\":[0,1]"))
                .collect::<Vec<_>>()
                .join(",")
        };
        let names: Vec<String> = (0..16).map(|i| format!("set_{i:02}")).collect();
        let forward: Vec<&str> = names.iter().map(String::as_str).collect();
        let mut reverse = forward.clone();
        reverse.reverse();
        let scene_json = |node_sets: String, element_sets: String| {
            format!(
                "{{\"schema_version\":\"{CURRENT_SCHEMA_VERSION}\",\"case_name\":\"hash\",\
                 \"material\":\"Steel 4340\",\"mesh\":{{\"nodes\":[[0.0,0.0,0.0],[1.0,0.0,0.0]],\
                 \"elements\":[],\"node_sets\":{{{node_sets}}},\
                 \"element_sets\":{{{element_sets}}}}}}}"
            )
        };
        let a = StructScene::from_json_str(&scene_json(sets(&forward), sets(&forward))).unwrap();
        let b = StructScene::from_json_str(&scene_json(sets(&reverse), sets(&reverse))).unwrap();
        assert_eq!(a, b);
        assert_eq!(
            a.canonical_hash().unwrap(),
            b.canonical_hash().unwrap(),
            "mesh set key order must not change the canonical hash"
        );
        // Save/load round-trip keeps the hash.
        let reloaded = StructScene::from_json_str(&serde_json::to_string(&a).unwrap()).unwrap();
        assert_eq!(
            reloaded.canonical_hash().unwrap(),
            a.canonical_hash().unwrap()
        );

        // Byte format is otherwise preserved: with at most one entry per
        // map the hash is still sha256 of the plain serialisation, so
        // existing scene hashes/run ids do not move.
        let single =
            StructScene::from_json_str(&scene_json("\"only\":[0]".into(), String::new())).unwrap();
        assert_eq!(
            single.canonical_hash().unwrap(),
            sha256_hex(&serde_json::to_vec(&single).unwrap())
        );
    }

    #[test]
    fn duplicate_json_keys_in_a_struct_scene_are_refused() {
        // node_sets/element_sets are HashMaps, so serde keeps the last
        // duplicate silently: a second `fixed` set would quietly
        // replace the first, so the raw text is refused naming the
        // key and where it repeats.
        let scene_json = |case_name: &str, node_sets: &str, element_sets: &str, tail: &str| {
            format!(
                "{{\"schema_version\":\"{CURRENT_SCHEMA_VERSION}\",\
                 \"case_name\":{case_name},\"material\":\"Steel 4340\",\
                 \"mesh\":{{\"nodes\":[[0.0,0.0,0.0],[1.0,0.0,0.0]],\
                 \"elements\":[],\"node_sets\":{{{node_sets}}},\
                 \"element_sets\":{{{element_sets}}}}}{tail}}}"
            )
        };

        let dup_nodes = scene_json("\"dup\"", "\"fixed\":[0],\"fixed\":[1]", "", "");
        let err = StructScene::from_json_str(&dup_nodes).unwrap_err();
        assert!(
            matches!(err, RecoverError::DuplicateJsonKey { .. }),
            "{err}"
        );
        let msg = err.to_string();
        assert!(msg.contains("duplicate JSON key `fixed`"), "{msg}");
        assert!(msg.contains("line 1, column "), "{msg}");

        let dup_elements = scene_json("\"dup\"", "", "\"shell\":[0],\"shell\":[1]", "");
        let err = StructScene::from_json_str(&dup_elements).unwrap_err();
        assert!(
            matches!(err, RecoverError::DuplicateJsonKey { .. }),
            "{err}"
        );
        assert!(
            err.to_string().contains("duplicate JSON key `shell`"),
            "{err}"
        );

        // An escaped spelling is the same key once decoded.
        let dup_escaped = scene_json("\"dup\"", r#""fixed":[0],"fix\u0065d":[1]"#, "", "");
        let err = StructScene::from_json_str(&dup_escaped).unwrap_err();
        assert!(
            matches!(err, RecoverError::DuplicateJsonKey { .. }),
            "{err}"
        );
        assert!(
            err.to_string().contains("duplicate JSON key `fixed`"),
            "{err}"
        );

        // Legal controls: the same set name in both maps, the same
        // keys repeated across sibling/array objects, and
        // duplicate-looking text inside a string value all parse.
        let legal = scene_json(
            r#""{\"fixed\":[0],\"fixed\":[1]}""#,
            "\"fixed\":[0]",
            "\"fixed\":[0]",
            ",\"point_loads\":[{\"node\":0,\"force\":[0.0,0.0,-1.0]},\
             {\"node\":1,\"force\":[0.0,0.0,-2.0]}]",
        );
        let scene = StructScene::from_json_str(&legal).expect("legal same-name keys parse");
        assert_eq!(scene.mesh.node_sets["fixed"], vec![0]);
        assert_eq!(scene.mesh.element_sets["fixed"], vec![0]);
        assert_eq!(scene.point_loads.len(), 2);
    }

    #[test]
    fn hex8_bending_peak_is_gauss_point_stress_not_neutral_axis_centre() {
        // One Hex8 through the thickness of a cantilever (L=1, b=0.05,
        // h=0.10, P=1000 N): beam-theory surface stress is 12 MPa, the
        // element centre sits on the neutral axis where bending stress
        // vanishes (centre VM is shear-only, ~0.5 MPa), and the Gauss
        // points sit at z = +/-h/(2*sqrt(3)) where bending stress is
        // ~0.58 of surface. A headline peak read at the centre therefore
        // under-reports the element's own integration-point peak by an
        // order of magnitude; the reported peak must be the Gauss max.
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let mesh = crate::mesh::generate_hex8_box(1.0, 0.05, 0.10, 10, 1, 1).unwrap();
        let fixed = mesh.node_sets["x_min"].clone();
        let tip = mesh.node_sets["x_max"].clone();
        let scene = StructScene {
            schema_version: "0.1.0".into(),
            case_name: "hex8-bending-peak".into(),
            seed: 0,
            analysis: StructAnalysisKind::LinearStatic,
            material: "Steel 4340".into(),
            bar_area_m2: 1.0e-4,
            sections: SectionConfig::default(),
            mesh,
            dirichlet_bcs: Vec::new(),
            constraint_presets: vec![ConstraintPreset::Fixed { nodes: fixed }],
            point_loads: tip
                .iter()
                .map(|&node| PointLoad {
                    node,
                    force: [0.0, 0.0, -1000.0 / tip.len() as f64],
                    moment: [0.0; 3],
                })
                .collect(),
            beam_loads: Vec::new(),
            face_pressures: Vec::new(),
            aero_field: None,
            gravity_mps2: None,
            centrifugal: None,
        };
        let out = run_struct_scene(&scene, Some(&root.join("materials"))).unwrap();
        let surface_pa = 1.2e7_f64;
        let centre_peak = out
            .results
            .element_stresses
            .iter()
            .filter_map(|e| e.centre_von_mises_pa)
            .fold(0.0_f64, f64::max);
        assert!(
            centre_peak < 0.1 * surface_pa,
            "centre peak {centre_peak:.3e} Pa should stay the neutral-axis value"
        );
        assert!(
            out.results.max_von_mises_pa > 0.3 * surface_pa,
            "reported peak {:.3e} Pa is centre/neutral-axis stress, not the \
             Gauss-point peak (beam surface {surface_pa:.3e} Pa)",
            out.results.max_von_mises_pa
        );
    }

    #[test]
    fn zz_spr_smoothing_reduces_error_norm_for_smooth_stress_field() {
        let mesh = StructMesh {
            nodes: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 1.0, 0.0],
            ],
            elements: vec![
                ElementRecord {
                    id: 1,
                    kind: ElementKind::Tet4,
                    nodes: vec![0, 1, 2, 3],
                    physical_tag: None,
                },
                ElementRecord {
                    id: 2,
                    kind: ElementKind::Tet4,
                    nodes: vec![1, 4, 2, 3],
                    physical_tag: None,
                },
            ],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let stresses = vec![
            ElementStressResult {
                element_id: 1,
                axial_strain: 1e-3,
                axial_stress_pa: 100e6,
                von_mises_pa: 100e6,
                principal_stresses_pa: [100e6, 0.0, 0.0],
                tresca_pa: 100e6,
                voigt_stress_pa: [100e6, 0.0, 0.0, 0.0, 0.0, 0.0],
                centre_von_mises_pa: None,
            },
            ElementStressResult {
                element_id: 2,
                axial_strain: 1e-3,
                axial_stress_pa: 100e6,
                von_mises_pa: 100e6,
                principal_stresses_pa: [100e6, 0.0, 0.0],
                tresca_pa: 100e6,
                voigt_stress_pa: [100e6, 0.0, 0.0, 0.0, 0.0, 0.0],
                centre_von_mises_pa: None,
            },
        ];
        let rep = compute_zz_spr_report(&mesh, &stresses, 200e9);
        assert_eq!(rep.nodal_von_mises_pa.len(), 5);
        assert!(
            rep.global_error_fraction < 1e-12,
            "uniform stress field must have ~0 ZZ error, got {}",
            rep.global_error_fraction
        );
    }
}
