// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Pure row models for CAD topology blockers and result
//! equilibrium/provenance/mesh-provenance/mesh-quality/stress-singularity/
//! peak-stress-growth/mesh-study-convergence/failure-summary/
//! face-binding-audit/run-receipt/result-field display (PLAN_55
//! rank 3, PLAN_12H
//! §10.1, §10.2, §10.5).
//!
//! Rendering lives in `cad_panel`; everything here is headless-testable
//! string building. Nothing is invented: a missing equilibrium report or
//! provenance block renders as UNKNOWN/UNVERIFIED, never as passing, a
//! missing mesh-provenance record or CAD-face association renders as
//! UNAVAILABLE, a missing mesh-quality report or metric renders as
//! unavailable, a missing or refused stress-singularity summary never
//! guesses a peak, a missing peak-stress growth assessment or
//! per-level peak location renders as UNAVAILABLE, a missing or
//! empty failure report never invents a worst element or a verdict,
//! a missing or empty face-binding list never assumes a
//! CAD-face → mesh-surface association, and a missing run receipt
//! renders UNAVAILABLE while a legacy receipt's empty material/input
//! binding stays unverified, never back-filled.

use std::collections::BTreeSet;

use blackbird_structures::assemble::ConstraintPreset;
use blackbird_structures::mesh_provenance::CadFaceAssociation;
use blackbird_structures::workflow::{AnalysisProvenance, EquilibriumReport};
use blackbird_structures::{
    AveragingPolicy, ConvergenceReport, ConvergenceStatus, ElementKind, FaceMeshBinding,
    FailureCriterion, FailureReport, LabelledStressPeak, MeshQualityReport, MeshStudyLevelResult,
    MeshStudyReport, PeakStressGrowth, PeakStressGrowthAssessment, SingularRegion,
    StressSingularitySummary, StructMesh, StructReceipt, StructResults, StructScene,
    MESH_PROVENANCE_SCHEMA, MESH_QUALITY_DEGENERATE_MEASURE_EPS, PEAK_GROWTH_DECAY_RATIO,
    PEAK_GROWTH_MIN_RELATIVE_INCREASE,
};

use crate::cad_workspace::{PersistentSelection, SelectionResolveStatus};

/// Severity of one display row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RowTone {
    Ok,
    Warning,
    Error,
    Neutral,
}

/// One label/value display row.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DisplayRow {
    pub label: String,
    pub value: String,
    pub tone: RowTone,
}

fn row(label: impl Into<String>, value: impl Into<String>, tone: RowTone) -> DisplayRow {
    DisplayRow {
        label: label.into(),
        value: value.into(),
        tone,
    }
}

/// Why one named selection blocks analysis, or `None` when it resolves.
/// Shown beside the selection in the topology tab, not only in Setup.
pub fn selection_blocker(sel: &PersistentSelection) -> Option<String> {
    match sel.status {
        SelectionResolveStatus::Resolved if sel.kernel_id.is_some() => None,
        SelectionResolveStatus::Resolved => Some(format!(
            "'{}' is marked Resolved but carries no kernel id; re-pick the face after exact recompute.",
            sel.name
        )),
        SelectionResolveStatus::Ambiguous => Some(format!(
            "'{}' is Ambiguous after recompute; it blocks analysis until re-picked — no face is guessed.",
            sel.name
        )),
        SelectionResolveStatus::Lost => Some(format!(
            "'{}' is Lost after recompute; it blocks analysis until re-picked on the current body.",
            sel.name
        )),
    }
}

/// Topology-tab blocker rows: per-selection blockers first (beside the
/// topology they belong to), then every preflight issue verbatim. An empty
/// result means no known blocker; callers must not render that as a
/// guarantee the solve will succeed.
pub fn topology_blocker_rows(
    selections: &[PersistentSelection],
    preflight_issues: &[String],
) -> Vec<DisplayRow> {
    let mut rows: Vec<DisplayRow> = selections
        .iter()
        .filter_map(|sel| {
            selection_blocker(sel)
                .map(|why| row(format!("Blocker · {}", sel.name), why, RowTone::Error))
        })
        .collect();
    for issue in preflight_issues {
        // Per-selection blockers already name their selection; avoid
        // duplicating a preflight line that repeats one verbatim.
        if !rows.iter().any(|r| r.value == *issue) {
            rows.push(row("Preflight", issue.clone(), RowTone::Warning));
        }
    }
    rows
}

fn short_hash(hash: &str) -> String {
    if hash.chars().count() > 16 {
        format!("{}…", hash.chars().take(16).collect::<String>())
    } else {
        hash.to_string()
    }
}

/// Equilibrium rows with an explicit verdict against the scale-aware
/// tolerance the workflow gated on. `None` (legacy results file) is
/// UNKNOWN, never passing.
///
/// The producer (`EquilibriumReport::new`) records normalised
/// residuals as `|residual| / scale` (so never negative; non-finite
/// only from a non-finite residual, which always fails), tolerances
/// as `EQUILIBRIUM_REL_TOL * scale` with `scale >= 1` (so positive),
/// each `*_passed` flag as "residual finite and within tolerance"
/// (equivalently normalised finite and `<= EQUILIBRIUM_REL_TOL`), and
/// `passed` as `force_passed && moment_passed`. Every derived field
/// (residual vectors, normalised residuals, tolerances, flags) is
/// exactly what `EquilibriumReport::new` recomputes from the
/// recorded applied/reaction vectors — the workflow loader refuses
/// a stored report that does not recompute that way. A recorded
/// report whose flags contradict those invariants, or whose derived
/// fields do not match its own resultant vectors, is inconsistent
/// — e.g. a hand-edited or corrupted results file claiming PASS
/// with a normalised residual of 1.0, or with reactions that no
/// longer cancel the applied load — and renders UNAVAILABLE with a
/// warning tone and no numbers, never PASS and never NaN/Inf as a
/// number. A consistent report renders as recorded: PASS, or FAIL
/// with its numbers (a non-finite normalised residual, which the
/// producer records only alongside a failing flag, is named
/// UNAVAILABLE in its row rather than printed).
pub fn equilibrium_rows(report: Option<&EquilibriumReport>) -> Vec<DisplayRow> {
    let Some(eq) = report else {
        return vec![row(
            "Equilibrium",
            "UNKNOWN — results file carries no equilibrium report (legacy); not assumed passing.",
            RowTone::Warning,
        )];
    };
    let rel_tol = blackbird_structures::workflow::EQUILIBRIUM_REL_TOL;
    // One quantity is consistent iff its tolerance is positive and
    // finite and its flag agrees with its normalised residual: a
    // finite normalised residual is a magnitude ratio, so it is
    // never negative, and the flag is exactly `normalised <= tol`;
    // a non-finite normalised residual is recorded only with a
    // failing flag.
    let quantity_consistent = |passed: bool, normalised: f64, tolerance: f64| {
        tolerance.is_finite()
            && tolerance > 0.0
            && if normalised.is_finite() {
                normalised >= 0.0 && passed == (normalised <= rel_tol)
            } else {
                !passed
            }
    };
    // Every derived field must also recompute exactly from the
    // recorded applied/reaction vectors, as the loader requires:
    // flags/normalised/tolerances that agree with each other but
    // not with the vectors (e.g. reactions edited after the run,
    // stored PASS fields untouched) are not a balanced result.
    // NaN matches NaN here — a producer report over non-finite
    // vectors carries NaN derived fields beside failing flags and
    // still renders FAIL below; `-0.0`/`0.0` are not distinguished.
    let recomputed = EquilibriumReport::new(
        eq.applied_force_n,
        eq.reaction_force_n,
        eq.applied_moment_nm,
        eq.reaction_moment_nm,
    );
    let same = |a: f64, b: f64| a == b || (a.is_nan() && b.is_nan());
    let same_vec = |a: [f64; 3], b: [f64; 3]| a.iter().zip(b).all(|(x, y)| same(*x, y));
    let derived_matches = same_vec(eq.force_residual_n, recomputed.force_residual_n)
        && same(
            eq.normalised_force_residual,
            recomputed.normalised_force_residual,
        )
        && same(eq.force_tolerance_n, recomputed.force_tolerance_n)
        && eq.force_passed == recomputed.force_passed
        && same_vec(eq.moment_residual_nm, recomputed.moment_residual_nm)
        && same(
            eq.normalised_moment_residual,
            recomputed.normalised_moment_residual,
        )
        && same(eq.moment_tolerance_nm, recomputed.moment_tolerance_nm)
        && eq.moment_passed == recomputed.moment_passed
        && eq.passed == recomputed.passed;
    let consistent = derived_matches
        && quantity_consistent(
            eq.force_passed,
            eq.normalised_force_residual,
            eq.force_tolerance_n,
        )
        && quantity_consistent(
            eq.moment_passed,
            eq.normalised_moment_residual,
            eq.moment_tolerance_nm,
        )
        && eq.passed == (eq.force_passed && eq.moment_passed);
    if !consistent {
        let unavailable = |label: &str| {
            row(
                label,
                "UNAVAILABLE — recorded equilibrium flags contradict the \
                 recorded residuals/tolerances (a normalised residual is \
                 negative or non-finite beside a passing flag, a flag \
                 disagrees with its normalised residual against the \
                 tolerance, a tolerance is non-finite or non-positive, \
                 the overall flag is not force-and-moment, or a derived \
                 field does not recompute from the recorded \
                 applied/reaction vectors); \
                 inconsistent report, not assumed passing.",
                RowTone::Warning,
            )
        };
        return vec![
            unavailable("Equilibrium"),
            unavailable("Force residual"),
            unavailable("Moment residual"),
        ];
    }
    let quantity_row =
        |label: &str, passed: bool, normalised: f64, tolerance: f64, symbol: &str, unit: &str| {
            let (word, tone) = if passed {
                ("PASS", RowTone::Ok)
            } else {
                ("FAIL", RowTone::Error)
            };
            // Consistent here, so a non-finite normalised residual
            // carries a failing flag; name it, never print NaN/Inf.
            let normalised_text = if normalised.is_finite() {
                format!("{normalised:.3e}")
            } else {
                "UNAVAILABLE (non-finite recorded residual)".to_string()
            };
            row(
                label,
                format!(
                    "{word} · normalised {normalised_text} (tol {rel_tol:.1e}), \
                 |{symbol}| tol {tolerance:.3e} {unit}"
                ),
                tone,
            )
        };
    vec![
        row(
            "Equilibrium",
            if eq.passed {
                "PASS — reactions cancel applied loads within tolerance.".to_string()
            } else {
                "FAIL — reactions do not cancel applied loads within tolerance.".to_string()
            },
            if eq.passed {
                RowTone::Ok
            } else {
                RowTone::Error
            },
        ),
        quantity_row(
            "Force residual",
            eq.force_passed,
            eq.normalised_force_residual,
            eq.force_tolerance_n,
            "ΣF",
            "N",
        ),
        quantity_row(
            "Moment residual",
            eq.moment_passed,
            eq.normalised_moment_residual,
            eq.moment_tolerance_nm,
            "ΣM",
            "N·m",
        ),
    ]
}

/// Provenance rows: what produced the result. `None` is UNVERIFIED.
/// A required hash (document/results/solver-scene) recorded blank or
/// whitespace-only identifies nothing, so it renders UNAVAILABLE
/// with a warning tone, never as a blank neutral fact; the same
/// holds for an optional hash (body/engineering-setup) recorded as
/// `Some(blank)` — a hash was claimed but identifies nothing —
/// while `None` (nothing recorded) keeps its existing text and
/// tone. Likewise a recorded mesh global size that is non-finite
/// or non-positive is not a size and renders UNAVAILABLE in the
/// mesh row (the recorded node/element counts, which are integers
/// and carry no such suspicion, still render as recorded).
///
/// The sole producer (the structural workflow) also guarantees a
/// non-blank part id and material name, a non-empty `tet4`/`tet10`
/// mesh (linear, or quadratic at element_order 2), and at least one named fixed
/// and load face resolved to fixed nodes / point loads — the
/// workflow loader refuses a saved file breaking the part, family
/// or face-name pins. A record breaking those invariants is
/// hand-edited or grafted, so each affected row renders
/// UNAVAILABLE with a warning tone and its names/counts withheld,
/// never a blank, zero-count or "none recorded" neutral fact,
/// while unaffected rows still render as recorded.
pub fn provenance_rows(provenance: Option<&AnalysisProvenance>) -> Vec<DisplayRow> {
    let Some(p) = provenance else {
        return vec![row(
            "Provenance",
            "UNVERIFIED — results file carries no provenance; freshness cannot be checked.",
            RowTone::Warning,
        )];
    };
    // Loader-pinned hash shape: document and setup hashes are
    // SHA-256 lower-hex; a non-blank string of any other shape is
    // not a hash this workflow recorded (body hash is
    // kernel-defined and deliberately not shape-checked).
    let is_sha256_hex = |hash: &str| {
        hash.len() == 64
            && hash
                .bytes()
                .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
    };
    let sha256_hash_row = |label: &str, hash: &str| {
        if is_sha256_hex(hash) {
            row(label, short_hash(hash), RowTone::Neutral)
        } else {
            row(
                label,
                "UNAVAILABLE — recorded hash is not a SHA-256 hash; \
                 identity/freshness cannot be checked from it.",
                RowTone::Warning,
            )
        }
    };
    let hash_row = |label: &str, hash: &str| {
        if hash.trim().is_empty() {
            row(
                label,
                "UNAVAILABLE — recorded hash is blank; identity/freshness \
                 cannot be checked from it.",
                RowTone::Warning,
            )
        } else {
            row(label, short_hash(hash), RowTone::Neutral)
        }
    };
    // Optional hash: `None` is nothing recorded and keeps its
    // existing text/tone; `Some(blank)` claims a hash that
    // identifies nothing, so it is UNAVAILABLE with a warning,
    // like a blank required hash above.
    let optional_hash_row = |label: &str, hash: Option<&str>, none_text: &str| match hash {
        Some(hash) if hash.trim().is_empty() => row(
            label,
            "UNAVAILABLE — recorded hash is blank; identity/freshness \
             cannot be checked from it.",
            RowTone::Warning,
        ),
        Some(hash) => row(label, short_hash(hash), RowTone::Neutral),
        None => row(label, none_text.to_string(), RowTone::Neutral),
    };
    let mut rows = vec![
        sha256_hash_row("Document hash", &p.document_hash),
        optional_hash_row(
            "Body hash",
            p.body_hash.as_deref(),
            "none reported by kernel",
        ),
        match p.engineering_setup_hash.as_deref() {
            Some(hash) => sha256_hash_row("Setup hash", hash),
            None => row(
                "Setup hash",
                "unavailable (serialisation failed at run time)",
                RowTone::Neutral,
            ),
        },
        hash_row("Results hash", &p.results_hash),
        hash_row("Solver scene hash", &p.solver_scene_hash),
        if p.part_id.trim().is_empty() {
            row(
                "Part",
                "UNAVAILABLE — recorded part id is blank; the solved \
                 part cannot be established and is not assumed.",
                RowTone::Warning,
            )
        } else {
            row("Part", p.part_id.clone(), RowTone::Neutral)
        },
        if p.material.name.trim().is_empty() {
            row(
                "Material",
                "UNAVAILABLE — recorded material name is blank; the \
                 material solved with cannot be established and is \
                 not assumed.",
                RowTone::Warning,
            )
        } else {
            row("Material", p.material.name.clone(), RowTone::Neutral)
        },
        if p.mesh_node_count == 0
            || p.mesh_element_count == 0
            || !matches!(p.mesh_element_family.as_str(), "tet4" | "tet10")
        {
            row(
                "Mesh",
                "UNAVAILABLE — recorded mesh counts/family are \
                 inconsistent (node or element count is zero, or \
                 element family is not 'tet4'/'tet10', the families \
                 this workflow meshes with); counts, family and size not \
                 shown as fact.",
                RowTone::Warning,
            )
        } else if p.mesh_global_size_m.is_finite()
            && p.mesh_global_size_m > 0.0
            && [p.mesh_min_size_m, p.mesh_max_size_m]
                .into_iter()
                .flatten()
                .all(|size| size.is_finite() && size > 0.0)
            && p.mesh_min_size_m
                .is_none_or(|min| min <= p.mesh_global_size_m)
            && p.mesh_max_size_m
                .is_none_or(|max| p.mesh_global_size_m <= max)
        {
            row(
                "Mesh",
                format!(
                    "{} nodes, {} elements ({}, global size {:.4} m)",
                    p.mesh_node_count,
                    p.mesh_element_count,
                    p.mesh_element_family,
                    p.mesh_global_size_m
                ),
                RowTone::Neutral,
            )
        } else {
            row(
                "Mesh",
                format!(
                    "{} nodes, {} elements ({}, global size UNAVAILABLE — \
                     recorded mesh sizes are non-finite, non-positive \
                     or outside their recorded min/max bounds; \
                     inconsistent record, size not assumed)",
                    p.mesh_node_count, p.mesh_element_count, p.mesh_element_family
                ),
                RowTone::Warning,
            )
        },
        if p.fixed_face_names.is_empty()
            || p.fixed_face_names.iter().any(|name| name.trim().is_empty())
            || p.fixed_node_count == 0
            || p.fixed_node_count > p.mesh_node_count
        {
            row(
                "Fixed faces",
                "UNAVAILABLE — recorded fixed faces are inconsistent \
                 (no fixed face named, a fixed face name is blank, \
                 fixed node count is zero, or it exceeds the mesh node \
                 count; a saved run always resolves at least one named \
                 fixed face to fixed nodes of its mesh); faces \
                 and count not shown as fact.",
                RowTone::Warning,
            )
        } else {
            row(
                "Fixed faces",
                format!(
                    "{} ({} nodes)",
                    p.fixed_face_names.join(", "),
                    p.fixed_node_count
                ),
                RowTone::Neutral,
            )
        },
        if p.load_face_names.is_empty()
            || p.load_face_names.iter().any(|name| name.trim().is_empty())
            || p.point_load_count == 0
        {
            row(
                "Load faces",
                "UNAVAILABLE — recorded load faces are inconsistent \
                 (no load face named, a load face name is blank, or \
                 point load count is zero; a saved run always resolves \
                 at least one named load face to point loads); faces \
                 and count not shown as fact.",
                RowTone::Warning,
            )
        } else {
            row(
                "Load faces",
                format!(
                    "{} ({} point loads)",
                    p.load_face_names.join(", "),
                    p.point_load_count
                ),
                RowTone::Neutral,
            )
        },
        if p.solver.trim().is_empty() || p.solver_version.trim().is_empty() {
            row(
                "Solver",
                "UNAVAILABLE — recorded solver name or version is \
                 blank; the solver that produced this run cannot be \
                 established and is not assumed.",
                RowTone::Warning,
            )
        } else {
            row(
                "Solver",
                format!("{} {}", p.solver, p.solver_version),
                RowTone::Neutral,
            )
        },
        if p.units == "SI (m, N, Pa, N*m)" {
            row("Units", p.units.clone(), RowTone::Neutral)
        } else {
            row(
                "Units",
                "UNAVAILABLE — recorded units are not the SI units \
                 this workflow solves in; quantities are not assumed \
                 to be in the recorded units.",
                RowTone::Warning,
            )
        },
        row(
            "Convergence",
            format!(
                "{:?} — a single run claims no refinement convergence",
                p.convergence_state
            ),
            RowTone::Neutral,
        ),
    ];
    // The only warning the producer records is the single
    // mesh-provenance-unavailable one; any other shape is grafted
    // text and is withheld, not rendered as a run warning.
    let warnings_valid = p.warnings.len() <= 1
        && p.warnings.iter().all(|warning| {
            warning
                .strip_prefix("mesh_provenance_unavailable: ")
                .is_some_and(|reason| !reason.trim().is_empty())
        });
    if warnings_valid {
        for warning in &p.warnings {
            rows.push(row("Run warning", warning.clone(), RowTone::Warning));
        }
    } else {
        rows.push(row(
            "Run warning",
            "UNAVAILABLE — recorded warnings are not warnings this \
             workflow records; their text is not shown as fact.",
            RowTone::Warning,
        ));
    }
    rows
}

/// Hash shortened for display, saying so when it is shortened; the
/// full hash stays in the record itself.
fn display_hash(hash: &str) -> String {
    if hash.chars().count() > 16 {
        format!("{} (truncated for display)", short_hash(hash))
    } else {
        hash.to_string()
    }
}

/// Caller-supplied identity field, or explicit UNAVAILABLE when the
/// record carries none; identity is never invented for display.
fn identity_text(value: Option<&str>) -> String {
    value
        .map(str::to_string)
        .unwrap_or_else(|| "UNAVAILABLE — not recorded; not invented".to_string())
}

/// Mesh-provenance rows (PLAN_12H §10.1) from the
/// [`MeshProvenance`](blackbird_structures::mesh_provenance::MeshProvenance)
/// record embedded in loaded workflow results or in a mesh-study level.
/// `None` (nothing loaded, or a legacy report written before mesh
/// provenance was recorded) is a single UNAVAILABLE row, never assumed.
/// Identity fields the record does not carry render UNAVAILABLE, a
/// physical group or boundary element whose CAD-face association is
/// `Unavailable` says so explicitly and is never relabelled with a
/// guessed face, and boundary elements are summarised by count, not
/// listed one by one.
///
/// The producer (`mesh_provenance::MeshProvenance::from_mesh`)
/// refuses a blank supplied identity string and an empty mesh, and
/// derives every count from the mesh itself: kind counts cover only
/// kinds present (non-blank known kind names, counts at least 1,
/// summing to the element total), physical groups are unique by
/// name with at least one element each and no more boundary than
/// total elements, group element counts plus the untagged count
/// sum to the element total, node/element set names are unique
/// (map keys), and boundary elements are exactly the Tri3/Quad4
/// elements (unique ids, count matching the tri3+quad4 kind
/// counts, each naming a recorded physical group or none, with
/// per-group boundary counts summing to at most the boundary
/// total). A recorded record breaking those invariants — a
/// hand-edited or corrupted file — renders each affected row
/// UNAVAILABLE with a warning tone and no counts as fact, while
/// unaffected rows still render. Two producer non-guarantees are
/// deliberately not guarded: a physical group name may be blank
/// (an element tagged `Some("")` forms such a group), and a named
/// set's count may exceed the node/element total or its name be
/// blank (set membership is not re-derived here). When the kind
/// counts themselves are inconsistent the boundary row is also
/// UNAVAILABLE, since its count cannot be reconciled against
/// them. Sums are saturating so hand-edited huge counts cannot
/// overflow.
pub fn mesh_provenance_rows(
    provenance: Option<&blackbird_structures::mesh_provenance::MeshProvenance>,
) -> Vec<DisplayRow> {
    let Some(p) = provenance else {
        return vec![row(
            "Mesh provenance",
            "UNAVAILABLE — no mesh-provenance record for this mesh (nothing \
             loaded, or a legacy report written before mesh provenance was \
             recorded); geometry-to-mesh association not assumed.",
            RowTone::Warning,
        )];
    };
    let kinds_valid = !p.element_counts_by_kind.is_empty()
        && p.element_counts_by_kind.iter().all(|(kind, count)| {
            *count > 0
                && matches!(
                    kind.as_str(),
                    "bar2" | "beam2" | "tri3" | "tri6" | "quad4" | "tet4" | "tet10" | "hex8"
                )
        })
        && p.element_counts_by_kind
            .values()
            .fold(0_usize, |sum, count| sum.saturating_add(*count))
            == p.element_count;
    let group_names: BTreeSet<&str> = p
        .physical_groups
        .iter()
        .map(|group| group.name.as_str())
        .collect();
    let groups_reconcile = p
        .physical_groups
        .iter()
        .fold(0_usize, |sum, group| {
            sum.saturating_add(group.element_count)
        })
        .saturating_add(p.untagged_element_count)
        == p.element_count;
    let groups_valid = groups_reconcile
        && group_names.len() == p.physical_groups.len()
        && p.physical_groups.iter().all(|group| {
            group.element_count > 0 && group.boundary_element_count <= group.element_count
        });
    let duplicate_set_names =
        |sets: &[blackbird_structures::mesh_provenance::NamedSetProvenance]| {
            let mut seen = BTreeSet::new();
            sets.iter().any(|set| !seen.insert(set.name.as_str()))
        };
    let boundary_kind_count = ["tri3", "tri6", "quad4"].iter().fold(0_usize, |sum, kind| {
        sum.saturating_add(p.element_counts_by_kind.get(*kind).copied().unwrap_or(0))
    });
    let group_boundary_sum = p.physical_groups.iter().fold(0_usize, |sum, group| {
        sum.saturating_add(group.boundary_element_count)
    });
    let mut boundary_ids = BTreeSet::new();
    let boundary_valid = kinds_valid
        && !p
            .boundary_elements
            .iter()
            .any(|boundary| !boundary_ids.insert(boundary.element_id))
        && p.boundary_elements
            .iter()
            .all(|boundary| {
                matches!(
                    boundary.kind,
                    ElementKind::Tri3 | ElementKind::Tri6 | ElementKind::Quad4
                )
            })
        && p.boundary_elements.len() == boundary_kind_count
        && group_boundary_sum <= p.boundary_elements.len()
        && p.boundary_elements
            .iter()
            .all(|boundary| match &boundary.physical_group {
                None => true,
                Some(name) => group_names.contains(name.as_str()),
            });
    // A supplied-but-blank identity identifies nothing (the
    // producer refuses it); `None` is nothing recorded and keeps
    // its existing text and tone.
    let identity_row = |label: &str, value: Option<&str>| match value {
        Some(value) if value.trim().is_empty() => row(
            label,
            "UNAVAILABLE — recorded identity is blank; it identifies \
             nothing and is not assumed.",
            RowTone::Warning,
        ),
        _ => row(label, identity_text(value), RowTone::Neutral),
    };
    let named_sets = |sets: &[blackbird_structures::mesh_provenance::NamedSetProvenance]| {
        if sets.is_empty() {
            "none recorded".to_string()
        } else {
            sets.iter()
                .map(|set| format!("{}: {}", set.name, set.count))
                .collect::<Vec<_>>()
                .join(", ")
        }
    };
    let mut rows = vec![
        row(
            "Schema",
            if p.schema == MESH_PROVENANCE_SCHEMA {
                p.schema.clone()
            } else {
                format!(
                    "{} (unsupported schema; this build reads {MESH_PROVENANCE_SCHEMA})",
                    p.schema
                )
            },
            if p.schema == MESH_PROVENANCE_SCHEMA {
                RowTone::Neutral
            } else {
                RowTone::Warning
            },
        ),
        identity_row("Source part", p.source_part_id.as_deref()),
        identity_row("Geometry revision", p.geometry_revision.as_deref()),
        match p.geometry_hash.as_deref() {
            Some(hash) if hash.trim().is_empty() => row(
                "Geometry hash",
                "UNAVAILABLE — recorded hash is blank; identity/freshness \
                 cannot be checked from it.",
                RowTone::Warning,
            ),
            Some(hash) => row("Geometry hash", display_hash(hash), RowTone::Neutral),
            None => row(
                "Geometry hash",
                "UNAVAILABLE — not recorded; not invented",
                RowTone::Neutral,
            ),
        },
        identity_row("Mesh revision", p.mesh_revision.as_deref()),
        if p.mesh_hash.trim().is_empty() {
            row(
                "Mesh hash",
                "UNAVAILABLE — recorded hash is blank; identity/freshness \
                 cannot be checked from it.",
                RowTone::Warning,
            )
        } else {
            row("Mesh hash", display_hash(&p.mesh_hash), RowTone::Neutral)
        },
        if p.node_count == 0 || p.element_count == 0 {
            row(
                "Mesh",
                "UNAVAILABLE — recorded node or element count is zero; \
                 the producer refuses provenance for an empty mesh, so \
                 this record is inconsistent and its counts are not \
                 shown as fact.",
                RowTone::Warning,
            )
        } else {
            row(
                "Mesh",
                format!("{} nodes, {} elements", p.node_count, p.element_count),
                RowTone::Neutral,
            )
        },
        if kinds_valid {
            row(
                "Elements by kind",
                p.element_counts_by_kind
                    .iter()
                    .map(|(kind, count)| format!("{kind}: {count}"))
                    .collect::<Vec<_>>()
                    .join(", "),
                RowTone::Neutral,
            )
        } else {
            row(
                "Elements by kind",
                "UNAVAILABLE — recorded element counts by kind do not \
                 reconcile with the recorded element total (the kind \
                 map is empty, a kind count is zero, a kind name is \
                 blank or not a known element kind, or the kind \
                 counts do not sum to the element total); inconsistent \
                 record, kind breakdown not shown.",
                RowTone::Warning,
            )
        },
        if groups_valid {
            row(
                "Physical groups",
                if p.physical_groups.is_empty() {
                    "none recorded — no element traces to a physical group or CAD face".to_string()
                } else {
                    format!("{} recorded", p.physical_groups.len())
                },
                if p.physical_groups.is_empty() && p.element_count > 0 {
                    RowTone::Warning
                } else {
                    RowTone::Neutral
                },
            )
        } else {
            row(
                "Physical groups",
                "UNAVAILABLE — recorded physical groups are inconsistent \
                 (duplicate group names, a group with no elements, a \
                 group with more boundary than total elements, or \
                 group element counts plus the untagged count not \
                 summing to the element total); per-group counts not \
                 shown as fact.",
                RowTone::Warning,
            )
        },
    ];
    if groups_valid {
        for group in &p.physical_groups {
            let (cad_face, tone) = match group.cad_face {
                CadFaceAssociation::Known { kernel_face_id } => (
                    format!("CAD face Known, kernel face id {kernel_face_id}"),
                    RowTone::Neutral,
                ),
                CadFaceAssociation::Unavailable => (
                    "CAD-face association UNAVAILABLE — not recorded, never \
                     relabelled or guessed"
                        .to_string(),
                    RowTone::Warning,
                ),
            };
            rows.push(row(
                format!("Physical group · {}", group.name),
                format!(
                    "{} elements, {} boundary elements, {cad_face}",
                    group.element_count, group.boundary_element_count
                ),
                tone,
            ));
        }
    } else if !p.physical_groups.is_empty() {
        rows.push(row(
            "Physical group details",
            "UNAVAILABLE — per-group element/boundary counts and \
             CAD-face associations are not shown; the recorded \
             physical groups are inconsistent (see above).",
            RowTone::Warning,
        ));
    }
    // The untagged share is shown only when it reconciles with
    // the group counts and element total; a group inconsistency
    // that still reconciles (e.g. duplicate names) does not by
    // itself make the untagged count impossible.
    rows.push(if groups_reconcile {
        row(
            "Untagged elements",
            format!(
                "{} of {} elements carry no physical tag; they trace to no \
                 group and no CAD face",
                p.untagged_element_count, p.element_count
            ),
            if p.untagged_element_count > 0 {
                RowTone::Warning
            } else {
                RowTone::Ok
            },
        )
    } else {
        row(
            "Untagged elements",
            "UNAVAILABLE — recorded untagged count does not reconcile \
             with the recorded physical-group counts and element \
             total; inconsistent record, untagged share not shown.",
            RowTone::Warning,
        )
    });
    for (label, sets) in [
        ("Node sets", &p.node_sets),
        ("Element sets", &p.element_sets),
    ] {
        rows.push(if duplicate_set_names(sets) {
            row(
                label,
                "UNAVAILABLE — recorded set names are duplicated; the \
                 producer records each set once, so this record is \
                 inconsistent and its set counts are not shown.",
                RowTone::Warning,
            )
        } else {
            row(label, named_sets(sets), RowTone::Neutral)
        });
    }
    if boundary_valid {
        let boundary_known = p
            .boundary_elements
            .iter()
            .filter(|b| matches!(b.cad_face, CadFaceAssociation::Known { .. }))
            .count();
        let boundary_unavailable = p.boundary_elements.len() - boundary_known;
        rows.push(row(
            "Boundary elements",
            if p.boundary_elements.is_empty() {
                "0 boundary elements recorded; none trace to a CAD face".to_string()
            } else {
                format!(
                    "{} boundary elements: {boundary_known} trace to a Known CAD \
                     face, {boundary_unavailable} with CAD-face association \
                     UNAVAILABLE (not relabelled or guessed); individual \
                     boundary elements not listed",
                    p.boundary_elements.len()
                )
            },
            if boundary_unavailable > 0 {
                RowTone::Warning
            } else {
                RowTone::Neutral
            },
        ));
    } else {
        rows.push(row(
            "Boundary elements",
            "UNAVAILABLE — recorded boundary elements are inconsistent \
             (duplicate element ids, a boundary element that is not \
             Tri3/Quad4, a boundary count not matching the recorded \
             tri3+quad4 kind counts or kind counts that are \
             themselves inconsistent, per-group boundary counts \
             exceeding the boundary total, or a boundary element \
             naming a physical group that is not recorded); \
             boundary trace not shown as fact.",
            RowTone::Warning,
        ));
    }
    rows
}

/// Element-volume row: signed Tet4/Hex8 volume statistics and totals.
/// Nothing measured (zero count, no statistics, zero totals) is
/// UNAVAILABLE with a neutral tone; statistics or totals that cannot
/// describe the recorded count (missing/non-finite values, `min > max`,
/// a mean outside `[min, max]`, a negative positive-total, or a signed
/// total above the positive total — impossible, since the positive
/// total sums only the positive signed volumes) are UNAVAILABLE with a
/// warning tone, and no number is rendered. A rendered row warns when
/// the minimum signed volume is at or below the structures degenerate
/// measure eps (inverted/degenerate) or when the signed total is below
/// the positive total, which happens exactly when negative-volume
/// elements contribute; no other positive threshold is invented, since
/// volume magnitude scales with element size.
fn element_volume_row(q: &MeshQualityReport) -> DisplayRow {
    if q.volume_element_count == 0 {
        return if q.min_element_volume_m3.is_none()
            && q.max_element_volume_m3.is_none()
            && q.mean_element_volume_m3.is_none()
            && q.total_signed_volume_m3 == 0.0
            && q.total_positive_volume_m3 == 0.0
        {
            row(
                "Element volume",
                "UNAVAILABLE — no Tet4/Hex8 volume elements measured \
                 (none present, or all excluded as malformed/non-finite); \
                 not assumed good.",
                RowTone::Neutral,
            )
        } else {
            row(
                "Element volume",
                "UNAVAILABLE — volume statistics or totals are recorded \
                 but the measured volume-element count is 0; inconsistent \
                 report, not assumed good.",
                RowTone::Warning,
            )
        };
    }
    let (Some(min), Some(max), Some(mean)) = (
        q.min_element_volume_m3,
        q.max_element_volume_m3,
        q.mean_element_volume_m3,
    ) else {
        return row(
            "Element volume",
            "UNAVAILABLE — volume elements were measured but the \
             min/max/mean signed-volume statistics are incomplete; \
             inconsistent report, not assumed good.",
            RowTone::Warning,
        );
    };
    if !min.is_finite()
        || !max.is_finite()
        || !mean.is_finite()
        || !q.total_signed_volume_m3.is_finite()
        || !q.total_positive_volume_m3.is_finite()
        || min > max
        || mean < min
        || mean > max
        || q.total_positive_volume_m3 < 0.0
        || q.total_signed_volume_m3 > q.total_positive_volume_m3
    {
        return row(
            "Element volume",
            "UNAVAILABLE — recorded signed-volume statistics or totals \
             are non-finite or inconsistent (min above max, mean outside \
             [min, max], or totals that cannot come from signed element \
             volumes); not assumed good.",
            RowTone::Warning,
        );
    }
    let mut warnings = String::new();
    if min <= MESH_QUALITY_DEGENERATE_MEASURE_EPS {
        warnings.push_str(
            "; WARNING: minimum signed volume <= 1e-15 m^3 indicates an \
             inverted/degenerate volume element",
        );
    }
    if q.total_signed_volume_m3 < q.total_positive_volume_m3 {
        warnings.push_str(
            "; WARNING: total signed volume is below total positive \
             volume, so negative-volume (inverted) elements contribute",
        );
    }
    row(
        "Element volume",
        format!(
            "min {min:.4e} m^3, max {max:.4e} m^3, mean {mean:.4e} m^3 \
             ({} Tet4/Hex8 volume elements measured; signed volumes — \
             Tet4 signed volume, Hex8 5-tet approximate signed volume, \
             negative is inverted; total signed {:.4e} m^3, total \
             positive {:.4e} m^3){warnings}",
            q.volume_element_count, q.total_signed_volume_m3, q.total_positive_volume_m3
        ),
        if warnings.is_empty() {
            RowTone::Neutral
        } else {
            RowTone::Warning
        },
    )
}

/// Surface-area row: Tri3/Quad4 area statistics. Areas are magnitudes
/// (Tri3 area, Quad4 diagonal-cross area), so a negative statistic is
/// inconsistent. Nothing measured is UNAVAILABLE with a neutral tone;
/// missing/non-finite/negative statistics, `min > max`, or a mean
/// outside `[min, max]` are UNAVAILABLE with a warning tone, and no
/// number is rendered. A rendered row warns when the minimum area is
/// at or below the structures degenerate measure eps.
fn surface_area_row(q: &MeshQualityReport) -> DisplayRow {
    if q.surface_element_count == 0 {
        return if q.min_surface_area_m2.is_none()
            && q.max_surface_area_m2.is_none()
            && q.mean_surface_area_m2.is_none()
        {
            row(
                "Surface area",
                "UNAVAILABLE — no Tri3/Quad4 surface elements measured \
                 (none present, or all excluded as malformed/non-finite); \
                 not assumed good.",
                RowTone::Neutral,
            )
        } else {
            row(
                "Surface area",
                "UNAVAILABLE — surface-area statistics are recorded but \
                 the measured surface-element count is 0; inconsistent \
                 report, not assumed good.",
                RowTone::Warning,
            )
        };
    }
    let (Some(min), Some(max), Some(mean)) = (
        q.min_surface_area_m2,
        q.max_surface_area_m2,
        q.mean_surface_area_m2,
    ) else {
        return row(
            "Surface area",
            "UNAVAILABLE — surface elements were measured but the \
             min/max/mean area statistics are incomplete; inconsistent \
             report, not assumed good.",
            RowTone::Warning,
        );
    };
    if !min.is_finite()
        || !max.is_finite()
        || !mean.is_finite()
        || min < 0.0
        || min > max
        || mean < min
        || mean > max
    {
        return row(
            "Surface area",
            "UNAVAILABLE — recorded surface-area statistics are \
             non-finite or inconsistent (negative area, min above max, \
             or mean outside [min, max]); not assumed good.",
            RowTone::Warning,
        );
    }
    let degenerate = min <= MESH_QUALITY_DEGENERATE_MEASURE_EPS;
    row(
        "Surface area",
        format!(
            "min {min:.4e} m^2, max {max:.4e} m^2, mean {mean:.4e} m^2 \
             ({} Tri3/Quad4 surface elements measured; area magnitudes \
             — Tri3 area, Quad4 diagonal-cross area){}",
            q.surface_element_count,
            if degenerate {
                "; WARNING: minimum area <= 1e-15 m^2 indicates a \
                 degenerate surface element"
            } else {
                ""
            }
        ),
        if degenerate {
            RowTone::Warning
        } else {
            RowTone::Neutral
        },
    )
}

/// Aspect-ratio row: longest/shortest-edge statistics, so every
/// measured ratio is at least 1. Nothing measured (zero count, no
/// statistics, no poor elements) is UNAVAILABLE with a neutral tone;
/// statistics that cannot describe the recorded counts
/// (missing/non-finite values, a minimum below 1, `min > max`, a mean
/// outside `[min, max]`, or more poor elements than measured) are
/// UNAVAILABLE with a warning tone, and no number is rendered. A
/// rendered row warns when any measured element is above the warn
/// threshold.
fn aspect_ratio_row(q: &MeshQualityReport) -> DisplayRow {
    if q.aspect_measured_count == 0 {
        return if q.aspect_ratio_min.is_none()
            && q.aspect_ratio_max.is_none()
            && q.aspect_ratio_mean.is_none()
            && q.poor_aspect_count == 0
        {
            row(
                "Aspect ratio",
                "UNAVAILABLE — no elements contributed an aspect ratio \
                 (none present, or all excluded as malformed/non-finite); \
                 not assumed good.",
                RowTone::Neutral,
            )
        } else {
            row(
                "Aspect ratio",
                "UNAVAILABLE — aspect-ratio statistics or poor-element \
                 counts are recorded but the measured count is 0; \
                 inconsistent report, not assumed good.",
                RowTone::Warning,
            )
        };
    }
    let (Some(min), Some(max), Some(mean)) =
        (q.aspect_ratio_min, q.aspect_ratio_max, q.aspect_ratio_mean)
    else {
        return row(
            "Aspect ratio",
            "UNAVAILABLE — elements were measured but the \
             min/max/mean aspect-ratio statistics are incomplete; \
             inconsistent report, not assumed good.",
            RowTone::Warning,
        );
    };
    if !min.is_finite()
        || !max.is_finite()
        || !mean.is_finite()
        || min < 1.0
        || min > max
        || mean < min
        || mean > max
        || q.poor_aspect_count > q.aspect_measured_count
    {
        return row(
            "Aspect ratio",
            "UNAVAILABLE — recorded aspect-ratio statistics are \
             non-finite or inconsistent (minimum below 1, min above \
             max, mean outside [min, max], or more poor elements \
             than measured); not assumed good.",
            RowTone::Warning,
        );
    }
    row(
        "Aspect ratio",
        format!(
            "min {min:.2}, mean {mean:.2}, max {max:.2}{} \
             ({} measured, {} above the warn threshold; \
             longest/shortest edge, so 1 is equal-edged)",
            q.worst_aspect_element_id
                .map(|id| format!(" on element {id}"))
                .unwrap_or_else(|| ", element id unavailable".to_string()),
            q.aspect_measured_count,
            q.poor_aspect_count
        ),
        if q.poor_aspect_count > 0 {
            RowTone::Warning
        } else {
            RowTone::Neutral
        },
    )
}

/// Mesh-quality rows (PLAN_12H §10.2) from a structures
/// [`MeshQualityReport`] — embedded in a mesh-study level, or computed
/// once from the solved mesh embedded in loaded workflow results.
/// `None` (no report: nothing loaded, or a legacy mesh-study report
/// written before quality was recorded) is UNAVAILABLE, never assumed
/// good. Optional metrics that are `None` in the report are marked
/// unavailable with the reason the report's definitions imply; no
/// number is fabricated. Element-volume and surface-area statistics
/// follow the characteristic size they relate to. Report warnings
/// pass through verbatim.
pub fn mesh_quality_rows(report: Option<&MeshQualityReport>) -> Vec<DisplayRow> {
    let Some(q) = report else {
        return vec![row(
            "Mesh quality",
            "UNAVAILABLE — no mesh-quality report for this mesh (nothing loaded, \
             or a legacy report written before quality was recorded); not assumed good.",
            RowTone::Warning,
        )];
    };
    // The producer increments exactly one element_counts_by_kind
    // entry per element, under a non-blank snake-case kind name and
    // only ever upward from zero, so every recorded kind count is
    // at least 1 and the kind counts sum to the element total (an
    // empty map reconciles only with zero elements). A breakdown
    // that does not reconcile is inconsistent and is never rendered
    // as fact; the node/element totals are stated only as recorded.
    // Counts are integers, so no NaN/Inf can appear here.
    let kind_count_sum = q
        .element_counts_by_kind
        .values()
        .fold(0_usize, |sum, count| sum.saturating_add(*count));
    let kinds_reconcile = kind_count_sum == q.element_count
        && q.element_counts_by_kind
            .iter()
            .all(|(kind, count)| *count > 0 && !kind.trim().is_empty());
    let mut rows = vec![if kinds_reconcile {
        let kinds = if q.element_counts_by_kind.is_empty() {
            "no elements by kind reported".to_string()
        } else {
            q.element_counts_by_kind
                .iter()
                .map(|(kind, count)| format!("{kind}: {count}"))
                .collect::<Vec<_>>()
                .join(", ")
        };
        row(
            "Mesh",
            format!(
                "{} nodes, {} elements ({kinds})",
                q.node_count, q.element_count
            ),
            RowTone::Neutral,
        )
    } else {
        row(
            "Mesh",
            format!(
                "UNAVAILABLE — recorded element counts by kind do not \
                 reconcile with the recorded element total ({} nodes, {} \
                 elements recorded; a kind count is zero, a kind name is \
                 blank, or the kind counts do not sum to the element \
                 total); inconsistent report, kind breakdown not shown, \
                 not assumed good.",
                q.node_count, q.element_count
            ),
            RowTone::Warning,
        )
    }];
    rows.push(match q.characteristic_size_m {
        // The producer sets h only from a positive total volume over
        // a positive volume-element count, so a recorded h that is
        // non-finite, non-positive, or has no volume elements behind
        // it is inconsistent and is never rendered as a size. `None`
        // stays neutral: it also covers volume elements whose signed
        // volumes are all non-positive.
        Some(h) if h.is_finite() && h > 0.0 && q.volume_element_count > 0 => row(
            "Characteristic size h",
            format!(
                "{:.4} mm ({h:.3e} m) — global isotropic approximation: positive \
                 volume spread evenly over the {} volume elements; says nothing \
                 about local grading, anisotropy, or boundary-layer spacing.",
                h * 1e3,
                q.volume_element_count
            ),
            RowTone::Neutral,
        ),
        Some(_) => row(
            "Characteristic size h",
            "UNAVAILABLE — a characteristic size is recorded but it is \
             non-finite or non-positive, or no volume elements were \
             measured behind it; inconsistent report, not assumed good.",
            RowTone::Warning,
        ),
        None => row(
            "Characteristic size h",
            "unavailable — no positive-volume elements measured.",
            RowTone::Neutral,
        ),
    });
    rows.push(element_volume_row(q));
    rows.push(surface_area_row(q));
    rows.push(aspect_ratio_row(q));
    rows.push(match q.tet_quality_min {
        // Mean-ratio q for a positive-volume tet lies in (0, 1], the
        // mean in [min, 1], and poor elements are a subset of the
        // measured ones; a recorded minimum/counts outside that
        // cannot describe the measured tets and are never rendered.
        // A mean outside [min, 1] (or non-finite) is filtered to
        // "unavailable", as in the neighbouring quality rows.
        Some(min_q)
            if min_q.is_finite()
                && min_q > 0.0
                && min_q <= 1.0
                && q.tet_quality_measured_count > 0
                && q.poor_tet_quality_count <= q.tet_quality_measured_count =>
        {
            row(
                "Tet4 mean-ratio q",
                format!(
                    "min {min_q:.4}{}, mean {} ({} positive-volume tets measured, \
                     {} below the warn threshold; q = 1 is equilateral)",
                    q.worst_tet_id
                        .map(|id| format!(" on element {id}"))
                        .unwrap_or_else(|| ", element id unavailable".to_string()),
                    q.tet_quality_mean
                        .filter(|mean| { mean.is_finite() && *mean >= min_q && *mean <= 1.0 })
                        .map(|mean| format!("{mean:.4}"))
                        .unwrap_or_else(|| "unavailable".to_string()),
                    q.tet_quality_measured_count,
                    q.poor_tet_quality_count
                ),
                if q.poor_tet_quality_count > 0 {
                    RowTone::Warning
                } else {
                    RowTone::Neutral
                },
            )
        }
        Some(_) => row(
            "Tet4 mean-ratio q",
            "UNAVAILABLE — recorded Tet4 mean-ratio q statistics are \
             non-finite or inconsistent (minimum outside (0, 1], no \
             measured tets behind it, or more poor elements than \
             measured); not assumed good.",
            RowTone::Warning,
        ),
        // No minimum but measured/poor counts or a mean recorded:
        // the producer records a minimum whenever it measures a tet,
        // so this is inconsistent, not the nothing-measured case.
        None if q.tet_quality_measured_count > 0
            || q.poor_tet_quality_count > 0
            || q.tet_quality_mean.is_some() =>
        {
            row(
                "Tet4 mean-ratio q",
                "UNAVAILABLE — Tet4 mean-ratio q counts or a mean are \
                 recorded but no minimum is; inconsistent report, not \
                 assumed good.",
                RowTone::Warning,
            )
        }
        None => row(
            "Tet4 mean-ratio q",
            "unavailable — no positive-volume Tet4 elements measured.",
            RowTone::Neutral,
        ),
    });
    rows.push(match q.hex8_scaled_jacobian_min {
        // Scaled Jacobian lies in [-1, 1], the mean in [min, 1], and
        // poor elements are a subset of the measured ones; a recorded
        // minimum/counts outside that cannot describe the measured
        // elements and are never rendered. A mean outside [min, 1]
        // (or non-finite) is filtered to "unavailable", as in the
        // neighbouring quality rows.
        Some(min_sj)
            if min_sj.is_finite()
                && (-1.0..=1.0).contains(&min_sj)
                && q.hex8_scaled_jacobian_measured_count > 0
                && q.poor_hex8_scaled_jacobian_count <= q.hex8_scaled_jacobian_measured_count =>
        {
            row(
                "Hex8 scaled Jacobian",
                format!(
                    "min {min_sj:.4}{}, mean {} ({} Hex8 elements measured, \
                     {} below the warn threshold; 1 is a perfect cube, \
                     negative is inverted)",
                    q.worst_hex8_scaled_jacobian_element_id
                        .map(|id| format!(" on element {id}"))
                        .unwrap_or_else(|| ", element id unavailable".to_string()),
                    q.hex8_scaled_jacobian_mean
                        .filter(|mean| { mean.is_finite() && *mean >= min_sj && *mean <= 1.0 })
                        .map(|mean| format!("{mean:.4}"))
                        .unwrap_or_else(|| "unavailable".to_string()),
                    q.hex8_scaled_jacobian_measured_count,
                    q.poor_hex8_scaled_jacobian_count
                ),
                if q.poor_hex8_scaled_jacobian_count > 0 {
                    RowTone::Warning
                } else {
                    RowTone::Neutral
                },
            )
        }
        Some(_) => row(
            "Hex8 scaled Jacobian",
            "UNAVAILABLE — recorded Hex8 scaled Jacobian statistics are \
             non-finite or inconsistent (minimum outside [-1, 1], no \
             measured elements behind it, or more poor elements than \
             measured); not assumed good.",
            RowTone::Warning,
        ),
        // No minimum but measured/poor counts or a mean recorded:
        // the producer records a minimum whenever it measures an
        // element, so this is inconsistent, not nothing-measured.
        None if q.hex8_scaled_jacobian_measured_count > 0
            || q.poor_hex8_scaled_jacobian_count > 0
            || q.hex8_scaled_jacobian_mean.is_some() =>
        {
            row(
                "Hex8 scaled Jacobian",
                "UNAVAILABLE — Hex8 scaled Jacobian counts or a mean are \
                 recorded but no minimum is; inconsistent report, not \
                 assumed good.",
                RowTone::Warning,
            )
        }
        None => row(
            "Hex8 scaled Jacobian",
            "UNAVAILABLE — no Hex8 elements measured for scaled Jacobian \
             (none present, all excluded as degenerate/non-finite, or a \
             legacy report written before it was recorded); not assumed good.",
            RowTone::Neutral,
        ),
    });
    rows.push(match q.tri_quality_min {
        // Mean-ratio q for a measured (non-degenerate) triangle lies
        // in (0, 1], the mean in [min, 1], and poor elements are a
        // subset of the measured ones; a recorded minimum/counts
        // outside that cannot describe the measured triangles and
        // are never rendered. A mean outside [min, 1] (or
        // non-finite) is filtered to "unavailable", as in the
        // neighbouring quality rows.
        Some(min_q)
            if min_q.is_finite()
                && min_q > 0.0
                && min_q <= 1.0
                && q.tri_quality_measured_count > 0
                && q.poor_tri_quality_count <= q.tri_quality_measured_count =>
        {
            row(
                "Tri3 mean-ratio q",
                format!(
                    "min {min_q:.4}{}, mean {} ({} Tri3 elements measured, \
                     {} below the warn threshold; q = 1 is equilateral)",
                    q.worst_tri_id
                        .map(|id| format!(" on element {id}"))
                        .unwrap_or_else(|| ", element id unavailable".to_string()),
                    q.tri_quality_mean
                        .filter(|mean| { mean.is_finite() && *mean >= min_q && *mean <= 1.0 })
                        .map(|mean| format!("{mean:.4}"))
                        .unwrap_or_else(|| "unavailable".to_string()),
                    q.tri_quality_measured_count,
                    q.poor_tri_quality_count
                ),
                if q.poor_tri_quality_count > 0 {
                    RowTone::Warning
                } else {
                    RowTone::Neutral
                },
            )
        }
        Some(_) => row(
            "Tri3 mean-ratio q",
            "UNAVAILABLE — recorded Tri3 mean-ratio q statistics are \
             non-finite or inconsistent (minimum outside (0, 1], no \
             measured elements behind it, or more poor elements than \
             measured); not assumed good.",
            RowTone::Warning,
        ),
        // No minimum but measured/poor counts or a mean recorded:
        // the producer records a minimum whenever it measures a
        // triangle, so this is inconsistent, not nothing-measured.
        None if q.tri_quality_measured_count > 0
            || q.poor_tri_quality_count > 0
            || q.tri_quality_mean.is_some() =>
        {
            row(
                "Tri3 mean-ratio q",
                "UNAVAILABLE — Tri3 mean-ratio q counts or a mean are \
                 recorded but no minimum is; inconsistent report, not \
                 assumed good.",
                RowTone::Warning,
            )
        }
        None => row(
            "Tri3 mean-ratio q",
            "UNAVAILABLE — no Tri3 elements measured for mean-ratio q \
             (none present, all excluded as degenerate/non-finite, or a \
             legacy report written before it was recorded); not assumed good.",
            RowTone::Neutral,
        ),
    });
    rows.push(match q.quad4_scaled_jacobian_min {
        // Scaled Jacobian lies in [-1, 1], the mean in [min, 1], and
        // poor elements are a subset of the measured ones; a recorded
        // minimum/counts outside that cannot describe the measured
        // elements and are never rendered. A mean outside [min, 1]
        // (or non-finite) is filtered to "unavailable", as in the
        // neighbouring quality rows.
        Some(min_sj)
            if min_sj.is_finite()
                && (-1.0..=1.0).contains(&min_sj)
                && q.quad4_scaled_jacobian_measured_count > 0
                && q.poor_quad4_scaled_jacobian_count <= q.quad4_scaled_jacobian_measured_count =>
        {
            row(
                "Quad4 scaled Jacobian",
                format!(
                    "min {min_sj:.4}{}, mean {} ({} Quad4 elements measured, \
                     {} below the warn threshold; 1 is a perfect square, \
                     negative is concave)",
                    q.worst_quad4_scaled_jacobian_element_id
                        .map(|id| format!(" on element {id}"))
                        .unwrap_or_else(|| ", element id unavailable".to_string()),
                    q.quad4_scaled_jacobian_mean
                        .filter(|mean| { mean.is_finite() && *mean >= min_sj && *mean <= 1.0 })
                        .map(|mean| format!("{mean:.4}"))
                        .unwrap_or_else(|| "unavailable".to_string()),
                    q.quad4_scaled_jacobian_measured_count,
                    q.poor_quad4_scaled_jacobian_count
                ),
                if q.poor_quad4_scaled_jacobian_count > 0 {
                    RowTone::Warning
                } else {
                    RowTone::Neutral
                },
            )
        }
        Some(_) => row(
            "Quad4 scaled Jacobian",
            "UNAVAILABLE — recorded Quad4 scaled Jacobian statistics are \
             non-finite or inconsistent (minimum outside [-1, 1], no \
             measured elements behind it, or more poor elements than \
             measured); not assumed good.",
            RowTone::Warning,
        ),
        // No minimum but measured/poor counts or a mean recorded:
        // the producer records a minimum whenever it measures an
        // element, so this is inconsistent, not nothing-measured.
        None if q.quad4_scaled_jacobian_measured_count > 0
            || q.poor_quad4_scaled_jacobian_count > 0
            || q.quad4_scaled_jacobian_mean.is_some() =>
        {
            row(
                "Quad4 scaled Jacobian",
                "UNAVAILABLE — Quad4 scaled Jacobian counts or a mean are \
                 recorded but no minimum is; inconsistent report, not \
                 assumed good.",
                RowTone::Warning,
            )
        }
        None => row(
            "Quad4 scaled Jacobian",
            "UNAVAILABLE — no Quad4 elements measured for scaled Jacobian \
             (none present, all excluded as degenerate/non-finite, or a \
             legacy report written before it was recorded); not assumed good.",
            RowTone::Neutral,
        ),
    });
    rows.push(match q.tri_skewness_max {
        // Skewness lies in [0, 1], the mean in [0, max], and poor
        // elements are a subset of the measured ones; a recorded
        // maximum/counts outside that cannot describe the measured
        // triangles and are never rendered. A mean outside [0, max]
        // (or non-finite) is filtered to "unavailable", as in the
        // neighbouring quality rows.
        Some(max_skew)
            if max_skew.is_finite()
                && (0.0..=1.0).contains(&max_skew)
                && q.tri_skewness_measured_count > 0
                && q.poor_tri_skewness_count <= q.tri_skewness_measured_count =>
        {
            row(
                "Tri3 skewness",
                format!(
                    "max {max_skew:.4}{}, mean {} ({} Tri3 elements measured, \
                     {} above the warn threshold; 0 is equilateral, 1 is degenerate)",
                    q.worst_tri_skewness_element_id
                        .map(|id| format!(" on element {id}"))
                        .unwrap_or_else(|| ", element id unavailable".to_string()),
                    q.tri_skewness_mean
                        .filter(|mean| { mean.is_finite() && *mean >= 0.0 && *mean <= max_skew })
                        .map(|mean| format!("{mean:.4}"))
                        .unwrap_or_else(|| "unavailable".to_string()),
                    q.tri_skewness_measured_count,
                    q.poor_tri_skewness_count
                ),
                if q.poor_tri_skewness_count > 0 {
                    RowTone::Warning
                } else {
                    RowTone::Neutral
                },
            )
        }
        Some(_) => row(
            "Tri3 skewness",
            "UNAVAILABLE — recorded Tri3 skewness statistics are \
             non-finite or inconsistent (maximum outside [0, 1], no \
             measured elements behind it, or more poor elements than \
             measured); not assumed good.",
            RowTone::Warning,
        ),
        // No maximum but measured/poor counts or a mean recorded:
        // the producer records a maximum whenever it measures a
        // triangle, so this is inconsistent, not nothing-measured.
        None if q.tri_skewness_measured_count > 0
            || q.poor_tri_skewness_count > 0
            || q.tri_skewness_mean.is_some() =>
        {
            row(
                "Tri3 skewness",
                "UNAVAILABLE — Tri3 skewness counts or a mean are \
                 recorded but no maximum is; inconsistent report, not \
                 assumed good.",
                RowTone::Warning,
            )
        }
        None => row(
            "Tri3 skewness",
            "UNAVAILABLE — no Tri3 elements measured for skewness \
             (none present, all excluded as degenerate/non-finite, or a \
             legacy report written before it was recorded); not assumed good.",
            RowTone::Neutral,
        ),
    });
    rows.push(match q.quad4_skewness_max {
        // Skewness lies in [0, 1], the mean in [0, max], and poor
        // elements are a subset of the measured ones; a recorded
        // maximum/counts outside that cannot describe the measured
        // elements and are never rendered. A mean outside [0, max]
        // (or non-finite) is filtered to "unavailable", as in the
        // neighbouring quality rows.
        Some(max_skew)
            if max_skew.is_finite()
                && (0.0..=1.0).contains(&max_skew)
                && q.quad4_skewness_measured_count > 0
                && q.poor_quad4_skewness_count <= q.quad4_skewness_measured_count =>
        {
            row(
                "Quad4 skewness",
                format!(
                    "max {max_skew:.4}{}, mean {} ({} Quad4 elements measured, \
                     {} above the warn threshold; 0 is a square, 1 is degenerate; \
                     concave corners read low — see Quad4 scaled Jacobian)",
                    q.worst_quad4_skewness_element_id
                        .map(|id| format!(" on element {id}"))
                        .unwrap_or_else(|| ", element id unavailable".to_string()),
                    q.quad4_skewness_mean
                        .filter(|mean| { mean.is_finite() && *mean >= 0.0 && *mean <= max_skew })
                        .map(|mean| format!("{mean:.4}"))
                        .unwrap_or_else(|| "unavailable".to_string()),
                    q.quad4_skewness_measured_count,
                    q.poor_quad4_skewness_count
                ),
                if q.poor_quad4_skewness_count > 0 {
                    RowTone::Warning
                } else {
                    RowTone::Neutral
                },
            )
        }
        Some(_) => row(
            "Quad4 skewness",
            "UNAVAILABLE — recorded Quad4 skewness statistics are \
             non-finite or inconsistent (maximum outside [0, 1], no \
             measured elements behind it, or more poor elements than \
             measured); not assumed good.",
            RowTone::Warning,
        ),
        // No maximum but measured/poor counts or a mean recorded:
        // the producer records a maximum whenever it measures an
        // element, so this is inconsistent, not nothing-measured.
        None if q.quad4_skewness_measured_count > 0
            || q.poor_quad4_skewness_count > 0
            || q.quad4_skewness_mean.is_some() =>
        {
            row(
                "Quad4 skewness",
                "UNAVAILABLE — Quad4 skewness counts or a mean are \
                 recorded but no maximum is; inconsistent report, not \
                 assumed good.",
                RowTone::Warning,
            )
        }
        None => row(
            "Quad4 skewness",
            "UNAVAILABLE — no Quad4 elements measured for skewness \
             (none present, all excluded as degenerate/non-finite, or a \
             legacy report written before it was recorded); not assumed good.",
            RowTone::Neutral,
        ),
    });
    rows.push(match (q.min_line_length_m, q.max_line_length_m) {
        // Lengths are magnitudes, so a recorded minimum/maximum
        // renders only with measured elements behind it and
        // 0 <= min <= max; the mean must additionally lie in
        // [min, max] to render, else it is filtered to
        // "unavailable", as in the neighbouring quality rows.
        // Anything else recorded (partial, non-finite, negative, or
        // max below min statistics, measured elements with no
        // lengths, or lengths with no measured elements) is
        // inconsistent and never rendered as a number.
        (Some(min_len), Some(max_len))
            if q.line_element_count > 0
                && min_len.is_finite()
                && max_len.is_finite()
                && min_len >= 0.0
                && max_len >= min_len =>
        {
            row(
                "Line elements (Bar2/Beam2)",
                format!(
                    "min {min_len:.4e} m{}, max {max_len:.4e} m{}, mean {} \
                     ({} Bar2/Beam2 elements measured; length alone says \
                     nothing about slenderness or buckling without \
                     cross-section){}",
                    q.shortest_line_element_id
                        .map(|id| format!(" on element {id}"))
                        .unwrap_or_else(|| ", element id unavailable".to_string()),
                    q.longest_line_element_id
                        .map(|id| format!(" on element {id}"))
                        .unwrap_or_else(|| ", element id unavailable".to_string()),
                    q.mean_line_length_m
                        .filter(|mean| { mean.is_finite() && *mean >= min_len && *mean <= max_len })
                        .map(|mean| format!("{mean:.4e} m"))
                        .unwrap_or_else(|| "unavailable".to_string()),
                    q.line_element_count,
                    if min_len == 0.0 {
                        "; WARNING: degenerate zero-length line element present"
                    } else {
                        ""
                    }
                ),
                if min_len == 0.0 {
                    RowTone::Warning
                } else {
                    RowTone::Neutral
                },
            )
        }
        // Nothing recorded at all: the existing neutral text,
        // exactly like a legacy report written before line lengths
        // were recorded.
        (None, None) if q.mean_line_length_m.is_none() && q.line_element_count == 0 => row(
            "Line elements (Bar2/Beam2)",
            "UNAVAILABLE — no Bar2/Beam2 line elements measured for length \
             (none present, all excluded as malformed/non-finite, or a \
             legacy report written before it was recorded); not assumed good.",
            RowTone::Neutral,
        ),
        _ => row(
            "Line elements (Bar2/Beam2)",
            "UNAVAILABLE — recorded Bar2/Beam2 line-length statistics are \
             incomplete, non-finite, or inconsistent (partial lengths, a \
             negative length, max below min, measured elements with no \
             lengths, or lengths with no measured elements); not assumed good.",
            RowTone::Warning,
        ),
    });
    rows.push(
        // All-zero boundary fields are UNAVAILABLE with a neutral
        // tone, exactly like a legacy report written before coverage
        // was recorded (or a mesh with no volume elements): coverage
        // is never assumed complete. Recorded counts that are
        // inconsistent (covered above the boundary total, or
        // covered + uncovered not equalling it) are likewise never
        // rendered as a coverage figure, but warn, since something
        // was recorded and it does not reconcile. Non-manifold faces
        // alone (no boundary faces, none covered or uncovered) are
        // consistent and render. Counts are integers, so no NaN/Inf
        // can appear here.
        if (q.boundary_face_count > 0 || q.non_manifold_face_count > 0)
            && q.covered_boundary_face_count <= q.boundary_face_count
            && q.uncovered_boundary_face_count
                == q.boundary_face_count - q.covered_boundary_face_count
        {
            row(
                "Boundary-face coverage",
                format!(
                    "{}/{} boundary faces covered by surface elements, {} \
                     uncovered, {} non-manifold (exact node-set match \
                     only; no geometric tolerance)",
                    q.covered_boundary_face_count,
                    q.boundary_face_count,
                    q.uncovered_boundary_face_count,
                    q.non_manifold_face_count
                ),
                if q.uncovered_boundary_face_count > 0 || q.non_manifold_face_count > 0 {
                    RowTone::Warning
                } else {
                    RowTone::Neutral
                },
            )
        } else if q.boundary_face_count == 0
            && q.covered_boundary_face_count == 0
            && q.uncovered_boundary_face_count == 0
            && q.non_manifold_face_count == 0
        {
            row(
                "Boundary-face coverage",
                "UNAVAILABLE — no boundary-face coverage recorded (no volume \
                 elements, or a legacy report written before it was \
                 recorded); not assumed covered.",
                RowTone::Neutral,
            )
        } else {
            row(
                "Boundary-face coverage",
                "UNAVAILABLE — recorded boundary-face counts are \
                 inconsistent (covered faces above the boundary total, \
                 or covered plus uncovered not equalling it); not \
                 assumed covered.",
                RowTone::Warning,
            )
        },
    );
    rows.push(match q.tet4_jacobian_det_min {
        // A recorded minimum renders only when finite with measured
        // elements behind it; a non-finite minimum, a minimum with
        // no measured elements, or measured elements with no
        // minimum recorded are inconsistent and never rendered as a
        // number.
        Some(min_det) if min_det.is_finite() && q.tet4_jacobian_det_measured_count > 0 => row(
            "Tet4 Jacobian determinant",
            format!(
                "min {min_det:.4e} m^3{} ({} Tet4 elements measured; \
                 det(J) = 6 * signed volume, constant per element, \
                 negative is inverted; magnitude scales with element \
                 size, so no absolute positive threshold){}",
                q.worst_tet4_jacobian_det_element_id
                    .map(|id| format!(" on element {id}"))
                    .unwrap_or_else(|| ", element id unavailable".to_string()),
                q.tet4_jacobian_det_measured_count,
                if min_det <= MESH_QUALITY_DEGENERATE_MEASURE_EPS {
                    "; WARNING: determinant <= 1e-15 indicates an \
                     inverted/degenerate Tet4"
                } else {
                    ""
                }
            ),
            if min_det <= MESH_QUALITY_DEGENERATE_MEASURE_EPS {
                RowTone::Warning
            } else {
                RowTone::Neutral
            },
        ),
        Some(_) => row(
            "Tet4 Jacobian determinant",
            "UNAVAILABLE — recorded Tet4 Jacobian determinant minimum is \
             non-finite or has no measured elements behind it; \
             inconsistent report, not assumed good.",
            RowTone::Warning,
        ),
        // No minimum but measured elements recorded: the producer
        // records a minimum whenever it measures an element, so
        // this is inconsistent, not the nothing-measured case.
        None if q.tet4_jacobian_det_measured_count > 0 => row(
            "Tet4 Jacobian determinant",
            "UNAVAILABLE — Tet4 elements were measured for Jacobian \
             determinant but no minimum is recorded; inconsistent \
             report, not assumed good.",
            RowTone::Warning,
        ),
        None => row(
            "Tet4 Jacobian determinant",
            "UNAVAILABLE — no Tet4 elements measured for Jacobian \
             determinant (none present, all excluded as \
             malformed/non-finite, or a legacy report written before \
             it was recorded); not assumed good.",
            RowTone::Neutral,
        ),
    });
    rows.push(match q.hex8_jacobian_det_min {
        // A recorded minimum renders only when finite with measured
        // elements behind it; a non-finite minimum, a minimum with
        // no measured elements, or measured elements with no
        // minimum recorded are inconsistent and never rendered as a
        // number.
        Some(min_det) if min_det.is_finite() && q.hex8_jacobian_det_measured_count > 0 => row(
            "Hex8 Jacobian determinant (sampled)",
            format!(
                "min {min_det:.4e}{} ({} Hex8 elements measured; \
                 minimum sampled det(J) over 8 corners + 2x2x2 Gauss \
                 points, m^3 per unit natural volume; sampled only — \
                 positivity at the sample points does not prove \
                 positivity everywhere; magnitude scales with element \
                 size, so no absolute positive threshold){}",
                q.worst_hex8_jacobian_det_element_id
                    .map(|id| format!(" on element {id}"))
                    .unwrap_or_else(|| ", element id unavailable".to_string()),
                q.hex8_jacobian_det_measured_count,
                if min_det <= MESH_QUALITY_DEGENERATE_MEASURE_EPS {
                    "; WARNING: determinant <= 1e-15 indicates \
                     inverted/degenerate at the sample points"
                } else {
                    ""
                }
            ),
            if min_det <= MESH_QUALITY_DEGENERATE_MEASURE_EPS {
                RowTone::Warning
            } else {
                RowTone::Neutral
            },
        ),
        Some(_) => row(
            "Hex8 Jacobian determinant (sampled)",
            "UNAVAILABLE — recorded Hex8 Jacobian determinant minimum is \
             non-finite or has no measured elements behind it; \
             inconsistent report, not assumed good.",
            RowTone::Warning,
        ),
        // No minimum but measured elements recorded: the producer
        // records a minimum whenever it measures an element, so
        // this is inconsistent, not the nothing-measured case.
        None if q.hex8_jacobian_det_measured_count > 0 => row(
            "Hex8 Jacobian determinant (sampled)",
            "UNAVAILABLE — Hex8 elements were measured for Jacobian \
             determinant but no minimum is recorded; inconsistent \
             report, not assumed good.",
            RowTone::Warning,
        ),
        None => row(
            "Hex8 Jacobian determinant (sampled)",
            "UNAVAILABLE — no Hex8 elements measured for Jacobian \
             determinant (none present, all excluded as \
             malformed/non-finite, or a legacy report written before \
             it was recorded); not assumed good.",
            RowTone::Neutral,
        ),
    });
    // Each health count increments at most once per element in the
    // producer, so each is at most the element total; they may
    // overlap on the same element (an inverted element can also be
    // degenerate), so their sum is deliberately not guarded. A
    // count above the total is inconsistent and the health figures
    // are never rendered as fact.
    if q.degenerate_count > q.element_count
        || q.inverted_count > q.element_count
        || q.nonfinite_count > q.element_count
        || q.malformed_count > q.element_count
    {
        rows.push(row(
            "Element health",
            format!(
                "UNAVAILABLE — a recorded element-health count exceeds \
                 the recorded element total ({} elements recorded); \
                 inconsistent report, health counts not shown, not \
                 assumed healthy.",
                q.element_count
            ),
            RowTone::Warning,
        ));
    } else {
        let health_tone = if q.inverted_count > 0 || q.nonfinite_count > 0 || q.malformed_count > 0
        {
            RowTone::Error
        } else if q.degenerate_count > 0 {
            RowTone::Warning
        } else {
            RowTone::Ok
        };
        rows.push(row(
            "Element health",
            format!(
                "{} degenerate, {} inverted, {} nonfinite, {} malformed",
                q.degenerate_count, q.inverted_count, q.nonfinite_count, q.malformed_count
            ),
            health_tone,
        ));
    }
    // Per-group detail reconciles only when the named-group counts
    // plus the blank-tag count equal the tagged total, as every
    // report the structures code produces guarantees. A mismatch
    // (tagged elements recorded but an empty map and no blank tags:
    // a legacy report written before per-group counts existed, or
    // inconsistent counts) renders the detail UNAVAILABLE, never as
    // "no groups". Counts are integers, so no NaN/Inf can appear.
    let grouped_count = q
        .physical_group_element_counts
        .values()
        .fold(0_usize, |sum, count| sum.saturating_add(*count));
    let group_detail_recorded =
        grouped_count.saturating_add(q.blank_physical_tag_count) == q.physical_tagged_element_count;
    let mut group_detail = if !group_detail_recorded {
        "per-group counts UNAVAILABLE — per-group detail does not \
         reconcile with the tagged total (legacy report written \
         before per-group counts were recorded, or inconsistent \
         counts); not assumed to be no groups"
            .to_string()
    } else if q.physical_group_element_counts.is_empty() && q.blank_physical_tag_count == 0 {
        "per-group counts: none (no tagged elements)".to_string()
    } else {
        // Sorted by group name (BTreeMap order), capped at 8 named
        // groups; any remainder is named as "+N more groups", never
        // truncated silently.
        const MAX_GROUPS_LISTED: usize = 8;
        let mut parts: Vec<String> = q
            .physical_group_element_counts
            .iter()
            .take(MAX_GROUPS_LISTED)
            .map(|(name, count)| format!("{name}: {count}"))
            .collect();
        let unlisted = q
            .physical_group_element_counts
            .len()
            .saturating_sub(MAX_GROUPS_LISTED);
        if unlisted > 0 {
            parts.push(format!("+{unlisted} more groups (not listed)"));
        }
        if parts.is_empty() {
            "per-group counts: no named groups".to_string()
        } else {
            format!("per-group counts: {}", parts.join(", "))
        }
    };
    if q.blank_physical_tag_count > 0 {
        group_detail.push_str(&format!(
            "; WARNING: {} element(s) carry a blank (empty or \
             whitespace-only) physical tag — not a named group",
            q.blank_physical_tag_count
        ));
    }
    // The producer increments exactly one of the tagged/untagged
    // counts per element, so the two sum to the element total. A
    // mismatch is inconsistent: the tagged/untagged figures (and
    // the per-group detail built on them) are never rendered as
    // fact, so the whole row is UNAVAILABLE.
    if q.physical_tagged_element_count
        .saturating_add(q.untagged_element_count)
        != q.element_count
    {
        rows.push(row(
            "Physical groups",
            "UNAVAILABLE — recorded tagged and untagged element counts \
             do not reconcile with the recorded element total; \
             inconsistent report, physical-group figures not shown, \
             not assumed tagged or untagged.",
            RowTone::Warning,
        ));
    } else {
        rows.push(row(
            "Physical groups",
            format!(
                "{} of {} elements tagged, {} untagged; {} node sets, {} element sets; {}",
                q.physical_tagged_element_count,
                q.element_count,
                q.untagged_element_count,
                q.node_set_count,
                q.element_set_count,
                group_detail
            ),
            if (q.element_count > 0 && q.physical_tagged_element_count == 0)
                || q.blank_physical_tag_count > 0
                || !group_detail_recorded
            {
                RowTone::Warning
            } else {
                RowTone::Neutral
            },
        ));
    }
    // Unreferenced nodes: a recorded count above 0 always warns. A
    // recorded 0 is shown as the recorded value only when the
    // per-group detail reconciles (evidence this report carries the
    // current fields); when it does not, 0 is the legacy default and
    // cannot be distinguished from "not recorded", so it renders
    // UNAVAILABLE rather than proof that every node is referenced.
    // A count above the node total is inconsistent and likewise
    // never rendered as a fact.
    let unreferenced_row = if q.unreferenced_node_count > q.node_count {
        row(
            "Unreferenced nodes",
            format!(
                "UNAVAILABLE — recorded unreferenced count {} exceeds \
                 the node count {}; inconsistent counts, not assumed \
                 referenced or unreferenced",
                q.unreferenced_node_count, q.node_count
            ),
            RowTone::Warning,
        )
    } else if q.unreferenced_node_count > 0 {
        row(
            "Unreferenced nodes",
            format!(
                "{} of {} nodes are not referenced by any element \
                 (node-set membership alone does not count as an \
                 element reference); WARNING: unreferenced nodes present",
                q.unreferenced_node_count, q.node_count
            ),
            RowTone::Warning,
        )
    } else if group_detail_recorded {
        row(
            "Unreferenced nodes",
            format!(
                "0 of {} nodes unreferenced (recorded value; \
                 node-set membership alone does not count as an \
                 element reference)",
                q.node_count
            ),
            RowTone::Neutral,
        )
    } else {
        row(
            "Unreferenced nodes",
            "UNAVAILABLE — recorded as 0, but this report's \
             per-group detail does not reconcile (legacy report \
             or inconsistent counts), so 0 cannot be \
             distinguished from not recorded; not assumed that \
             every node is referenced",
            RowTone::Warning,
        )
    };
    rows.push(unreferenced_row);
    if q.warnings.is_empty() {
        rows.push(row(
            "Mesh warnings",
            "none reported by the quality report",
            RowTone::Ok,
        ));
    } else {
        for warning in &q.warnings {
            rows.push(row("Mesh warning", warning.clone(), RowTone::Warning));
        }
    }
    rows
}

/// One labelled peak as `"<MPa> MPa (<Pa> Pa) on element <id>, ..."`,
/// naming its singular regions, or that it is in no named one.
fn stress_peak_text(peak: &LabelledStressPeak) -> String {
    let regions = if peak.singular_region_labels.is_empty() {
        "in no named singular region".to_string()
    } else {
        format!(
            "in singular region(s): {}",
            peak.singular_region_labels.join(", ")
        )
    };
    format!(
        "{:.3} MPa ({:.3e} Pa) on element {}, {regions}",
        peak.von_mises_pa / 1e6,
        peak.von_mises_pa,
        peak.element_id
    )
}

/// Stress-singularity rows (PLAN_12H §10.5) from a structures
/// [`StressSingularitySummary`] computed once at results ingest.
/// `None` (nothing loaded) is UNAVAILABLE and assumes nothing about
/// the peak; `Some(Err(..))` names the labeller's refusal verbatim
/// and guesses no global maximum. In an `Ok` summary the global
/// maximum, the maximum away from named singular regions, and each
/// region's own peak are labelled separately; when no singular
/// regions could be named from the loaded results (see
/// [`singular_region_naming`]) the away-from-singular maximum is
/// UNAVAILABLE, never the global maximum relabelled, and the global
/// maximum must not be read as converged. The summary's averaging
/// note and note pass through verbatim.
///
/// The producer (`summarize_element_stress`) guarantees: quantity
/// `"elemental_von_mises_pa"` with elemental averaging and
/// non-blank notes; at least one element; the singular-element
/// count is the distinct union of the regions (zero exactly when
/// no regions were supplied, never above the element total, the
/// sum of region counts, or below any single region's count, and
/// each region names at least one element); every peak is a
/// finite, non-negative elemental value, the global maximum is at
/// least the away/region maxima (smallest element id on ties, so
/// an equal away/region peak never carries a smaller id, and a
/// global peak in no region is itself the away maximum); peak
/// region labels are a subsequence of the region labels in caller
/// order (empty for the away peak, containing its own label for a
/// region peak, and the same element id always carries the same
/// value and labels); and an away maximum exists exactly when
/// regions were supplied and some element lies outside them. A
/// recorded summary breaking those invariants — a hand-edited or
/// corrupted record — renders each affected row UNAVAILABLE with
/// a warning tone and no figures as fact, while unaffected rows
/// still render. Deliberately not guarded, because the producer
/// does not guarantee them: duplicate region labels (the caller
/// may supply two regions with one label, and a peak may then
/// list it twice), peak element ids against the element count
/// (ids are arbitrary, not a range), and the exact wording of
/// the notes beyond non-blank (they pass through verbatim).
pub fn stress_singularity_rows(
    summary: Option<&Result<StressSingularitySummary, String>>,
) -> Vec<DisplayRow> {
    let Some(summary) = summary else {
        return vec![row(
            "Stress singularity",
            "UNAVAILABLE — no stress-singularity summary (nothing loaded); \
             not assumed converged, singular, or away-from-singular.",
            RowTone::Warning,
        )];
    };
    let s = match summary {
        Ok(s) => s,
        Err(e) => {
            return vec![row(
                "Stress singularity",
                format!(
                    "stress-singularity summary could not be computed: {e}; \
                     global max not guessed."
                ),
                RowTone::Error,
            )];
        }
    };
    let region_labels: Vec<&str> = s
        .singular_regions
        .iter()
        .map(|region| region.label.as_str())
        .collect();
    // Peak labels in caller order: a subsequence of the region
    // labels, each non-blank.
    let labels_consistent = |peak: &LabelledStressPeak| {
        let mut rest = region_labels.iter();
        peak.singular_region_labels.iter().all(|label| {
            !label.trim().is_empty() && rest.any(|region_label| *region_label == label.as_str())
        })
    };
    let peak_consistent = |peak: &LabelledStressPeak| {
        peak.von_mises_pa.is_finite() && peak.von_mises_pa >= 0.0 && labels_consistent(peak)
    };
    // The same element id is the same peak everywhere it appears,
    // and an equal-valued peak never beats the global maximum's
    // smallest-id tie break.
    // A non-finite value is flagged on its own row only; it does
    // not by itself falsify the other peak's figure.
    let agrees_with_global = |peak: &LabelledStressPeak| {
        let ordering_ok = !peak.von_mises_pa.is_finite()
            || !s.global_max.von_mises_pa.is_finite()
            || (peak.von_mises_pa <= s.global_max.von_mises_pa
                && (peak.von_mises_pa != s.global_max.von_mises_pa
                    || peak.element_id >= s.global_max.element_id));
        let same_element_ok = peak.element_id != s.global_max.element_id
            || (peak.singular_region_labels == s.global_max.singular_region_labels
                && (!peak.von_mises_pa.is_finite()
                    || !s.global_max.von_mises_pa.is_finite()
                    || peak.von_mises_pa == s.global_max.von_mises_pa));
        ordering_ok && same_element_ok
    };
    let quantity_valid = s.quantity == "elemental_von_mises_pa"
        && s.averaging == AveragingPolicy::Elemental
        && !s.averaging_note.trim().is_empty();
    let region_count_sum = s.singular_regions.iter().fold(0_usize, |sum, region| {
        sum.saturating_add(region.element_count)
    });
    let counts_valid = s.element_count > 0
        && s.singular_element_count <= s.element_count
        && s.singular_regions.is_empty() == (s.singular_element_count == 0)
        && s.singular_element_count <= region_count_sum
        && s.singular_regions.iter().all(|region| {
            region.element_count >= 1
                && region.element_count <= s.element_count
                && region.element_count <= s.singular_element_count
        });
    // A global peak in no named region is itself the away
    // maximum, with the same element and value.
    let away_matches_unlabelled_global = !s.global_max.singular_region_labels.is_empty()
        || s.singular_regions.is_empty()
        || s.max_away_from_singular.as_ref().is_some_and(|away| {
            away.element_id == s.global_max.element_id
                && away.von_mises_pa == s.global_max.von_mises_pa
        });
    let global_valid = peak_consistent(&s.global_max)
        && away_matches_unlabelled_global
        && s.max_away_from_singular
            .as_ref()
            .is_none_or(&agrees_with_global)
        && s.singular_regions
            .iter()
            .all(|region| agrees_with_global(&region.max));
    let averaging = match s.averaging {
        AveragingPolicy::Elemental => "elemental, unaveraged",
        AveragingPolicy::NodalAveraged => "nodal-averaged",
    };
    let mut rows = vec![
        if quantity_valid {
            row(
                "Quantity / averaging",
                format!("{} — {averaging}; {}", s.quantity, s.averaging_note),
                RowTone::Neutral,
            )
        } else {
            row(
                "Quantity / averaging",
                "UNAVAILABLE — recorded quantity/averaging is inconsistent \
                 (the producer labels elemental von Mises stress in Pa, \
                 unaveraged, with a non-blank averaging note); the \
                 recorded quantity, averaging and note are not shown as \
                 fact.",
                RowTone::Warning,
            )
        },
        if counts_valid {
            row(
                "Elements",
                format!(
                    "{} elements, {} in named singular regions",
                    s.element_count, s.singular_element_count
                ),
                RowTone::Neutral,
            )
        } else {
            row(
                "Elements",
                "UNAVAILABLE — recorded element counts do not reconcile \
                 (the element total is zero, the singular-element count \
                 exceeds the element total or the sum of region counts, \
                 a region names no elements or more than the singular \
                 total, or regions and a zero singular count disagree); \
                 inconsistent record, counts not shown as fact.",
                RowTone::Warning,
            )
        },
        if global_valid {
            row(
                "Global max",
                stress_peak_text(&s.global_max),
                if s.global_max.singular_region_labels.is_empty() {
                    RowTone::Neutral
                } else {
                    RowTone::Warning
                },
            )
        } else {
            row(
                "Global max",
                "UNAVAILABLE — recorded global maximum is inconsistent \
                 (its value is non-finite or negative, its region labels \
                 do not match the recorded regions, an away/region peak \
                 exceeds it or beats its smallest-id tie break, the same \
                 element carries a different value or labels elsewhere, \
                 or an unlabelled global peak is not the away maximum); \
                 no peak figure is shown as fact and none is guessed.",
                RowTone::Warning,
            )
        },
    ];
    let away_expected =
        !s.singular_regions.is_empty() && s.singular_element_count < s.element_count;
    rows.push(match &s.max_away_from_singular {
        Some(away)
            if away_expected
                && peak_consistent(away)
                && away.singular_region_labels.is_empty()
                && agrees_with_global(away)
                && away_matches_unlabelled_global
                && s.singular_regions
                    .iter()
                    .all(|region| region.max.element_id != away.element_id) =>
        {
            row(
                "Max away from singular",
                stress_peak_text(away),
                RowTone::Neutral,
            )
        }
        Some(_) => row(
            "Max away from singular",
            "UNAVAILABLE — recorded away-from-singular maximum is \
             inconsistent (no away maximum can exist for the recorded \
             regions/counts, its value is non-finite or negative, it \
             carries singular-region labels, it exceeds the global \
             maximum or beats its smallest-id tie break, it is also a \
             region peak, or an unlabelled global peak is not this \
             maximum); no peak figure is shown as fact and the global \
             max must not be read as converged or away-from-singular.",
            RowTone::Warning,
        ),
        None if away_expected => row(
            "Max away from singular",
            "UNAVAILABLE — recorded summary is inconsistent: singular \
             regions were named and not every element is in one, so an \
             away-from-singular maximum must exist, but none is \
             recorded; it is not guessed and the global max must not \
             be read as converged or away-from-singular.",
            RowTone::Warning,
        ),
        None if s.singular_regions.is_empty() => row(
            "Max away from singular",
            "UNAVAILABLE — no singular regions could be named from the \
             loaded results (see region naming below), so the \
             away-from-singular maximum is not guessed; the global max \
             must not be read as converged or away-from-singular.",
            RowTone::Warning,
        ),
        None => row(
            "Max away from singular",
            "UNAVAILABLE — every element is in a named singular region, so \
             no away-from-singular maximum exists for this mesh; the global \
             max must not be read as converged or away-from-singular.",
            RowTone::Warning,
        ),
    });
    for region in &s.singular_regions {
        let region_valid = !region.label.trim().is_empty()
            && region.element_count >= 1
            && region.element_count <= s.element_count
            && region.element_count <= s.singular_element_count
            && peak_consistent(&region.max)
            && region
                .max
                .singular_region_labels
                .iter()
                .any(|label| label == &region.label)
            && agrees_with_global(&region.max)
            && s.max_away_from_singular
                .as_ref()
                .is_none_or(|away| away.element_id != region.max.element_id);
        if region_valid {
            rows.push(row(
                format!("Singular region · {}", region.label),
                format!(
                    "{} elements, max {}",
                    region.element_count,
                    stress_peak_text(&region.max)
                ),
                RowTone::Warning,
            ));
        } else {
            rows.push(row(
                if region.label.trim().is_empty() {
                    "Singular region".to_string()
                } else {
                    format!("Singular region · {}", region.label)
                },
                "UNAVAILABLE — recorded singular region is inconsistent \
                 (its label is blank, its element count is zero or \
                 exceeds the element/singular totals, its peak value is \
                 non-finite or negative, its peak labels do not include \
                 this region or do not match the recorded regions, its \
                 peak exceeds the global maximum or beats its \
                 smallest-id tie break, or its peak is also the \
                 away-from-singular maximum); its count and peak are \
                 not shown as fact.",
                RowTone::Warning,
            ));
        }
    }
    rows.push(if s.note.trim().is_empty() {
        row(
            "Note",
            "UNAVAILABLE — recorded note is blank; the producer always \
             records why the peaks are labelled separately, so this \
             record is inconsistent and no note is invented.",
            RowTone::Warning,
        )
    } else {
        row("Note", s.note.clone(), RowTone::Warning)
    });
    rows
}

/// Peak-stress growth rows (PLAN_12H §10.5) from the diagnostic stored
/// in a mesh-study report (`MeshStudyReport::peak_stress_growth`) and
/// that report's per-level peak locations, read as recorded — nothing
/// is recomputed here. `None` assessment (no study run, or a legacy
/// report written before the diagnostic was recorded) is a single
/// UNAVAILABLE row and assumes nothing about the peak.
/// `GrowingWithoutBoundSuspected` is the singularity signature: it
/// renders as a warning, says the peak must not be reported as
/// converged, and names that it forces the study's overall status to
/// `NotConverged`. `Settling` says explicitly that it is not a
/// convergence claim. A level whose peak element id and/or centroid
/// was not recorded (legacy) renders that part UNAVAILABLE, never
/// guessed.
///
/// The producer (`assess_peak_stress_growth`, over the mesh-study
/// levels) guarantees: a growing/settling label only from at least
/// three levels; exactly one relative change per refinement step
/// (`levels - 1`, none below two levels), each change derived from
/// finite positive peaks so never NaN, never below -100%, and
/// exactly `(next - previous) / previous * 100` for the recorded
/// level peaks when the full level sequence is supplied; the
/// classification follows the documented growth rule over the last
/// three levels (strictly refining element counts, peak direction,
/// the 1% materiality and decay-ratio thresholds), so from the
/// recorded changes alone a growing label needs both last changes
/// positive with the last above 1% and not decaying, and a
/// settling label needs both last changes non-positive or both
/// positive but decaying/immaterial; non-blank reason and note;
/// and per level a non-blank label, a finite positive peak, and a
/// finite centroid when one is recorded. A recorded assessment or
/// level breaking those invariants renders each affected row
/// UNAVAILABLE with a warning tone and no figures as fact, while
/// unaffected rows still render. Deliberately not guarded: the
/// assessment's level count against a supplied level slice of a
/// different length (callers may pass no levels, or a subset, so
/// cross-checks against level peaks/counts apply only when the
/// slice length equals the assessed level count), an
/// insufficient-data label beside growing-looking changes when the
/// full sequence is not supplied (non-refining element counts,
/// which the changes alone cannot show, also produce it), a
/// recorded change of positive infinity (the producer's own
/// arithmetic overflows to it for an extreme peak ratio, so that
/// figure is UNAVAILABLE but the verdict is not thereby
/// falsified), duplicate level labels and peak element ids
/// against the element count (neither is guaranteed), a recorded
/// centroid without an element id or vice versa (synthetic levels
/// may carry either part alone), and the exact wording of the
/// reason/note beyond non-blank.
pub fn peak_stress_growth_rows(
    growth: Option<&PeakStressGrowthAssessment>,
    levels: &[MeshStudyLevelResult],
) -> Vec<DisplayRow> {
    let Some(g) = growth else {
        return vec![row(
            "Peak-stress growth",
            "UNAVAILABLE — no peak-stress growth assessment recorded (no mesh \
             study run, or a legacy report written before the diagnostic was \
             recorded); not assumed settling, singular, or converged.",
            RowTone::Warning,
        )];
    };
    let changes_len_valid = g.relative_changes_percent.len() == g.levels.saturating_sub(1);
    // Positive infinity is the one non-finite change the producer's
    // arithmetic can itself produce (overflow on an extreme peak
    // ratio); NaN, negative infinity and below -100% cannot occur.
    let changes_impossible = !changes_len_valid
        || g.relative_changes_percent
            .iter()
            .any(|change| change.is_nan() || *change < -100.0);
    let changes_shown = changes_len_valid
        && g.relative_changes_percent
            .iter()
            .all(|change| change.is_finite() && *change >= -100.0);
    // Cross-checks against the level sequence apply only when the
    // full assessed sequence was supplied.
    let full_sequence = levels.len() == g.levels;
    let levels_assessable = levels.iter().all(|level| {
        !level.label.trim().is_empty()
            && level.element_count > 0
            && level.max_von_mises_pa.is_finite()
            && level.max_von_mises_pa > 0.0
    });
    let changes_match_levels = !full_sequence
        || !levels_assessable
        || g.relative_changes_percent
            == levels
                .windows(2)
                .map(|pair| {
                    (pair[1].max_von_mises_pa - pair[0].max_von_mises_pa) / pair[0].max_von_mises_pa
                        * 100.0
                })
                .collect::<Vec<_>>();
    // The producer's classification rule over the last three
    // levels, replicated only to check the recorded label.
    let derived_classification = if !full_sequence || !levels_assessable {
        None
    } else if levels.len() < 3 {
        Some(PeakStressGrowth::InsufficientData)
    } else {
        let n = levels.len();
        let (coarse, mid, fine) = (&levels[n - 3], &levels[n - 2], &levels[n - 1]);
        if mid.element_count <= coarse.element_count || fine.element_count <= mid.element_count {
            Some(PeakStressGrowth::InsufficientData)
        } else {
            let (p1, p2, p3) = (
                coarse.max_von_mises_pa,
                mid.max_von_mises_pa,
                fine.max_von_mises_pa,
            );
            let g1 = (p2 - p1) / p1;
            let g2 = (p3 - p2) / p2;
            if p2 > p1 && p3 > p2 {
                if g2 > PEAK_GROWTH_MIN_RELATIVE_INCREASE && g2 >= PEAK_GROWTH_DECAY_RATIO * g1 {
                    Some(PeakStressGrowth::GrowingWithoutBoundSuspected)
                } else {
                    Some(PeakStressGrowth::Settling)
                }
            } else if p3 <= p2 && p2 <= p1 {
                Some(PeakStressGrowth::Settling)
            } else {
                Some(PeakStressGrowth::InsufficientData)
            }
        }
    };
    // Without the full sequence, the last two recorded changes
    // still bound which labels are possible (element counts, which
    // could also force insufficient data, are not visible in the
    // changes). A small slack absorbs the percent/fraction
    // rounding at the thresholds.
    let classification_possible_from_changes = if full_sequence || changes_impossible {
        true
    } else if g.levels < 3 {
        g.classification == PeakStressGrowth::InsufficientData
    } else {
        let n = g.relative_changes_percent.len();
        let (g1, g2) = (
            g.relative_changes_percent[n - 2],
            g.relative_changes_percent[n - 1],
        );
        let slack = 1.0e-9 * g1.abs().max(g2.abs()).max(1.0);
        match g.classification {
            PeakStressGrowth::GrowingWithoutBoundSuspected => {
                g1 > 0.0
                    && g2 > PEAK_GROWTH_MIN_RELATIVE_INCREASE * 100.0 - slack
                    && g2 >= PEAK_GROWTH_DECAY_RATIO * g1 - slack
            }
            PeakStressGrowth::Settling => {
                (g1 <= slack && g2 <= slack)
                    || (g1 > 0.0
                        && g2 > 0.0
                        && (g2 <= PEAK_GROWTH_MIN_RELATIVE_INCREASE * 100.0 + slack
                            || g2 < PEAK_GROWTH_DECAY_RATIO * g1 + slack))
            }
            PeakStressGrowth::InsufficientData => true,
        }
    };
    let classification_valid = (g.classification == PeakStressGrowth::InsufficientData
        || g.levels >= 3)
        && classification_possible_from_changes
        && derived_classification.is_none_or(|derived| derived == g.classification)
        && !(full_sequence && !levels_assessable)
        && (full_sequence || !changes_impossible);
    let (verdict, verdict_tone) = if !classification_valid {
        (
            "UNAVAILABLE — recorded peak-stress growth assessment is \
             inconsistent (a growing/settling label below three levels, \
             a label the recorded peak changes or the supplied level \
             peaks/element counts cannot produce under the growth \
             rule, an assessed level with a blank label, zero element \
             count or non-finite/non-positive peak, or recorded peak \
             changes that cannot come from finite positive peaks); no \
             growth, settling or convergence claim is shown as fact."
                .to_string(),
            RowTone::Warning,
        )
    } else {
        match g.classification {
            PeakStressGrowth::GrowingWithoutBoundSuspected => (
                "GROWING WITHOUT BOUND SUSPECTED — singularity suspected: the peak \
                 stress keeps rising under refinement, must not be reported as \
                 converged, and forces the study overall status to NotConverged \
                 regardless of the stress tolerance."
                    .to_string(),
                RowTone::Warning,
            ),
            PeakStressGrowth::Settling => (
                "SETTLING — no unbounded-growth evidence in this sequence; this is \
                 NOT a convergence claim, and a sharp-corner peak must still not be \
                 reported as converged."
                    .to_string(),
                RowTone::Neutral,
            ),
            PeakStressGrowth::InsufficientData => (
                "INSUFFICIENT DATA — this sequence cannot support a growth or \
                 settling label; that is not evidence the peak stress has settled \
                 or converged."
                    .to_string(),
                RowTone::Neutral,
            ),
        }
    };
    let mut rows = vec![
        row("Peak-stress growth", verdict, verdict_tone),
        row(
            "Levels assessed",
            format!("{} refinement level(s)", g.levels),
            RowTone::Neutral,
        ),
        if changes_shown && changes_match_levels {
            row(
                "Peak change per refinement",
                if g.relative_changes_percent.is_empty() {
                    "unavailable — fewer than two levels, so no refinement step \
                     was recorded."
                        .to_string()
                } else {
                    g.relative_changes_percent
                        .iter()
                        .map(|change| format!("{change:+.2}%"))
                        .collect::<Vec<_>>()
                        .join(", ")
                },
                RowTone::Neutral,
            )
        } else {
            row(
                "Peak change per refinement",
                "UNAVAILABLE — recorded peak changes are inconsistent \
                 (their count does not match the assessed levels, a \
                 change is non-finite or below -100%, or they do not \
                 match the supplied level peaks); inconsistent record, \
                 changes not shown as fact.",
                RowTone::Warning,
            )
        },
        if g.reason.trim().is_empty() {
            row(
                "Reason",
                "UNAVAILABLE — recorded reason is blank; the producer \
                 always records why the label was given, so this record \
                 is inconsistent and no reason is invented.",
                RowTone::Warning,
            )
        } else {
            row("Reason", g.reason.clone(), verdict_tone)
        },
        if g.note.trim().is_empty() {
            row(
                "Note",
                "UNAVAILABLE — recorded note is blank; the producer \
                 always records that settling is not a convergence \
                 claim, so this record is inconsistent and no note is \
                 invented.",
                RowTone::Warning,
            )
        } else {
            row("Note", g.note.clone(), RowTone::Warning)
        },
    ];
    for level in levels {
        let peak_valid = level.max_von_mises_pa.is_finite() && level.max_von_mises_pa > 0.0;
        let peak = if peak_valid {
            format!(
                "{:.3} MPa ({:.3e} Pa)",
                level.max_von_mises_pa / 1e6,
                level.max_von_mises_pa
            )
        } else if level.max_von_mises_pa.is_finite() {
            "peak value UNAVAILABLE — non-positive value recorded; a peak \
             von Mises stress must be positive, so no peak figure is shown"
                .to_string()
        } else {
            "peak value unavailable (non-finite value recorded)".to_string()
        };
        let centroid = level
            .peak_stress_centroid_m
            .filter(|c| c.iter().all(|v| v.is_finite()));
        let centroid_nonfinite = level
            .peak_stress_centroid_m
            .is_some_and(|c| c.iter().any(|v| !v.is_finite()));
        let (location, location_tone) = match (level.peak_stress_element_id, centroid) {
            (Some(id), Some(c)) => (
                format!(
                    "on element {id}, centroid [{:.4}, {:.4}, {:.4}] mm \
                     ([{:.6}, {:.6}, {:.6}] m)",
                    c[0] * 1e3,
                    c[1] * 1e3,
                    c[2] * 1e3,
                    c[0],
                    c[1],
                    c[2]
                ),
                RowTone::Neutral,
            ),
            (Some(id), None) if centroid_nonfinite => (
                format!(
                    "on element {id}, centroid UNAVAILABLE — recorded \
                     centroid is non-finite; location not guessed"
                ),
                RowTone::Warning,
            ),
            (Some(id), None) => (
                format!(
                    "on element {id}, centroid UNAVAILABLE — not recorded for \
                     this level (legacy report); location not guessed"
                ),
                RowTone::Warning,
            ),
            (None, Some(c)) => (
                format!(
                    "element id UNAVAILABLE — not recorded for this level \
                     (legacy report); centroid [{:.4}, {:.4}, {:.4}] mm \
                     ([{:.6}, {:.6}, {:.6}] m)",
                    c[0] * 1e3,
                    c[1] * 1e3,
                    c[2] * 1e3,
                    c[0],
                    c[1],
                    c[2]
                ),
                RowTone::Warning,
            ),
            (None, None) if centroid_nonfinite => (
                "element id UNAVAILABLE — not recorded for this level \
                 (legacy report); centroid UNAVAILABLE — recorded \
                 centroid is non-finite; location not guessed"
                    .to_string(),
                RowTone::Warning,
            ),
            (None, None) => (
                "peak element/centroid UNAVAILABLE — not recorded for this \
                 level (legacy report); location not guessed"
                    .to_string(),
                RowTone::Warning,
            ),
        };
        let label_blank = level.label.trim().is_empty();
        let tone = if !peak_valid || label_blank {
            RowTone::Warning
        } else {
            location_tone
        };
        rows.push(row(
            if label_blank {
                "Peak · (blank level label recorded)".to_string()
            } else {
                format!("Peak · {}", level.label)
            },
            format!("{peak}, {location}"),
            tone,
        ));
    }
    rows
}

fn convergence_percent(value: f64) -> String {
    if value.is_finite() {
        format!("{value:.2}%")
    } else {
        "unavailable (non-finite value recorded)".to_string()
    }
}

fn observed_order(value: Option<f64>) -> String {
    match value {
        Some(p) if p.is_finite() => format!("{p:.2}"),
        _ => "unavailable (fewer than three levels or non-monotonic sequence)".to_string(),
    }
}

/// Mesh-study convergence verdicts as stored in the report
/// (PLAN_12H §10.4/§10.5): the overall status plus each quantity judged
/// by its own per-quantity status at its own tolerance. The coupled
/// single-criterion `ConvergenceReport::status` is deliberately never
/// shown — the displacement report is assessed at the displacement
/// tolerance, so its coupled status would also fail on a stress change
/// that is inside the looser stress tolerance (and vice versa). No
/// report renders UNAVAILABLE, never converged.
///
/// The producers (`assess_convergence` over the study levels at each
/// quantity's own tolerance, then `evaluate_mesh_study_samples`)
/// guarantee: at least two levels (a synthetic two-level evaluation is
/// accepted even though a run study's config requires three or more,
/// and the level count is not capped by the config, so no upper bound
/// is guarded); a non-blank finest label; a finite positive criterion
/// copied exactly from the config tolerance for that quantity; a
/// finest-level change `|finest - previous| / finest * 100` over
/// finite positive peaks, so never negative and never NaN (positive
/// infinity is the one non-finite change the producer's own division
/// can overflow to on an extreme peak ratio, so that figure renders
/// unavailable but a `NotConverged` verdict beside it is not thereby
/// falsified); an observed order that is `None` below three levels
/// and otherwise, when present, finite and positive (no upper bound:
/// the Richardson `p <= 10` plausibility cap is a different field);
/// per-quantity `Converged` exactly when the change is at or below
/// the criterion (`<=`, so equality converges), the quantity's
/// sequence is not unsettled (last change growing or reversing sign,
/// possible only at three or more levels with a non-zero change and
/// no observed order — a present order proves the last change shrank
/// without reversing) and at least three levels evidence the sequence
/// (inside the criterion on two levels is `Indicative`, never
/// `Converged`); the same levels, finest label, changes,
/// observed orders and non-blank note in both convergence reports,
/// which assess the same samples at the two tolerances, with each
/// report's coupled `status` the worse of its per-quantity statuses;
/// and an overall status that is the worse of the displacement status
/// (from the displacement report) and the stress status (from the
/// stress report), unless the recorded peak-stress growth
/// classification is `GrowingWithoutBoundSuspected`, which forces
/// `NotConverged` regardless of tolerance. (A recorded verdict capped
/// at `Indicative` by a migrated peak or partial study identity is
/// not derivable from the recorded fields here and renders
/// UNAVAILABLE rather than as fact.) A fresh report always records that
/// assessment over the same level count, with a growing/settling
/// label only from three or more levels; a legacy report may record
/// none, in which case a converged overall verdict renders without
/// the no-unbounded-growth claim, which the recorded fields cannot
/// support. A recorded quantity or overall verdict breaking those
/// invariants renders UNAVAILABLE with a warning tone and no figures
/// as fact, while unaffected rows still render; a blank or differing
/// note renders its note rows UNAVAILABLE. Deliberately not guarded:
/// the report's per-level peaks/counts/labels against the convergence
/// fields (nothing is recomputed from the level sequence here; the
/// peak-stress growth rows guard the levels they render), the growth
/// assessment's internals beyond its classification and level count
/// (its changes, reason, note and classification against the peaks
/// are guarded by `peak_stress_growth_rows`), config fields other
/// than the two tolerances, the Richardson estimates, warnings,
/// hashes, material and schema fields, and the exact wording of the
/// finest label and note beyond non-blank and identical across the
/// two reports.
pub fn mesh_study_convergence_rows(report: Option<&MeshStudyReport>) -> Vec<DisplayRow> {
    let Some(rep) = report else {
        return vec![row(
            "Mesh-study convergence",
            "UNAVAILABLE — no mesh study report recorded; convergence is \
             not assumed.",
            RowTone::Warning,
        )];
    };
    let disp = &rep.displacement_convergence;
    let stress = &rep.stress_convergence;
    // Both reports assess the same samples, so the level count and
    // finest label they render must agree.
    let shared_levels_finest =
        disp.levels == stress.levels && disp.finest_label == stress.finest_label;
    // A per-quantity status is `Converged` exactly when its change is
    // at or below the criterion and its sequence is not unsettled.
    // Unsettled is possible only at three or more levels with a
    // non-zero change and no observed order; the same unsettled flag
    // must explain the quantity's status in both reports (each at
    // its own criterion), so check both flag values for one that
    // reproduces every recorded status.
    let statuses_consistent =
        |change_percent: f64, order: Option<f64>, judged: &[(f64, ConvergenceStatus)]| {
            let can_be_unsettled = disp.levels >= 3 && change_percent > 0.0 && order.is_none();
            [false, true].iter().any(|&unsettled| {
                (!unsettled || can_be_unsettled)
                    && judged.iter().all(|&(criterion, status)| {
                        let derived = if change_percent <= criterion && !unsettled {
                            if disp.levels >= 3 {
                                ConvergenceStatus::Converged
                            } else {
                                ConvergenceStatus::Indicative
                            }
                        } else {
                            ConvergenceStatus::NotConverged
                        };
                        status == derived
                    })
            })
        };
    // The other report's status for this quantity is only a usable
    // cross-check when that report's criterion is itself the finite
    // positive tolerance recorded in the config; otherwise that
    // report's own row carries the inconsistency.
    let criterion_usable = |report: &ConvergenceReport, config_tol_percent: f64| {
        report.criterion_percent.is_finite()
            && report.criterion_percent > 0.0
            && report.criterion_percent == config_tol_percent
    };
    let quantity_valid = |own: &ConvergenceReport,
                          own_status: ConvergenceStatus,
                          other: &ConvergenceReport,
                          other_status: ConvergenceStatus,
                          change_percent: f64,
                          other_change_percent: f64,
                          order: Option<f64>,
                          other_order: Option<f64>,
                          config_tol_percent: f64,
                          other_config_tol_percent: f64| {
        let mut judged = vec![(own.criterion_percent, own_status)];
        if criterion_usable(other, other_config_tol_percent) {
            judged.push((other.criterion_percent, other_status));
        }
        shared_levels_finest
            && own.levels >= 2
            && !own.finest_label.trim().is_empty()
            && criterion_usable(own, config_tol_percent)
            // Never negative, never NaN; positive infinity is the
            // producer's own overflow on an extreme peak ratio and
            // is handled by the status check (it exceeds every
            // finite criterion, so only `NotConverged` survives).
            && !change_percent.is_nan()
            && change_percent >= 0.0
            && change_percent == other_change_percent
            && order == other_order
            && order.is_none_or(|p| own.levels >= 3 && p.is_finite() && p > 0.0)
            && own.status == own.displacement_status.worst(own.stress_status)
            && statuses_consistent(change_percent, order, &judged)
    };
    let displacement_valid = quantity_valid(
        disp,
        disp.displacement_status,
        stress,
        stress.displacement_status,
        disp.displacement_change_percent,
        stress.displacement_change_percent,
        disp.observed_order_displacement,
        stress.observed_order_displacement,
        rep.config.displacement_tol_percent,
        rep.config.stress_tol_percent,
    );
    let stress_valid = quantity_valid(
        stress,
        stress.stress_status,
        disp,
        disp.stress_status,
        stress.stress_change_percent,
        disp.stress_change_percent,
        stress.observed_order_stress,
        disp.observed_order_stress,
        rep.config.stress_tol_percent,
        rep.config.displacement_tol_percent,
    );
    // A fresh report's growth assessment covers the same levels as
    // the convergence reports, and only an insufficient-data label
    // can come from fewer than three of them. A legacy report with
    // no assessment recorded is not thereby inconsistent.
    let growth_consistent = rep.peak_stress_growth.as_ref().is_none_or(|growth| {
        growth.levels == disp.levels
            && (growth.classification == PeakStressGrowth::InsufficientData || growth.levels >= 3)
    });
    let derived_overall = if rep.peak_stress_growth.as_ref().is_some_and(|growth| {
        growth.classification == PeakStressGrowth::GrowingWithoutBoundSuspected
    }) {
        ConvergenceStatus::NotConverged
    } else {
        disp.displacement_status.worst(stress.stress_status)
    };
    let overall_valid = displacement_valid
        && stress_valid
        && growth_consistent
        && rep.overall_status == derived_overall;
    let (overall, overall_tone) = if !overall_valid {
        (
            "UNAVAILABLE — recorded mesh-study convergence is inconsistent \
             (the overall status does not follow from the per-quantity \
             statuses and the recorded peak-stress growth classification, \
             a per-quantity record is inconsistent, or the growth \
             assessment's level count or classification cannot come from \
             this study); no overall convergence claim is shown as fact. \
             See the per-quantity verdicts below."
                .to_string(),
            RowTone::Warning,
        )
    } else {
        match rep.overall_status {
            // The no-unbounded-growth claim is derivable only when
            // the growth assessment was recorded; a legacy report
            // without one keeps its verdict but not that claim.
            ConvergenceStatus::Converged if rep.peak_stress_growth.is_some() => (
                "CONVERGED — as recorded at run time: displacement and peak \
                 stress each met their own tolerance and no unbounded \
                 peak-stress growth was suspected."
                    .to_string(),
                RowTone::Ok,
            ),
            ConvergenceStatus::Converged => (
                "CONVERGED — as recorded at run time: displacement and peak \
                 stress each met their own tolerance. Peak-stress growth \
                 was not recorded (legacy report), so no claim about \
                 unbounded peak-stress growth is made."
                    .to_string(),
                RowTone::Ok,
            ),
            ConvergenceStatus::Indicative => (
                "INDICATIVE — as recorded at run time: inside tolerance, but \
                 the evidence (fewer than three levels, a migrated peak, or \
                 an unproven study identity) cannot carry a convergence \
                 claim; do not report these results as mesh-converged."
                    .to_string(),
                RowTone::Warning,
            ),
            ConvergenceStatus::NotConverged => (
                "NOT CONVERGED — as recorded at run time; do not report these \
                 results as mesh-converged. See the per-quantity verdicts and \
                 peak-stress growth below."
                    .to_string(),
                RowTone::Warning,
            ),
        }
    };
    let quantity = |label: &str,
                    valid: bool,
                    status: ConvergenceStatus,
                    change_percent: f64,
                    report: &ConvergenceReport,
                    order: Option<f64>| {
        if !valid {
            return row(
                label,
                "UNAVAILABLE — recorded convergence data for this quantity \
                 is inconsistent (its criterion is non-finite, \
                 non-positive or differs from the recorded study \
                 tolerance, its finest-level change is negative or \
                 not a number or \
                 differs between the two convergence reports, it has \
                 fewer than two levels or a blank or mismatched finest \
                 label or level count, its observed order is non-finite, \
                 non-positive, present below three levels or differs \
                 between the reports, its report's coupled status is not \
                 the AND of its per-quantity statuses, or its \
                 per-quantity statuses cannot follow from the recorded \
                 change against the criteria, where converged requires \
                 the change at or below the criterion and a settled \
                 sequence); no verdict or figures are shown as fact.",
                RowTone::Warning,
            );
        }
        let (verdict, tone) = match status {
            ConvergenceStatus::Converged => ("CONVERGED", RowTone::Ok),
            ConvergenceStatus::Indicative => ("INDICATIVE", RowTone::Warning),
            ConvergenceStatus::NotConverged => ("NOT CONVERGED", RowTone::Warning),
        };
        row(
            label,
            format!(
                "{verdict} — finest-level change {} against its own {} \
                 tolerance ({} level(s), finest '{}'); observed order {}",
                convergence_percent(change_percent),
                convergence_percent(report.criterion_percent),
                report.levels,
                report.finest_label,
                observed_order(order),
            ),
            tone,
        )
    };
    let mut rows = vec![
        row("Overall", overall, overall_tone),
        quantity(
            "Displacement",
            displacement_valid,
            disp.displacement_status,
            disp.displacement_change_percent,
            disp,
            disp.observed_order_displacement,
        ),
        quantity(
            "Peak stress",
            stress_valid,
            stress.stress_status,
            stress.stress_change_percent,
            stress,
            stress.observed_order_stress,
        ),
    ];
    // The producer records the same non-blank note in both reports.
    let notes_consistent = disp.note == stress.note && !disp.note.trim().is_empty();
    for (label, note) in [
        ("Displacement note", &disp.note),
        ("Peak-stress note", &stress.note),
    ] {
        if notes_consistent {
            rows.push(row(label, note.clone(), RowTone::Neutral));
        } else {
            rows.push(row(
                label,
                "UNAVAILABLE — recorded convergence note is blank or \
                 differs between the displacement and peak-stress \
                 reports; the producer records the same non-blank note \
                 in both, so no note is invented or shown as fact.",
                RowTone::Warning,
            ));
        }
    }
    rows
}

/// Failure-summary rows from a structures [`FailureReport`] embedded
/// in loaded workflow results, read as recorded — nothing is
/// recomputed here beyond picking/counting over the recorded element
/// assessments and checking the recorded figures against each other.
/// `None` (nothing loaded) is a single UNAVAILABLE row and assumes
/// no verdict. An empty element list names no worst element. The
/// worst element is the maximum utilisation (ties: smallest element
/// id). A missing minimum safety factor, a missing required safety
/// factor, and a missing acceptance verdict each say so explicitly;
/// no threshold or verdict is fabricated.
///
/// The producer (`assess_failure`) guarantees: the report criterion
/// is never `composite_laminate` (refused there; laminate results
/// are single assessments, not reports) and every element carries
/// that same criterion; every utilisation is finite and
/// non-negative (a non-finite or negative one refuses the whole
/// assessment); an element's safety factor is exactly
/// `1 / utilisation` when utilisation is positive and absent when
/// it is zero — the reciprocal of a subnormal-tiny utilisation
/// overflows to infinity in memory and serialises as JSON `null`,
/// so an absent factor beside such a utilisation is the recorded
/// form of that overflow, not an inconsistency; the worst
/// element's governing stress reconciles with its utilisation
/// against its recorded allowables (von Mises: utilisation is
/// governing stress over the one yield allowable; max principal:
/// over the one tensile/compressive allowable, governing signed;
/// Mohr-Coulomb: the non-negative part of the governing demand
/// metric over the allowable derived from the two recorded
/// tensile/compressive allowables, so a non-finite governing
/// metric beside zero utilisation is the producer's own overflow
/// and still reconciles); the minimum safety factor is the minimum
/// element safety factor, absent exactly when no element has one
/// (with the same infinity-as-`null` recording); a required safety
/// factor, when stated, is finite and positive; an element's
/// acceptance verdict exists exactly when a required factor is
/// stated and the element has a safety factor, and is that factor
/// meeting the requirement; and the overall verdict exists exactly
/// when a required factor and a minimum safety factor both exist,
/// and is the minimum meeting the requirement. A recorded report
/// breaking those invariants — a hand-edited or corrupted results
/// file — renders each affected row UNAVAILABLE with a warning
/// tone and no figures as fact, while unaffected rows still
/// render; no NaN/Inf is ever rendered as a number. Deliberately
/// not guarded: the allowables' provenance strings and the display
/// band (not rendered here), a non-worst element's governing
/// stress (not rendered), and duplicate element ids or element
/// order (the producer preserves the demands it was given, without
/// deduplication).
pub fn failure_summary_rows(report: Option<&FailureReport>) -> Vec<DisplayRow> {
    let Some(rep) = report else {
        return vec![row(
            "Failure assessment",
            "UNAVAILABLE — no failure report (nothing loaded); no criterion, \
             worst element, safety factor, or acceptance verdict is assumed.",
            RowTone::Warning,
        )];
    };
    let required_valid = rep
        .required_safety_factor
        .is_none_or(|req| req.is_finite() && req > 0.0);
    let criterion_valid = rep.criterion != FailureCriterion::CompositeLaminate
        && rep.elements.iter().all(|e| e.criterion == rep.criterion);
    // A recorded utilisation is never negative (not even -0) and
    // never non-finite; either falsifies every row derived from
    // the utilisations.
    let utils_valid = rep
        .elements
        .iter()
        .all(|e| e.utilisation.is_finite() && !e.utilisation.is_sign_negative());
    // The safety factor the producer derives from a utilisation:
    // absent at zero demand, the exact reciprocal otherwise
    // (serde round-trips finite `f64` exactly, so equality is the
    // right check; an infinite reciprocal records as `null`).
    let expected_sf = |utilisation: f64| {
        if utilisation > 0.0 {
            Some(1.0 / utilisation)
        } else {
            None
        }
    };
    let sf_consistent = |e: &blackbird_structures::FailureAssessment| {
        e.utilisation.is_finite()
            && !e.utilisation.is_sign_negative()
            && match (expected_sf(e.utilisation), e.safety_factor) {
                (None, None) => true,
                (Some(expected), Some(recorded)) => expected == recorded,
                (Some(expected), None) => expected.is_infinite(),
                (None, Some(_)) => false,
            }
    };
    // The worst element's governing stress must reconcile with its
    // utilisation against its recorded allowables, exactly as the
    // producer divided them.
    let governing_consistent = |e: &blackbird_structures::FailureAssessment| {
        let allowables = &e.allowables;
        let positive_finite = |value: f64| value.is_finite() && value > 0.0;
        match rep.criterion {
            FailureCriterion::VonMisesYield => {
                allowables.len() == 1
                    && positive_finite(allowables[0].value_pa)
                    && !e.governing_stress_pa.is_sign_negative()
                    && e.utilisation == e.governing_stress_pa / allowables[0].value_pa
            }
            FailureCriterion::MaxPrincipalStress => {
                allowables.len() == 1
                    && positive_finite(allowables[0].value_pa)
                    && e.utilisation == e.governing_stress_pa.abs() / allowables[0].value_pa
            }
            FailureCriterion::MohrCoulomb => {
                if allowables.len() != 2
                    || !positive_finite(allowables[0].value_pa)
                    || !positive_finite(allowables[1].value_pa)
                {
                    return false;
                }
                let (ft, fc) = (allowables[0].value_pa, allowables[1].value_pa);
                let sin_phi = (fc - ft) / (fc + ft);
                let cohesion = (ft * fc).sqrt() / 2.0;
                let allowable = cohesion * (1.0 - sin_phi * sin_phi).max(0.0).sqrt();
                positive_finite(allowable)
                    && e.utilisation == e.governing_stress_pa.max(0.0) / allowable
            }
            FailureCriterion::CompositeLaminate => false,
        }
    };
    let expected_min_sf = rep
        .elements
        .iter()
        .filter_map(|e| expected_sf(e.utilisation))
        .fold(None, |acc: Option<f64>, sf| {
            Some(acc.map_or(sf, |a| a.min(sf)))
        });
    let min_sf_valid = utils_valid
        && match (expected_min_sf, rep.min_safety_factor) {
            (None, None) => true,
            (Some(expected), Some(recorded)) => expected == recorded,
            (Some(expected), None) => expected.is_infinite(),
            (None, Some(_)) => false,
        };
    let expected_all_accepted = match (rep.required_safety_factor, expected_min_sf) {
        (Some(required), Some(min_sf)) => Some(min_sf >= required),
        _ => None,
    };
    let verdict_valid = required_valid && utils_valid && rep.all_accepted == expected_all_accepted;
    let accepted_valid = required_valid
        && utils_valid
        && rep.elements.iter().all(|e| {
            let expected = rep
                .required_safety_factor
                .zip(expected_sf(e.utilisation))
                .map(|(required, sf)| sf >= required);
            e.accepted == expected
        });
    let mut rows = vec![
        if criterion_valid {
            row("Criterion", rep.criterion.as_str(), RowTone::Neutral)
        } else {
            row(
                "Criterion",
                "UNAVAILABLE — recorded criterion is inconsistent (the \
                 producer never records a composite-laminate failure \
                 report, and every element carries the report's \
                 criterion); no criterion is shown as fact.",
                RowTone::Warning,
            )
        },
        row(
            "Elements assessed",
            format!("{} element(s)", rep.elements.len()),
            if rep.elements.is_empty() {
                RowTone::Warning
            } else {
                RowTone::Neutral
            },
        ),
    ];
    // Worst = maximum utilisation; ties go to the smallest element
    // id so the pick is deterministic regardless of order. The
    // pick is only meaningful when every utilisation is a
    // producer-possible value and the picked element's own safety
    // factor and governing stress reconcile with it.
    let worst = if utils_valid {
        rep.elements.iter().min_by(|a, b| {
            b.utilisation
                .total_cmp(&a.utilisation)
                .then_with(|| a.element_id.cmp(&b.element_id))
        })
    } else {
        None
    };
    rows.push(match worst {
        Some(e) if sf_consistent(e) && governing_consistent(e) => {
            let governing = if e.governing_stress_pa.is_finite() {
                format!(
                    "{:.3} MPa ({:.3e} Pa)",
                    e.governing_stress_pa / 1e6,
                    e.governing_stress_pa
                )
            } else {
                "unavailable (non-finite value recorded)".to_string()
            };
            let safety_factor = match e.safety_factor {
                Some(sf) if sf.is_finite() => format!("{sf:.3}"),
                Some(_) => "unavailable (non-finite value recorded)".to_string(),
                None => "unavailable (none recorded for this element)".to_string(),
            };
            row(
                "Worst element",
                format!(
                    "element {}, utilisation {:.4}, governing stress {governing}, \
                     safety factor {safety_factor}",
                    e.element_id, e.utilisation
                ),
                if e.utilisation >= 1.0 {
                    RowTone::Error
                } else {
                    RowTone::Neutral
                },
            )
        }
        _ if rep.elements.is_empty() => row(
            "Worst element",
            "UNAVAILABLE — the failure report assessed no elements, so no \
             worst element exists; none is invented.",
            RowTone::Warning,
        ),
        _ => row(
            "Worst element",
            "UNAVAILABLE — recorded element assessments are inconsistent \
             (a utilisation is negative or non-finite, or the worst \
             element's safety factor is not the reciprocal of its \
             utilisation, or its governing stress does not reconcile \
             with its utilisation against its recorded allowables); \
             no worst element or figures are shown as fact.",
            RowTone::Warning,
        ),
    });
    rows.push(if min_sf_valid {
        match rep.min_safety_factor {
            Some(sf) if sf.is_finite() => {
                row("Min safety factor", format!("{sf:.3}"), RowTone::Neutral)
            }
            Some(_) => row(
                "Min safety factor",
                "unavailable — non-finite value recorded; not rendered as a number.",
                RowTone::Warning,
            ),
            None => row(
                "Min safety factor",
                "unavailable — no finite minimum / no stress demand recorded; \
                 no safety factor is fabricated.",
                RowTone::Neutral,
            ),
        }
    } else {
        row(
            "Min safety factor",
            "UNAVAILABLE — recorded minimum safety factor is inconsistent \
             (it is not the minimum element safety factor, or a \
             utilisation it derives from is negative or non-finite); \
             no minimum is shown as fact.",
            RowTone::Warning,
        )
    });
    rows.push(match rep.required_safety_factor {
        Some(req) if req.is_finite() && req > 0.0 => row(
            "Required safety factor",
            format!("{req:.3}"),
            RowTone::Neutral,
        ),
        Some(_) => row(
            "Required safety factor",
            "UNAVAILABLE — recorded required safety factor is non-finite \
             or non-positive; the producer refuses such a policy, so no \
             threshold is shown as fact.",
            RowTone::Warning,
        ),
        None => row(
            "Required safety factor",
            "none stated — the policy states no required safety factor, so \
             no acceptance threshold applies.",
            RowTone::Neutral,
        ),
    });
    rows.push(if verdict_valid {
        match rep.all_accepted {
            Some(true) => row(
                "Acceptance verdict",
                "ACCEPTED — every assessed element meets the required safety factor.",
                RowTone::Ok,
            ),
            Some(false) => row(
                "Acceptance verdict",
                "NOT ACCEPTED — at least one assessed element is below the \
                 required safety factor.",
                RowTone::Error,
            ),
            None if rep.required_safety_factor.is_none() => row(
                "Acceptance verdict",
                "no verdict — without a policy threshold there is nothing to \
                 accept against; not assumed accepted or rejected.",
                RowTone::Neutral,
            ),
            None => row(
                "Acceptance verdict",
                "no verdict recorded — a required safety factor is stated, but \
                 the report carries no overall verdict (for example no finite \
                 minimum to judge); not assumed accepted or rejected.",
                RowTone::Neutral,
            ),
        }
    } else {
        row(
            "Acceptance verdict",
            "UNAVAILABLE — recorded acceptance verdict is inconsistent \
             (it does not follow from the minimum safety factor against \
             a finite positive required factor, or a utilisation it \
             derives from is negative or non-finite); not assumed \
             accepted or rejected.",
            RowTone::Warning,
        )
    });
    rows.push(if utils_valid {
        let at_or_over = rep.elements.iter().filter(|e| e.utilisation >= 1.0).count();
        row(
            "At/over allowable",
            format!(
                "{at_or_over} of {} element(s) at utilisation >= 1.0000",
                rep.elements.len()
            ),
            if at_or_over > 0 {
                RowTone::Error
            } else {
                RowTone::Ok
            },
        )
    } else {
        row(
            "At/over allowable",
            "UNAVAILABLE — a recorded utilisation is negative or \
             non-finite, so no at/over-allowable count is shown as fact.",
            RowTone::Warning,
        )
    });
    // Per-element policy verdicts only exist when a threshold was
    // applied to an element with a safety factor; a recorded
    // verdict where none can exist, or a missing one where the
    // producer records it, is an inconsistency to name, not a row
    // to omit.
    let verdicts_expected = required_valid
        && rep.required_safety_factor.is_some()
        && utils_valid
        && rep.elements.iter().any(|e| e.utilisation > 0.0);
    if verdicts_expected || rep.elements.iter().any(|e| e.accepted.is_some()) {
        rows.push(if accepted_valid {
            let rejected = rep
                .elements
                .iter()
                .filter(|e| e.accepted == Some(false))
                .count();
            row(
                "Rejected elements",
                format!(
                    "{rejected} of {} element(s) not accepted against the \
                     required safety factor",
                    rep.elements.len()
                ),
                if rejected > 0 {
                    RowTone::Error
                } else {
                    RowTone::Ok
                },
            )
        } else {
            row(
                "Rejected elements",
                "UNAVAILABLE — recorded per-element acceptance verdicts \
                 are inconsistent (a verdict exists where no required \
                 factor or no safety factor allows one, one is missing \
                 where the producer records it, a verdict does not \
                 follow from its safety factor against the required \
                 factor, or a utilisation is negative or non-finite); \
                 no rejected count is shown as fact.",
                RowTone::Warning,
            )
        });
    }
    let non_finite = rep
        .elements
        .iter()
        .filter(|e| !e.utilisation.is_finite() || !e.governing_stress_pa.is_finite())
        .count();
    if non_finite > 0 {
        if rep.elements.iter().any(|e| !e.utilisation.is_finite()) {
            rows.push(row(
                "Non-finite values",
                "UNAVAILABLE — a recorded utilisation is non-finite; the \
                 producer refuses such an assessment, so the rows \
                 derived from the utilisations are unavailable and no \
                 such value is rendered as a number.",
                RowTone::Warning,
            ));
        } else {
            rows.push(row(
                "Non-finite values",
                format!(
                    "{non_finite} element(s) carry a non-finite utilisation \
                     and/or governing stress; a non-finite utilisation is \
                     excluded from the worst-element pick and no such value \
                     is rendered as a number"
                ),
                RowTone::Error,
            ));
        }
    }
    rows
}
/// Face-binding audit rows (PLAN_55 P1 / PLAN_12H §11) from the
/// [`FaceMeshBinding`] records embedded in loaded workflow results,
/// read as recorded — nothing is re-associated here. `None`
/// (nothing loaded) is a single UNAVAILABLE row and assumes no
/// binding; an empty list says explicitly that no bindings were
/// recorded, so the CAD-face → mesh-surface association behind
/// supports/loads is unverified (that alone does not invalidate the
/// solve). Otherwise a summary row (count, minimum confidence and
/// its kernel face) precedes one row per binding, sorted by kernel
/// face id then surface group. The 0.5 confidence warning
/// threshold is display-only: it colours the summary and the
/// binding row, it is not a solve verdict and gates nothing. A
/// duplicate kernel face id or surface group is named in a warning
/// row as an ambiguous association. A missing score margin or
/// tolerance says so, with the single-candidate reason claimed
/// only when exactly one candidate was considered.
///
/// The producer (`map_cad_faces_to_surface_mapping`, persisted by
/// the workflow as the mapping's values) guarantees: a non-zero
/// node count (a group with no nodes is refused); a finite
/// non-negative area relative error below 1 (`|A_cad - A_mesh| /
/// max(A_cad, A_mesh)` over positive areas) and a finite
/// non-negative centroid error; a confidence in `[0, 1]`; at
/// least one candidate considered (a legacy record's defaulted
/// `candidates_considered` of 0 is not a measurement, so it
/// renders UNAVAILABLE rather than as a zero or a single
/// candidate); a score margin only when at least two candidates
/// were considered, finite, positive and at most 1.01 (a
/// candidate score is its area relative error, at most the area
/// tolerance of at most 1, plus at most 0.01 of centroid term);
/// and one tolerance policy shared by every binding of a mapping.
/// When a tolerance is recorded it additionally guarantees the
/// policy ranges the producer validates (area relative tolerance
/// and ambiguity score gap in `(0, 1]`, centroid tolerance finite
/// and positive), errors at or below that policy (only matches
/// within tolerance are bound), a confidence that is exactly
/// `clamp(1 - 0.5 * area_rel_error / area_rel_tol - 0.5 *
/// centroid_error_m / centroid_tol_m, 0, 1)` over the recorded
/// errors (serde round-trips `f64` exactly, so equality is the
/// right check), a missing margin exactly when one candidate was
/// considered, and a recorded margin at or above the ambiguity
/// score gap (closer candidates are refused as ambiguous) and at
/// most `area_rel_tol + 0.01`. A legacy record with no tolerance
/// keeps rendering its recorded figures under the universal
/// ranges above; without the policy its confidence and
/// margin/candidate relation cannot be recomputed, so they are
/// not guarded beyond those ranges. A recorded binding breaking
/// these invariants — a hand-edited or corrupted results file —
/// renders its row UNAVAILABLE with a warning tone and no figures
/// as fact, and the summary minimum confidence, which derives
/// from every binding, renders UNAVAILABLE likewise, while
/// unaffected binding rows still render; no NaN/Inf is ever
/// rendered as a number. Deliberately not guarded: the kernel
/// face id's value and a blank surface-group name (neither is
/// bounded by the producer), the recorded order (rows are sorted
/// for display), duplicate kernel face ids or surface groups
/// beyond the existing ambiguous-association warning row, and
/// anything needing the mesh or CAD topology, which this
/// formatter is not given (group existence, the node count
/// against the mesh node set, and an upper bound on candidates
/// considered).
pub fn face_binding_rows(bindings: Option<&[FaceMeshBinding]>) -> Vec<DisplayRow> {
    let Some(bindings) = bindings else {
        return vec![row(
            "Face bindings",
            "UNAVAILABLE — no face bindings (nothing loaded); no \
             CAD-face → mesh-surface association is assumed.",
            RowTone::Warning,
        )];
    };
    if bindings.is_empty() {
        return vec![row(
            "Face bindings",
            "no face bindings recorded — the CAD-face → mesh-surface \
             association behind supports/loads is unverified; this does \
             not by itself invalidate the solve.",
            RowTone::Warning,
        )];
    }
    let mut sorted: Vec<&FaceMeshBinding> = bindings.iter().collect();
    sorted.sort_by(|a, b| {
        a.kernel_face_id
            .cmp(&b.kernel_face_id)
            .then_with(|| a.surface_group.cmp(&b.surface_group))
    });
    // One mapping records one tolerance policy on every binding;
    // a list mixing policies (or a recorded policy with a legacy
    // none) was not produced as one mapping, and no binding in it
    // can be singled out as the grafted one.
    // Field-wise equality that also treats two NaN fields as the
    // same recorded policy: a single binding, or several with
    // identically non-finite policies, is inconsistent on its
    // own terms, not for disagreeing with itself.
    let same_policy = |a: &FaceMeshBinding, b: &FaceMeshBinding| match (a.tolerance, b.tolerance) {
        (None, None) => true,
        (Some(x), Some(y)) => {
            let same = |u: f64, v: f64| u == v || (u.is_nan() && v.is_nan());
            same(x.area_rel_tol, y.area_rel_tol)
                && same(x.centroid_tol_m, y.centroid_tol_m)
                && same(x.ambiguity_score_gap, y.ambiguity_score_gap)
        }
        _ => false,
    };
    let policy_uniform = sorted
        .iter()
        .all(|binding| same_policy(binding, sorted[0]));
    // The producer invariants from the doc comment. A negative
    // zero is sign-negative and never recorded: the errors are an
    // absolute ratio and a distance, and the confidence is a
    // clamped subtraction that yields +0 at the tolerance limit.
    let binding_consistent = |binding: &FaceMeshBinding| {
        let universal = binding.node_count > 0
            && binding.area_rel_error.is_finite()
            && !binding.area_rel_error.is_sign_negative()
            && binding.area_rel_error < 1.0
            && binding.centroid_error_m.is_finite()
            && !binding.centroid_error_m.is_sign_negative()
            && binding.confidence.is_finite()
            && !binding.confidence.is_sign_negative()
            && binding.confidence <= 1.0
            && binding.candidates_considered >= 1
            && binding.score_margin.is_none_or(|margin| {
                binding.candidates_considered >= 2
                    && margin.is_finite()
                    && margin > 0.0
                    && margin <= 1.01
            });
        if !universal {
            return false;
        }
        match binding.tolerance {
            None => true,
            Some(tol) => {
                let policy_valid = tol.area_rel_tol.is_finite()
                    && tol.area_rel_tol > 0.0
                    && tol.area_rel_tol <= 1.0
                    && tol.centroid_tol_m.is_finite()
                    && tol.centroid_tol_m > 0.0
                    && tol.ambiguity_score_gap.is_finite()
                    && tol.ambiguity_score_gap > 0.0
                    && tol.ambiguity_score_gap <= 1.0;
                if !policy_valid {
                    return false;
                }
                let normalized = 0.5 * (binding.area_rel_error / tol.area_rel_tol)
                    + 0.5 * (binding.centroid_error_m / tol.centroid_tol_m);
                let confidence = (1.0 - normalized).clamp(0.0, 1.0);
                binding.area_rel_error <= tol.area_rel_tol
                    && binding.centroid_error_m <= tol.centroid_tol_m
                    && binding.confidence == confidence
                    && (binding.candidates_considered == 1) == binding.score_margin.is_none()
                    && binding.score_margin.is_none_or(|margin| {
                        margin >= tol.ambiguity_score_gap && margin <= tol.area_rel_tol + 0.01
                    })
            }
        }
    };
    let all_consistent = policy_uniform && sorted.iter().all(|binding| binding_consistent(binding));
    // Minimum confidence; ties keep the first binding in sorted
    // order (smallest kernel face id, then surface group). Only
    // shown when every binding is consistent: the minimum derives
    // from all of them, so one inconsistent confidence falsifies
    // it even when the rest are sound.
    let mut min_confidence: Option<&FaceMeshBinding> = None;
    for binding in &sorted {
        if binding.confidence.is_finite()
            && min_confidence.is_none_or(|min| binding.confidence < min.confidence)
        {
            min_confidence = Some(binding);
        }
    }
    let mut rows = vec![match (all_consistent, min_confidence) {
        (true, Some(min)) => row(
            "Face bindings",
            format!(
                "{} binding(s); minimum confidence {:.3} on kernel face {}{}",
                sorted.len(),
                min.confidence,
                min.kernel_face_id,
                if min.confidence < 0.5 {
                    " — below the 0.500 display-only warning threshold"
                } else {
                    ""
                }
            ),
            if min.confidence < 0.5 {
                RowTone::Warning
            } else {
                RowTone::Neutral
            },
        ),
        _ => row(
            "Face bindings",
            "UNAVAILABLE — recorded face bindings are inconsistent \
             (a binding breaks the producer invariants for its node \
             count, errors, confidence, candidates, score margin or \
             tolerance policy, or the bindings do not share one \
             tolerance policy); no minimum confidence is shown as fact.",
            RowTone::Warning,
        ),
    }];
    let mut seen_faces = BTreeSet::new();
    let mut duplicate_faces = BTreeSet::new();
    let mut seen_groups = BTreeSet::new();
    let mut duplicate_groups = BTreeSet::new();
    for binding in &sorted {
        if !seen_faces.insert(binding.kernel_face_id) {
            duplicate_faces.insert(binding.kernel_face_id);
        }
        if !seen_groups.insert(binding.surface_group.as_str()) {
            duplicate_groups.insert(binding.surface_group.as_str());
        }
    }
    if !duplicate_faces.is_empty() || !duplicate_groups.is_empty() {
        let mut parts = Vec::new();
        if !duplicate_faces.is_empty() {
            parts.push(format!(
                "duplicate kernel face id(s): {}",
                duplicate_faces
                    .iter()
                    .map(|id| id.to_string())
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
        }
        if !duplicate_groups.is_empty() {
            parts.push(format!(
                "duplicate surface group(s): {}",
                duplicate_groups
                    .iter()
                    .copied()
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
        }
        rows.push(row(
            "Duplicate bindings",
            format!("ambiguous association — {}", parts.join("; ")),
            RowTone::Warning,
        ));
    }
    let unavailable = "unavailable (non-finite value recorded)";
    let percent = |value: f64| {
        if value.is_finite() && (value * 100.0).is_finite() {
            format!("{:.2}%", value * 100.0)
        } else if value.is_finite() {
            format!("{value:.3e} (relative)")
        } else {
            unavailable.to_string()
        }
    };
    let length = |value_m: f64| {
        if value_m.is_finite() && (value_m * 1e3).is_finite() {
            format!("{:.4} mm ({value_m:.3e} m)", value_m * 1e3)
        } else if value_m.is_finite() {
            format!("{value_m:.3e} m")
        } else {
            unavailable.to_string()
        }
    };
    let decimal = |value: f64| {
        if value.is_finite() {
            format!("{value:.3}")
        } else {
            unavailable.to_string()
        }
    };
    for binding in &sorted {
        if !policy_uniform || !binding_consistent(binding) {
            rows.push(row(
                format!(
                    "Face F{} → {}",
                    binding.kernel_face_id, binding.surface_group
                ),
                if policy_uniform {
                    "UNAVAILABLE — recorded binding is inconsistent \
                     (its node count is zero, an error, confidence, \
                     score margin or tolerance value is non-finite or \
                     outside its producer range, its errors exceed \
                     the recorded tolerance, its confidence does not \
                     follow from its recorded errors and tolerance, \
                     or its candidates and score margin do not \
                     agree); no figures are shown as fact."
                } else {
                    "UNAVAILABLE — recorded bindings do not share one \
                     tolerance policy, so this binding was not \
                     produced as part of one mapping with the rest; \
                     no figures are shown as fact."
                },
                RowTone::Warning,
            ));
            continue;
        }
        let score_margin = match binding.score_margin {
            Some(margin) => decimal(margin),
            None if binding.candidates_considered == 1 => {
                "unavailable (single candidate within tolerance)".to_string()
            }
            None => "unavailable (none recorded)".to_string(),
        };
        let tolerance = match &binding.tolerance {
            Some(tol) => format!(
                "tolerance area rel tol {}, centroid tol {}, ambiguity score gap {}",
                percent(tol.area_rel_tol),
                length(tol.centroid_tol_m),
                decimal(tol.ambiguity_score_gap)
            ),
            None => "tolerance unavailable (legacy record)".to_string(),
        };
        let tone = if binding.confidence < 0.5
            || duplicate_faces.contains(&binding.kernel_face_id)
            || duplicate_groups.contains(binding.surface_group.as_str())
        {
            RowTone::Warning
        } else {
            RowTone::Neutral
        };
        rows.push(row(
            format!(
                "Face F{} → {}",
                binding.kernel_face_id, binding.surface_group
            ),
            format!(
                "{} nodes, area rel error {}, centroid error {}, confidence {}, \
                 {} candidate(s) considered, score margin {score_margin}, {tolerance}",
                binding.node_count,
                percent(binding.area_rel_error),
                length(binding.centroid_error_m),
                decimal(binding.confidence),
                binding.candidates_considered,
            ),
            tone,
        ));
    }
    rows
}

/// Receipt hash for display: truncated-and-labelled when long, or
/// explicit UNAVAILABLE (with the caller's reason) when the receipt
/// carries none; a hash is never invented.
fn receipt_hash_text(hash: &str, empty_reason: &str) -> (String, RowTone) {
    if hash.trim().is_empty() {
        (
            format!("UNAVAILABLE — {empty_reason}; not invented"),
            RowTone::Warning,
        )
    } else {
        (display_hash(hash), RowTone::Neutral)
    }
}

/// One headline maximum as `"<scaled> <unit> (<value> <SI unit>)"`.
/// A non-finite maximum renders unavailable, never NaN/inf; a
/// negative maximum is invalid (these are magnitudes) and says so.
fn receipt_maximum_text(
    value: f64,
    scale: f64,
    decimals: usize,
    unit: &str,
    si_unit: &str,
) -> (String, RowTone) {
    if !value.is_finite() {
        return (
            "unavailable (non-finite value recorded); not rendered as a number".to_string(),
            RowTone::Warning,
        );
    }
    let scaled = value * scale;
    let text = if scaled.is_finite() {
        format!("{scaled:.decimals$} {unit} ({value:.3e} {si_unit})")
    } else {
        format!("{value:.3e} {si_unit}")
    };
    if value < 0.0 {
        (
            format!("{text} — INVALID: negative maximum (a magnitude cannot be negative)"),
            RowTone::Warning,
        )
    } else {
        (text, RowTone::Neutral)
    }
}

/// Run-receipt rows (PLAN_55 P3) from the [`StructReceipt`] embedded
/// in loaded workflow results, read as recorded — nothing is
/// recomputed or back-filled here. `None` (nothing loaded) is a
/// single UNAVAILABLE row and assumes no run identity. The only
/// status the solver writes on a finished run is `"completed"`, so
/// any other status warns. A legacy receipt's empty material
/// name/hash and input hash render UNAVAILABLE with the material /
/// input identity unverified. Hashes are truncated for display and
/// labelled as such; the full hashes stay in the record. The three
/// headline maxima are cross-checked against `results` when supplied:
/// producers copy them exactly (and serde round-trips `f64` exactly),
/// so any mismatch names the field and both values; without results
/// the cross-check itself is UNAVAILABLE, never assumed to agree.
pub fn run_receipt_rows(
    receipt: Option<&StructReceipt>,
    results: Option<&StructResults>,
) -> Vec<DisplayRow> {
    let Some(r) = receipt else {
        return vec![row(
            "Run receipt",
            "UNAVAILABLE — no run receipt (nothing loaded); run identity, \
             solver, material binding and headline maxima are not assumed.",
            RowTone::Warning,
        )];
    };
    let (run_id, run_id_tone) = if r.run_id.trim().is_empty() {
        (
            "UNAVAILABLE — empty on this receipt; not invented".to_string(),
            RowTone::Warning,
        )
    } else {
        (r.run_id.clone(), RowTone::Neutral)
    };
    let (status, status_tone) = if r.status.trim().is_empty() {
        (
            "UNAVAILABLE — empty on this receipt; not assumed completed".to_string(),
            RowTone::Warning,
        )
    } else if r.status == "completed" {
        (
            "completed — the only status the solver writes on a finished run".to_string(),
            RowTone::Ok,
        )
    } else {
        (
            format!(
                "{} — not \"completed\" (the only status the solver writes on \
                 a finished run); treat these results as not finished",
                r.status
            ),
            RowTone::Warning,
        )
    };
    let (solver, solver_tone) = if r.solver.trim().is_empty() {
        (
            "UNAVAILABLE — empty on this receipt; not invented".to_string(),
            RowTone::Warning,
        )
    } else if r.solver_version.trim().is_empty() {
        (
            format!(
                "{}, version UNAVAILABLE — not recorded; not invented",
                r.solver
            ),
            RowTone::Warning,
        )
    } else {
        (
            format!("{} {}", r.solver, r.solver_version),
            RowTone::Neutral,
        )
    };
    let (material, material_tone) = if r.material_name.trim().is_empty() {
        (
            "UNAVAILABLE — legacy receipt records no material name; material \
             unverified (an edited material file would not change this receipt)"
                .to_string(),
            RowTone::Warning,
        )
    } else {
        (r.material_name.clone(), RowTone::Neutral)
    };
    let (material_hash, material_hash_tone) = receipt_hash_text(
        &r.material_hash,
        "legacy receipt records no material hash; material unverified",
    );
    let (scene_hash, scene_hash_tone) = receipt_hash_text(&r.scene_hash, "empty on this receipt");
    let (input_hash, input_hash_tone) = receipt_hash_text(
        &r.input_hash,
        "legacy receipt records no input hash; full input identity unverified",
    );
    let (results_hash, results_hash_tone) =
        receipt_hash_text(&r.results_hash, "empty on this receipt");
    // (label, field, receipt value, results value, scale, decimals,
    // unit, SI unit) for the three headline maxima.
    let maxima = [
        (
            "Receipt max displacement",
            "max_displacement_m",
            r.max_displacement_m,
            results.map(|res| res.max_displacement_m),
            1e3,
            4,
            "mm",
            "m",
        ),
        (
            "Receipt max abs axial stress",
            "max_abs_axial_stress_pa",
            r.max_abs_axial_stress_pa,
            results.map(|res| res.max_abs_axial_stress_pa),
            1e-6,
            3,
            "MPa",
            "Pa",
        ),
        (
            "Receipt max von Mises",
            "max_von_mises_pa",
            r.max_von_mises_pa,
            results.map(|res| res.max_von_mises_pa),
            1e-6,
            3,
            "MPa",
            "Pa",
        ),
    ];
    let mut rows = vec![
        row("Run ID", run_id, run_id_tone),
        row("Status", status, status_tone),
        row("Solver", solver, solver_tone),
        row("Seed", format!("{}", r.seed), RowTone::Neutral),
        row("Material", material, material_tone),
        row("Material hash", material_hash, material_hash_tone),
        row("Scene hash", scene_hash, scene_hash_tone),
        row("Input hash", input_hash, input_hash_tone),
        row("Results hash", results_hash, results_hash_tone),
    ];
    for (label, _field, value, _results_value, scale, decimals, unit, si_unit) in maxima {
        let (text, tone) = receipt_maximum_text(value, scale, decimals, unit, si_unit);
        rows.push(row(label, text, tone));
    }
    match results {
        None => rows.push(row(
            "Receipt cross-check",
            "UNAVAILABLE — no results supplied to cross-check the receipt \
             maxima against; agreement is not assumed.",
            RowTone::Warning,
        )),
        Some(_) => {
            let mut mismatches = 0;
            for (_label, field, value, results_value, scale, decimals, unit, si_unit) in maxima {
                let results_value = results_value.expect("results present in this arm");
                if value != results_value {
                    mismatches += 1;
                    let (receipt_text, _) =
                        receipt_maximum_text(value, scale, decimals, unit, si_unit);
                    let (results_text, _) =
                        receipt_maximum_text(results_value, scale, decimals, unit, si_unit);
                    rows.push(row(
                        format!("Receipt cross-check · {field}"),
                        format!(
                            "MISMATCH — receipt {receipt_text} vs results \
                             {results_text}; producers copy this value exactly, \
                             so the receipt and results do not belong to the \
                             same run (or one was edited)"
                        ),
                        RowTone::Warning,
                    ));
                }
            }
            if mismatches == 0 {
                rows.push(row(
                    "Receipt cross-check",
                    "all three headline maxima match the loaded results exactly",
                    RowTone::Ok,
                ));
            }
        }
    }
    rows
}

/// One resultant vector for display, or unavailable when any
/// component is non-finite (never rendered as NaN/inf).
fn resultant_text(v: [f64; 3], unit: &str) -> (String, RowTone) {
    if v.iter().all(|c| c.is_finite()) {
        (
            format!("[{:.6e}, {:.6e}, {:.6e}] {unit}", v[0], v[1], v[2]),
            RowTone::Neutral,
        )
    } else {
        (
            "unavailable (non-finite component recorded); not rendered as a number".to_string(),
            RowTone::Warning,
        )
    }
}

/// Result-field rows (PLAN_55 P3) from the [`StructResults`] embedded
/// in loaded workflow results, cross-checked against the stored
/// fields themselves and, when supplied, the embedded scene `mesh`.
/// `None` (nothing loaded) is a single UNAVAILABLE row.
///
/// Producers derive the headline maxima from the fields exactly
/// (displacement magnitude folded from `0.0`, von Mises and
/// `|axial|` likewise; the load-path ranking is a stable sort by
/// descending von Mises, top five), and serde round-trips `f64`
/// exactly, so every recomputation here must agree bit-for-bit: a
/// mismatch names the field and both values instead of presenting
/// the stored maximum as field-backed. Empty fields make the
/// field-derived maximum UNAVAILABLE (the stored value is then
/// unverified, never back-filled), field sizes that disagree with
/// the mesh warn, non-finite field entries are counted and never
/// rendered, an absent yield safety factor stays UNAVAILABLE (and a
/// recorded factor the stored peak maxima cannot produce, or whose
/// derivation they leave unverifiable, is refused), and
/// the load-path summary renders verbatim only when it still
/// matches the summary producers derive from the stored stresses.
/// Each element row is likewise bound to its stored Voigt stress:
/// producers write axial as `voigt[0]` and von Mises, principals
/// and Tresca as `stress_invariants(voigt)` exactly (thermal's
/// uniaxial row is the same identity), so a finite derived value
/// that disagrees is named INVALID and every figure derived from
/// it (its headline maximum, the load path and summary for von
/// Mises, the safety factor for either peak) is withheld instead
/// of rendering as fact. Element identity is bound the same way:
/// producers emit one stress row per mesh element in mesh order
/// carrying that element's id (the workflow loader refuses any
/// other sequence), so a same-length field with duplicated,
/// foreign or reordered ids is INVALID and every row that names
/// or ranks elements — both stress maxima, the load path and
/// summary, the safety factor — is withheld. The resultants are
/// bound the same way: producers gate every persisted result on
/// `EquilibriumReport::passed`, so finite reaction/applied sums
/// that do not cancel within that scale-aware tolerance are
/// INVALID and render only as recorded, never as a balanced
/// result (a non-finite sum keeps its unavailable row instead).
pub fn result_field_rows(
    results: Option<&StructResults>,
    mesh: Option<&StructMesh>,
) -> Vec<DisplayRow> {
    let Some(r) = results else {
        return vec![row(
            "Result fields",
            "UNAVAILABLE — no results loaded; field sizes, headline maxima \
             and load path are not assumed.",
            RowTone::Warning,
        )];
    };
    let mut rows = Vec::new();

    // Element identity against the embedded mesh. Producers emit
    // one stress row per mesh element, in mesh order, carrying that
    // element's id, and the workflow loader refuses a saved result
    // whose stress ids differ from the mesh ids in order. A
    // same-length field with duplicated, foreign or reordered ids
    // therefore does not belong to this mesh, however internally
    // consistent it is. A different length is the size mismatch
    // below, not identity.
    let element_identity_mismatch = mesh.is_some_and(|m| {
        r.element_stresses.len() == m.elements.len()
            && r.element_stresses
                .iter()
                .map(|e| e.element_id)
                .ne(m.elements.iter().map(|e| e.id))
    });

    // Field sizes against the embedded mesh.
    let sizes = format!(
        "{} nodal displacement entries, {} element stress entries",
        r.nodal_displacements_m.len(),
        r.element_stresses.len()
    );
    match mesh {
        Some(m)
            if r.nodal_displacements_m.len() == m.nodes.len()
                && r.element_stresses.len() == m.elements.len()
                && !element_identity_mismatch =>
        {
            rows.push(row(
                "Field sizes",
                format!(
                    "{sizes}; mesh has {} nodes, {} elements — sizes match",
                    m.nodes.len(),
                    m.elements.len()
                ),
                RowTone::Ok,
            ));
        }
        Some(m)
            if r.nodal_displacements_m.len() == m.nodes.len()
                && r.element_stresses.len() == m.elements.len() =>
        {
            rows.push(row(
                "Field sizes",
                format!(
                    "{sizes}; mesh has {} nodes, {} elements — counts \
                     match but element identity does not (see below), so \
                     the fields do not belong to this mesh",
                    m.nodes.len(),
                    m.elements.len()
                ),
                RowTone::Warning,
            ));
        }
        Some(m) => rows.push(row(
            "Field sizes",
            format!(
                "{sizes}; MISMATCH — mesh has {} nodes, {} elements, so the \
                 fields do not belong to this mesh (or were truncated)",
                m.nodes.len(),
                m.elements.len()
            ),
            RowTone::Warning,
        )),
        None => rows.push(row(
            "Field sizes",
            format!(
                "{sizes}; mesh UNAVAILABLE — sizes cannot be checked against \
                 a mesh, agreement is not assumed"
            ),
            RowTone::Warning,
        )),
    }

    if element_identity_mismatch {
        rows.push(row(
            "Element identity",
            "INVALID — element stress ids do not match the mesh \
             element ids in order (duplicated, foreign or reordered), \
             so the stresses were edited or grafted from another run; \
             figures that name or rank elements are not shown as fact",
            RowTone::Warning,
        ));
    }

    // Non-finite entries, counted across every stored field value.
    let nonfinite_disp = r
        .nodal_displacements_m
        .iter()
        .flat_map(|u| u.iter())
        .filter(|c| !c.is_finite())
        .count();
    let nonfinite_stress = r
        .element_stresses
        .iter()
        .flat_map(|e| {
            [
                e.axial_strain,
                e.axial_stress_pa,
                e.von_mises_pa,
                e.tresca_pa,
            ]
            .into_iter()
            .chain(e.principal_stresses_pa)
            .chain(e.voigt_stress_pa)
        })
        .filter(|c| !c.is_finite())
        .count();
    if nonfinite_disp + nonfinite_stress == 0 {
        rows.push(row(
            "Field finiteness",
            "all stored displacement and stress values are finite",
            RowTone::Ok,
        ));
    } else {
        rows.push(row(
            "Field finiteness",
            format!(
                "INVALID — {nonfinite_disp} non-finite displacement \
                 component(s), {nonfinite_stress} non-finite stress \
                 value(s); maxima below exclude them and must not be \
                 read as complete"
            ),
            RowTone::Warning,
        ));
    }

    // Element rows against their stored Voigt stress, exact
    // agreement. A non-finite stored value is already counted by
    // the finiteness row and skipped here; a row whose Voigt
    // stress is non-finite cannot be recomputed and is likewise
    // left to that row. Consistent rows add nothing, so their
    // display is byte-identical to before this guard.
    let mut stress_issues: Vec<String> = Vec::new();
    let mut von_mises_inconsistent = false;
    let mut axial_inconsistent = false;
    for e in &r.element_stresses {
        if e.voigt_stress_pa.iter().any(|c| !c.is_finite()) {
            continue;
        }
        let (von_mises, principal, tresca) =
            blackbird_structures::element::stress_invariants(e.voigt_stress_pa);
        for (field, stored, recomputed) in [
            ("axial_stress_pa", e.axial_stress_pa, e.voigt_stress_pa[0]),
            ("von_mises_pa", e.von_mises_pa, von_mises),
            ("tresca_pa", e.tresca_pa, tresca),
        ] {
            if stored.is_finite() && stored != recomputed {
                stress_issues.push(format!("element {} {field}", e.element_id));
                von_mises_inconsistent |= field == "von_mises_pa";
                axial_inconsistent |= field == "axial_stress_pa";
            }
        }
        if e.principal_stresses_pa.iter().all(|c| c.is_finite())
            && e.principal_stresses_pa != principal
        {
            stress_issues.push(format!("element {} principal_stresses_pa", e.element_id));
        }
    }
    if !stress_issues.is_empty() {
        rows.push(row(
            "Element stress consistency",
            format!(
                "INVALID — {} disagree(s) with the stored Voigt stress \
                 producers derive them from exactly, so the row(s) were \
                 edited or grafted from another run; figures derived \
                 from them are not shown as fact",
                stress_issues.join(", ")
            ),
            RowTone::Warning,
        ));
    }

    // Headline maxima, stored vs field-derived, exact agreement.
    let magnitude = |u: [f64; 3]| (u[0].powi(2) + u[1].powi(2) + u[2].powi(2)).sqrt();
    let field_disp = r
        .nodal_displacements_m
        .iter()
        .enumerate()
        .filter(|(_, u)| u.iter().all(|c| c.is_finite()))
        .fold(None::<(usize, f64)>, |best, (i, u)| {
            let m = magnitude(*u);
            match best {
                Some((_, b)) if b >= m => best,
                _ => Some((i, m)),
            }
        });
    let maximum_row = |label: &str,
                       stored: f64,
                       field: Option<(String, f64)>,
                       scale: f64,
                       decimals: usize,
                       unit: &str,
                       si_unit: &str|
     -> DisplayRow {
        let (stored_text, stored_tone) =
            receipt_maximum_text(stored, scale, decimals, unit, si_unit);
        match field {
            None => row(
                label,
                format!(
                    "stored {stored_text}; field-derived UNAVAILABLE — the \
                     field is empty or wholly non-finite, so the stored \
                     maximum is unverified"
                ),
                RowTone::Warning,
            ),
            Some((where_, derived)) => {
                let (derived_text, _) =
                    receipt_maximum_text(derived, scale, decimals, unit, si_unit);
                if stored == derived {
                    row(
                        label,
                        format!(
                            "{stored_text} at {where_} — matches the stored \
                             field exactly"
                        ),
                        stored_tone,
                    )
                } else {
                    row(
                        label,
                        format!(
                            "MISMATCH — stored {stored_text} vs field-derived \
                             {derived_text} at {where_}; producers derive \
                             this maximum from the field exactly, so one \
                             was edited or grafted from another run"
                        ),
                        RowTone::Warning,
                    )
                }
            }
        }
    };
    rows.push(maximum_row(
        "Max displacement (field)",
        r.max_displacement_m,
        field_disp.map(|(i, m)| (format!("node entry {i}"), m.max(0.0))),
        1e3,
        4,
        "mm",
        "m",
    ));
    let field_peak = |pick: fn(&blackbird_structures::recover::ElementStressResult) -> f64| {
        r.element_stresses
            .iter()
            .filter(|e| pick(e).is_finite())
            .fold(None::<(usize, f64)>, |best, e| {
                let v = pick(e);
                match best {
                    Some((_, b)) if b >= v => best,
                    _ => Some((e.element_id, v)),
                }
            })
            .map(|(id, v)| {
                if v < 0.0 {
                    // Producers fold from 0.0, so an all-negative
                    // field derives 0 at no element.
                    (
                        "no element (every recorded value is negative)".to_string(),
                        0.0,
                    )
                } else {
                    (format!("element {id}"), v)
                }
            })
    };
    if element_identity_mismatch {
        rows.push(row(
            "Max von Mises (field)",
            "INVALID — element stress ids do not match the mesh \
             elements in order, so the peak cannot be attributed to \
             an element of this mesh and is not shown as fact",
            RowTone::Warning,
        ));
    } else if von_mises_inconsistent {
        rows.push(row(
            "Max von Mises (field)",
            "INVALID — a stored element von Mises disagrees with its \
             Voigt stress, so neither it nor the stored maximum is \
             shown as fact",
            RowTone::Warning,
        ));
    } else {
        rows.push(maximum_row(
            "Max von Mises (field)",
            r.max_von_mises_pa,
            field_peak(|e| e.von_mises_pa),
            1e-6,
            3,
            "MPa",
            "Pa",
        ));
    }
    if element_identity_mismatch {
        rows.push(row(
            "Max abs axial stress (field)",
            "INVALID — element stress ids do not match the mesh \
             elements in order, so the peak cannot be attributed to \
             an element of this mesh and is not shown as fact",
            RowTone::Warning,
        ));
    } else if axial_inconsistent {
        rows.push(row(
            "Max abs axial stress (field)",
            "INVALID — a stored element axial stress disagrees with \
             its Voigt stress, so neither it nor the stored maximum \
             is shown as fact",
            RowTone::Warning,
        ));
    } else {
        rows.push(maximum_row(
            "Max abs axial stress (field)",
            r.max_abs_axial_stress_pa,
            field_peak(|e| e.axial_stress_pa.abs()),
            1e-6,
            3,
            "MPa",
            "Pa",
        ));
    }

    // Yield safety factor: absent stays absent. Producers record a
    // factor only when the peak stress — the larger of the two
    // stored maxima — is positive, so a recorded factor beside two
    // finite non-positive maxima was edited or grafted; beside a
    // non-finite maximum its derivation is unverifiable from the
    // stored maxima. Either way the number is not shown as fact.
    match r.min_safety_factor_yield {
        Some(fos)
            if fos.is_finite()
                && fos > 0.0
                && r.max_von_mises_pa.is_finite()
                && r.max_abs_axial_stress_pa.is_finite()
                && r.max_von_mises_pa <= 0.0
                && r.max_abs_axial_stress_pa <= 0.0 =>
        {
            rows.push(row(
                "Min safety factor (yield)",
                "INVALID — a factor is recorded but both stored peak \
                 maxima are non-positive; producers record none at zero \
                 peak stress, so it was edited or grafted and is not \
                 shown",
                RowTone::Warning,
            ))
        }
        Some(fos)
            if fos.is_finite()
                && fos > 0.0
                && (!r.max_von_mises_pa.is_finite() || !r.max_abs_axial_stress_pa.is_finite()) =>
        {
            rows.push(row(
                "Min safety factor (yield)",
                "UNAVAILABLE — a factor is recorded but a stored peak \
                 maximum is non-finite, so its derivation is unverifiable \
                 from the stored maxima; not shown as fact",
                RowTone::Warning,
            ))
        }
        Some(fos) if fos.is_finite() && fos > 0.0 && element_identity_mismatch => {
            rows.push(row(
                "Min safety factor (yield)",
                "UNAVAILABLE — element stress ids do not match the mesh \
                 elements in order, so the factor's peak-stress \
                 derivation is unverifiable for this mesh; not shown \
                 as fact",
                RowTone::Warning,
            ))
        }
        Some(fos)
            if fos.is_finite() && fos > 0.0 && (von_mises_inconsistent || axial_inconsistent) =>
        {
            rows.push(row(
                "Min safety factor (yield)",
                "UNAVAILABLE — a stored element peak stress disagrees \
                 with its Voigt stress, so the factor's derivation is \
                 unverifiable; not shown as fact",
                RowTone::Warning,
            ))
        }
        Some(fos) if fos.is_finite() && fos > 0.0 => rows.push(row(
            "Min safety factor (yield)",
            format!("{fos:.4}"),
            RowTone::Neutral,
        )),
        Some(_) => rows.push(row(
            "Min safety factor (yield)",
            "INVALID — recorded value is non-finite or non-positive; not \
             rendered as a factor of safety",
            RowTone::Warning,
        )),
        None => rows.push(row(
            "Min safety factor (yield)",
            "UNAVAILABLE — none recorded (no strength block, or zero peak \
             stress); not assumed",
            RowTone::Warning,
        )),
    }

    // Resultants as recorded (equilibrium rows show only the
    // normalised residuals), bound to the equilibrium gate every
    // producer applies before persisting: finite sums that do not
    // cancel within the scale-aware tolerance are INVALID. Each
    // pair is judged on its own, so an unbalanced force pair does
    // not taint balanced moments or vice versa. A pair carrying a
    // non-finite component keeps the unavailable row
    // `resultant_text` gives it; the residual of a non-finite sum
    // proves nothing beyond that.
    let equilibrium = EquilibriumReport::new(
        r.applied_load_sum_n,
        r.reaction_sum_n,
        r.applied_load_moment_sum_nm,
        r.reaction_moment_sum_nm,
    );
    let pair_balanced = |a: [f64; 3], b: [f64; 3], passed: bool| {
        passed || a.iter().chain(b.iter()).any(|c| !c.is_finite())
    };
    let force_balanced = pair_balanced(
        r.applied_load_sum_n,
        r.reaction_sum_n,
        equilibrium.force_passed,
    );
    let moment_balanced = pair_balanced(
        r.applied_load_moment_sum_nm,
        r.reaction_moment_sum_nm,
        equilibrium.moment_passed,
    );
    let residual_text = |normalised: f64| {
        if normalised.is_finite() {
            format!("normalised residual {normalised:.3e}")
        } else {
            "non-finite normalised residual".to_string()
        }
    };
    for (label, v, unit, balanced, normalised) in [
        (
            "Reaction sum",
            r.reaction_sum_n,
            "N",
            force_balanced,
            equilibrium.normalised_force_residual,
        ),
        (
            "Applied load sum",
            r.applied_load_sum_n,
            "N",
            force_balanced,
            equilibrium.normalised_force_residual,
        ),
        (
            "Reaction moment sum",
            r.reaction_moment_sum_nm,
            "N·m",
            moment_balanced,
            equilibrium.normalised_moment_residual,
        ),
        (
            "Applied load moment sum",
            r.applied_load_moment_sum_nm,
            "N·m",
            moment_balanced,
            equilibrium.normalised_moment_residual,
        ),
    ] {
        let (text, tone) = resultant_text(v, unit);
        if balanced {
            rows.push(row(label, text, tone));
        } else {
            rows.push(row(
                label,
                format!(
                    "INVALID — recorded {text}; the reaction and applied \
                     sums do not cancel within the equilibrium tolerance \
                     ({}, tol {:.1e}) producers gate on, so they were \
                     edited or grafted from another run and are not a \
                     balanced result",
                    residual_text(normalised),
                    blackbird_structures::workflow::EQUILIBRIUM_REL_TOL
                ),
                RowTone::Warning,
            ));
        }
    }

    // Load path as recorded, cross-checked against the ranking the
    // producers derive from the element stresses.
    let mut ranked: Vec<(usize, f64)> = r
        .element_stresses
        .iter()
        .map(|e| (e.element_id, e.von_mises_pa))
        .collect();
    ranked.sort_by(|a, b| b.1.total_cmp(&a.1));
    let expected_top: Vec<usize> = ranked.iter().take(5).map(|x| x.0).collect();
    let (peak_text, _) = receipt_maximum_text(r.load_path.peak_von_mises_pa, 1e-6, 3, "MPa", "Pa");
    if element_identity_mismatch {
        rows.push(row(
            "Load path",
            "INVALID — element stress ids do not match the mesh \
             elements in order, so the recorded ranking names \
             elements this mesh does not carry in that order and is \
             not shown as fact",
            RowTone::Warning,
        ));
    } else if von_mises_inconsistent {
        rows.push(row(
            "Load path",
            "INVALID — a stored element von Mises disagrees with its \
             Voigt stress, so the recorded ranking and peak are not \
             shown as fact",
            RowTone::Warning,
        ));
    } else if r.load_path.top_element_ids == expected_top
        && r.load_path.peak_von_mises_pa == r.max_von_mises_pa
    {
        rows.push(row(
            "Load path",
            format!(
                "top elements {:?}, peak {peak_text} — matches the stored \
                 element stresses exactly",
                r.load_path.top_element_ids
            ),
            RowTone::Neutral,
        ));
    } else {
        let (stored_max_text, _) = receipt_maximum_text(r.max_von_mises_pa, 1e-6, 3, "MPa", "Pa");
        rows.push(row(
            "Load path",
            format!(
                "MISMATCH — recorded top elements {:?}, peak {peak_text}; \
                 the stored element stresses rank {:?} with stored max von \
                 Mises {stored_max_text}, so the load path was edited or \
                 grafted from another run",
                r.load_path.top_element_ids, expected_top
            ),
            RowTone::Warning,
        ));
    }
    // The peak producers fold from the element stresses (from 0.0,
    // as the workflow validator recomputes it), not the recorded
    // maximum: a summary claiming a peak no stored element carries
    // is refused even if it agrees with an edited
    // `max_von_mises_pa`.
    let derived_peak = r
        .element_stresses
        .iter()
        .fold(0.0_f64, |acc, e| acc.max(e.von_mises_pa));
    let summary_matches = !element_identity_mismatch
        && !von_mises_inconsistent
        && derived_peak.is_finite()
        && (r.load_path.summary
            == format!(
                "peak von Mises {:.3} MPa; primary load path carried by elements {:?}",
                derived_peak * 1e-6,
                expected_top
            )
            || r.load_path.summary
                == format!(
                    "thermal stress peak {:.3} MPa; highest-stressed elements {:?}",
                    derived_peak * 1e-6,
                    expected_top
                ));
    if r.load_path.summary.trim().is_empty() {
        rows.push(row(
            "Load path summary",
            "UNAVAILABLE — recorded summary is empty; not reconstructed",
            RowTone::Warning,
        ));
    } else if summary_matches {
        // Both producers (structural recover, thermal) derive the
        // summary from the peak and the top-five ranking exactly, so
        // only a summary that still derives that way from the stored
        // stresses renders verbatim. Deliberately unguarded: the
        // summary carries the peak at 0.001 MPa precision, so a
        // summary written for a peak that rounds to the same text is
        // indistinguishable — and truthful at the precision shown.
        rows.push(row(
            "Load path summary",
            r.load_path.summary.clone(),
            RowTone::Neutral,
        ));
    } else {
        rows.push(row(
            "Load path summary",
            "UNAVAILABLE — recorded summary does not match the summary \
             producers derive from the stored element stresses, so it was \
             edited or grafted from another run; its figures are not shown \
             as fact.",
            RowTone::Warning,
        ));
    }
    rows
}

/// Singular regions named from a loaded result's own scene data
/// (PLAN_12H §10.5), plus every naming that data cannot support.
///
/// `regions` feeds `summarize_element_stress` so the
/// away-from-singular maximum is computed against named regions
/// instead of staying UNAVAILABLE. `unavailable` names, with reasons,
/// what could not be named — never silently dropped, because an
/// unnamed singularity (above all a re-entrant corner) can still
/// carry the away-from-singular maximum.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct SingularRegionNaming {
    pub regions: Vec<SingularRegion>,
    pub unavailable: Vec<String>,
}

/// Sorted unique ids of elements touching any of `nodes`.
fn elements_touching(mesh: &StructMesh, nodes: &BTreeSet<usize>) -> Vec<usize> {
    let mut ids: Vec<usize> = mesh
        .elements
        .iter()
        .filter(|e| e.nodes.iter().any(|n| nodes.contains(n)))
        .map(|e| e.id)
        .collect();
    ids.sort_unstable();
    ids.dedup();
    ids
}

/// ` (CAD face <id>)` when a face binding maps the surface group to a
/// kernel face, else empty — the caller records the missing
/// association in `unavailable` rather than inventing an id.
fn cad_face_suffix(face_bindings: &[FaceMeshBinding], surface_group: &str) -> Option<usize> {
    face_bindings
        .iter()
        .find(|b| b.surface_group == surface_group)
        .map(|b| b.kernel_face_id)
}

/// Junction-edge regions for one boundary-condition/load node set:
/// the mesh `node_sets` are the Gmsh surface groups (`face_<tag>`),
/// so a group lying entirely inside `bc_nodes` is a support/load
/// face, and its nodes that also belong to a group outside the BC
/// set are the support/load-to-free-surface junction edge — the
/// classic fixed-edge / traction-discontinuity singularity line.
/// One region per such face, named by surface group and CAD face id
/// where a binding exists. `Err(reason)` when the junction cannot
/// be isolated from the data (no node sets, no group inside the BC
/// set, or no shared edge nodes); the caller then falls back to a
/// labelled adjacent-element exclusion or UNAVAILABLE.
fn junction_edge_regions(
    kind: &str,
    bc_nodes: &BTreeSet<usize>,
    mesh: &StructMesh,
    face_bindings: &[FaceMeshBinding],
    unavailable: &mut Vec<String>,
) -> Result<Vec<SingularRegion>, String> {
    if mesh.node_sets.is_empty() {
        return Err(
            "the scene mesh carries no node sets (surface groups), so no \
             support/load face or junction edge can be identified"
                .to_string(),
        );
    }
    let mut groups: Vec<(&String, &Vec<usize>)> = mesh
        .node_sets
        .iter()
        .filter(|(_, nodes)| !nodes.is_empty() && nodes.iter().all(|n| bc_nodes.contains(n)))
        .collect();
    groups.sort_by(|a, b| a.0.cmp(b.0));
    if groups.is_empty() {
        return Err(format!(
            "no mesh node set (surface group) lies entirely inside the {kind} \
             node set, so the {kind} face cannot be identified"
        ));
    }
    let mut regions = Vec::new();
    for (group, nodes) in &groups {
        let edge_nodes: BTreeSet<usize> = nodes
            .iter()
            .copied()
            .filter(|node| {
                mesh.node_sets.iter().any(|(other, other_nodes)| {
                    other != *group
                        && other_nodes.contains(node)
                        && !other_nodes.iter().all(|n| bc_nodes.contains(n))
                })
            })
            .collect();
        if edge_nodes.is_empty() {
            continue;
        }
        let element_ids = elements_touching(mesh, &edge_nodes);
        if element_ids.is_empty() {
            unavailable.push(format!(
                "{kind} edge · {group}: {} junction node(s) touch no mesh \
                 element, so no region is named for this face",
                edge_nodes.len()
            ));
            continue;
        }
        let label = match cad_face_suffix(face_bindings, group) {
            Some(kernel_face_id) => {
                format!("{kind} edge · {group} (CAD face {kernel_face_id})")
            }
            None => {
                unavailable.push(format!(
                    "{kind} edge · {group}: CAD-face association UNAVAILABLE \
                     — no face binding maps this surface group to a kernel \
                     face id; the region is named by surface group only"
                ));
                format!("{kind} edge · {group}")
            }
        };
        regions.push(SingularRegion { label, element_ids });
    }
    if regions.is_empty() {
        return Err(format!(
            "the {kind} surface group(s) {} share no edge nodes with any \
             non-{kind} surface group, so no junction edge can be isolated",
            groups
                .iter()
                .map(|(name, _)| name.as_str())
                .collect::<Vec<_>>()
                .join(", ")
        ));
    }
    Ok(regions)
}

/// One BC/load kind's regions: junction edges where the data
/// isolates them, else a conservative adjacent-element exclusion
/// (elements touching the BC/load nodes) labelled as exactly that —
/// an exclusion zone around the support/load, not a claim that
/// every such element is singular. UNAVAILABLE when the nodes touch
/// no element at all.
fn bc_regions(
    kind: &str,
    bc_nodes: &BTreeSet<usize>,
    mesh: &StructMesh,
    face_bindings: &[FaceMeshBinding],
    unavailable: &mut Vec<String>,
) -> Vec<SingularRegion> {
    let outside = bc_nodes.iter().filter(|&&n| n >= mesh.nodes.len()).count();
    if outside > 0 {
        unavailable.push(format!(
            "{kind}: {outside} node(s) lie outside the mesh ({} nodes) and \
             name no region; only in-mesh nodes are used",
            mesh.nodes.len()
        ));
    }
    match junction_edge_regions(kind, bc_nodes, mesh, face_bindings, unavailable) {
        Ok(regions) => regions,
        Err(reason) => {
            let element_ids = elements_touching(mesh, bc_nodes);
            if element_ids.is_empty() {
                unavailable.push(format!(
                    "{kind} region UNAVAILABLE — {reason}; and the {kind} \
                     nodes touch no mesh element, so no adjacent-element \
                     exclusion can be named either"
                ));
                Vec::new()
            } else {
                vec![SingularRegion {
                    label: format!(
                        "{kind}-adjacent elements (junction edge not isolated: {reason})"
                    ),
                    element_ids,
                }]
            }
        }
    }
}

/// Names singular regions from a loaded workflow result's scene,
/// face bindings and provenance — existing data only, nothing
/// invented:
///
/// - **Support edges** per constraint kind (fixed / pinned /
///   symmetry / Dirichlet): junction-edge elements of the support
///   surface group(s), named by group + CAD face id where bound.
/// - **Load edges** likewise from the nonzero point-load nodes
///   (workflow loads are integrated over a face, so their nodes
///   cover the load surface group); a single loaded node is named
///   as the point load it is.
/// - **Face-pressure / beam-load elements** by their exact scene
///   element ids.
/// - Where a junction edge cannot be isolated, a labelled
///   adjacent-element exclusion stands in (see [`bc_regions`]).
///
/// Explicitly UNAVAILABLE, with reasons in `unavailable`:
/// re-entrant/sharp corners (results carry no CAD edge/dihedral
/// data — face bindings map faces to surface groups only) and
/// persistent CAD face names (provenance lists fixed/load names and
/// bindings map groups to kernel ids, but no name-to-group mapping
/// is persisted, so a name cannot be attached to a group honestly).
pub fn singular_region_naming(
    scene: &StructScene,
    face_bindings: &[FaceMeshBinding],
    provenance: Option<&AnalysisProvenance>,
) -> SingularRegionNaming {
    let mesh = &scene.mesh;
    let mut naming = SingularRegionNaming::default();
    let unavailable = &mut naming.unavailable;

    // Supports, grouped by constraint kind so labels say which.
    let mut fixed = BTreeSet::new();
    let mut pinned = BTreeSet::new();
    let mut symmetry = BTreeSet::new();
    for preset in &scene.constraint_presets {
        match preset {
            ConstraintPreset::Fixed { nodes } => fixed.extend(nodes.iter().copied()),
            ConstraintPreset::Pinned { nodes } => pinned.extend(nodes.iter().copied()),
            ConstraintPreset::Symmetry { nodes, .. } => symmetry.extend(nodes.iter().copied()),
        }
    }
    let dirichlet: BTreeSet<usize> = scene.dirichlet_bcs.iter().map(|bc| bc.node).collect();
    let supports: [(&str, &BTreeSet<usize>); 4] = [
        ("fixed support", &fixed),
        ("pinned support", &pinned),
        ("symmetry support", &symmetry),
        ("constrained (Dirichlet) support", &dirichlet),
    ];
    if supports.iter().all(|(_, nodes)| nodes.is_empty()) {
        unavailable.push(
            "support region UNAVAILABLE — the scene carries no constraint \
             presets or Dirichlet BCs, so no support face or edge can be named"
                .to_string(),
        );
    }
    for (kind, nodes) in supports {
        if !nodes.is_empty() {
            naming
                .regions
                .extend(bc_regions(kind, nodes, mesh, face_bindings, unavailable));
        }
    }

    // Loads: nonzero nodal forces/moments.
    let loaded: BTreeSet<usize> = scene
        .point_loads
        .iter()
        .filter(|load| {
            load.force
                .iter()
                .chain(load.moment.iter())
                .any(|v| *v != 0.0)
        })
        .map(|load| load.node)
        .collect();
    if loaded.len() == 1 {
        let node = *loaded.iter().next().expect("one loaded node");
        let element_ids = elements_touching(mesh, &loaded);
        if element_ids.is_empty() {
            unavailable.push(format!(
                "point-load region UNAVAILABLE — the loaded node {node} \
                 touches no mesh element"
            ));
        } else {
            naming.regions.push(SingularRegion {
                label: format!("point load · node {node}"),
                element_ids,
            });
        }
    } else if !loaded.is_empty() {
        naming.regions.extend(bc_regions(
            "load",
            &loaded,
            mesh,
            face_bindings,
            unavailable,
        ));
    }

    // Element-addressed loads, by exact scene element id.
    for (kind, ids) in [
        (
            "face-pressure",
            scene
                .face_pressures
                .iter()
                .map(|load| load.element_id)
                .collect::<BTreeSet<_>>(),
        ),
        (
            "distributed beam-load",
            scene
                .beam_loads
                .iter()
                .map(|load| load.element_id)
                .collect::<BTreeSet<_>>(),
        ),
    ] {
        if ids.is_empty() {
            continue;
        }
        let mesh_ids: BTreeSet<usize> = mesh.elements.iter().map(|e| e.id).collect();
        let (known, unknown): (Vec<usize>, Vec<usize>) =
            ids.into_iter().partition(|id| mesh_ids.contains(id));
        if !unknown.is_empty() {
            unavailable.push(format!(
                "{kind} region: element id(s) {unknown:?} are not in the \
                 mesh and name no region"
            ));
        }
        if !known.is_empty() {
            naming.regions.push(SingularRegion {
                label: format!("{kind} elements"),
                element_ids: known,
            });
        }
    }
    if loaded.is_empty() && scene.face_pressures.is_empty() && scene.beam_loads.is_empty() {
        unavailable.push(
            "load region UNAVAILABLE — the scene carries no nonzero point, \
             face-pressure or beam loads, so no load face, edge or point \
             can be named"
                .to_string(),
        );
    }

    // What the results format cannot name, stated every time so the
    // away-from-singular maximum is never read as corner-free.
    unavailable.push(
        "re-entrant/sharp-corner regions UNAVAILABLE — loaded results carry \
         no CAD edge or dihedral data (face bindings map faces to surface \
         groups only), so corner elements cannot be identified; the max \
         away from named regions may still sit at an unnamed corner and \
         must not be read as converged"
            .to_string(),
    );
    match provenance {
        Some(p) if !p.fixed_face_names.is_empty() || !p.load_face_names.is_empty() => {
            unavailable.push(format!(
                "persistent CAD face names UNAVAILABLE for region labels — \
                 provenance records fixed face(s) [{}] and load face(s) [{}], \
                 but no name-to-surface-group mapping is persisted, so a \
                 name cannot be attached to a group honestly; regions are \
                 named by surface group / CAD face id instead",
                p.fixed_face_names.join(", "),
                p.load_face_names.join(", ")
            ));
        }
        Some(_) => {}
        None => unavailable.push(
            "persistent CAD face names UNAVAILABLE — the results carry no \
             provenance block recording fixed/load face names"
                .to_string(),
        ),
    }
    naming
}

/// Region-naming rows shown under the stress-singularity summary:
/// which regions were named from the loaded scene data (the summary
/// rows above give each region's peak), and every naming that is
/// UNAVAILABLE with its reason. `None` (nothing loaded) is
/// UNAVAILABLE and names nothing.
///
/// The producer ([`singular_region_naming`]) guarantees every
/// named region a non-blank label, unique across the naming
/// (labels are built from the distinct support/load kind, surface
/// group, or load form), and a non-empty, sorted, duplicate-free
/// element id list; and it always records at least the
/// re-entrant/sharp-corner UNAVAILABLE reason, each reason
/// non-blank and recorded once. A naming breaking those
/// invariants renders the affected row UNAVAILABLE with a warning
/// tone and no region count/list as fact, while unaffected rows
/// still render; an empty unavailable list gets its own
/// UNAVAILABLE row rather than implying every naming succeeded.
/// Deliberately not guarded: region element ids against any mesh
/// (the naming rows carry no mesh to check them against).
pub fn singular_region_naming_rows(naming: Option<&SingularRegionNaming>) -> Vec<DisplayRow> {
    let Some(naming) = naming else {
        return vec![row(
            "Region naming",
            "UNAVAILABLE — no results loaded, so no singular regions are named.",
            RowTone::Warning,
        )];
    };
    let mut seen_labels = BTreeSet::new();
    let regions_valid = naming.regions.iter().all(|region| {
        !region.label.trim().is_empty()
            && seen_labels.insert(region.label.as_str())
            && !region.element_ids.is_empty()
            && region.element_ids.windows(2).all(|pair| pair[0] < pair[1])
    });
    let mut rows = vec![if regions_valid {
        row(
            "Region naming",
            if naming.regions.is_empty() {
                "no singular regions could be named from the loaded scene data; \
                 see UNAVAILABLE reasons below."
                    .to_string()
            } else {
                format!(
                    "{} region(s) named from the loaded scene data (support/load \
                     junction edges, point/element loads, or labelled \
                     adjacent-element exclusions — exclusion zones around \
                     BC/load discontinuities, not proof every listed element \
                     is singular): {}",
                    naming.regions.len(),
                    naming
                        .regions
                        .iter()
                        .map(|r| format!("{} ({} elements)", r.label, r.element_ids.len()))
                        .collect::<Vec<_>>()
                        .join("; ")
                )
            },
            if naming.regions.is_empty() {
                RowTone::Warning
            } else {
                RowTone::Neutral
            },
        )
    } else {
        row(
            "Region naming",
            "UNAVAILABLE — recorded region naming is inconsistent (a \
             region label is blank or duplicated, or a region names no \
             elements or carries duplicate/unsorted element ids); the \
             region count and list are not shown as fact and no region \
             is assumed named.",
            RowTone::Warning,
        )
    }];
    if naming.unavailable.is_empty() {
        rows.push(row(
            "Region naming unavailable",
            "UNAVAILABLE — recorded naming carries no unavailable \
             reasons; the producer always records at least the \
             re-entrant/sharp-corner naming it cannot support, so this \
             record is inconsistent and it is not assumed that every \
             singularity was named.",
            RowTone::Warning,
        ));
    }
    let mut seen_reasons = BTreeSet::new();
    for reason in &naming.unavailable {
        if reason.trim().is_empty() || !seen_reasons.insert(reason.as_str()) {
            rows.push(row(
                "Region naming unavailable",
                "UNAVAILABLE — recorded unavailable reason is blank or \
                 duplicated; the producer records each reason once and \
                 non-blank, so this record is inconsistent and no \
                 reason is invented.",
                RowTone::Warning,
            ));
        } else {
            rows.push(row(
                "Region naming unavailable",
                reason.clone(),
                RowTone::Warning,
            ));
        }
    }
    rows
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad_workspace::TopologyEntityKind;
    use blackbird_structures::workflow::{ConvergenceState, MaterialProvenance};
    use blackbird_structures::SingularRegionPeak;

    fn sel(name: &str, status: SelectionResolveStatus, id: Option<&str>) -> PersistentSelection {
        PersistentSelection {
            name: name.into(),
            kind: TopologyEntityKind::Face,
            kernel_id: id.map(str::to_string),
            status,
        }
    }

    #[test]
    fn blockers_beside_topology_name_each_unresolved_selection() {
        let sels = vec![
            sel(
                "FixedSupport_01",
                SelectionResolveStatus::Resolved,
                Some("Face9"),
            ),
            sel("LoadFace_01", SelectionResolveStatus::Lost, None),
            sel("PressureFace_01", SelectionResolveStatus::Ambiguous, None),
            sel("Ghost_01", SelectionResolveStatus::Resolved, None),
        ];
        let rows = topology_blocker_rows(&sels, &["material missing".to_string()]);
        assert_eq!(rows.len(), 4, "{rows:?}");
        assert!(rows[0].value.contains("LoadFace_01") && rows[0].value.contains("Lost"));
        assert!(rows[1].value.contains("Ambiguous"));
        assert!(rows[2].value.contains("no kernel id"));
        assert_eq!(rows[3].label, "Preflight");
        assert!(topology_blocker_rows(&sels[..1], &[]).is_empty());
    }

    #[test]
    fn equilibrium_missing_is_unknown_and_nonfinite_fails() {
        let rows = equilibrium_rows(None);
        assert!(rows[0].value.contains("UNKNOWN"));
        assert_eq!(rows[0].tone, RowTone::Warning);

        let good =
            EquilibriumReport::new([0.0, -100.0, 0.0], [0.0, 100.0, 0.0], [0.0; 3], [0.0; 3]);
        let rows = equilibrium_rows(Some(&good));
        assert!(rows[0].value.starts_with("PASS"), "{rows:?}");

        let bad = EquilibriumReport::new([0.0, -100.0, 0.0], [0.0, 90.0, 0.0], [0.0; 3], [0.0; 3]);
        let rows = equilibrium_rows(Some(&bad));
        assert!(rows[0].value.starts_with("FAIL"));
        assert_eq!(rows[1].tone, RowTone::Error);

        let mut nan = good.clone();
        nan.normalised_force_residual = f64::NAN;
        let rows = equilibrium_rows(Some(&nan));
        assert!(
            rows[0].value.starts_with("UNAVAILABLE"),
            "NaN beside a passing flag is inconsistent, never PASS: {rows:?}"
        );
        assert!(
            rows.iter().all(|r| !r.value.contains("NaN")),
            "NaN must never print as a number: {rows:?}"
        );
    }

    #[test]
    fn equilibrium_inconsistent_recorded_flags_render_unavailable_never_pass() {
        let good =
            EquilibriumReport::new([0.0, -100.0, 0.0], [0.0, 100.0, 0.0], [0.0; 3], [0.0; 3]);
        // Valid passing report renders exactly as before the guard.
        let rows = equilibrium_rows(Some(&good));
        assert_eq!(
            rows[0].value,
            "PASS — reactions cancel applied loads within tolerance."
        );
        assert_eq!(rows[0].tone, RowTone::Ok);
        assert_eq!(
            rows[1].value,
            "PASS · normalised 0.000e0 (tol 1.0e-6), |ΣF| tol 1.000e-4 N"
        );
        assert_eq!(
            rows[2].value,
            "PASS · normalised 0.000e0 (tol 1.0e-6), |ΣM| tol 1.000e-4 N·m"
        );

        let mut cases: Vec<(&str, EquilibriumReport)> = Vec::new();
        // Passing flags beside a normalised residual far above tol.
        let mut r = good.clone();
        r.normalised_force_residual = 1.0;
        cases.push(("passed=true, normalised=1.0", r));
        // Negative normalised residual (a magnitude ratio), passing
        // or failing flag alike.
        let mut r = good.clone();
        r.normalised_moment_residual = -1.0e-9;
        cases.push(("negative normalised, passing flag", r));
        let mut r = good.clone();
        r.normalised_force_residual = -0.5;
        r.force_passed = false;
        r.passed = false;
        cases.push(("negative normalised, failing flag", r));
        // Failing flag beside a within-tolerance normalised residual.
        let mut r = good.clone();
        r.force_passed = false;
        r.passed = false;
        cases.push(("force_passed=false, normalised=0", r));
        // Non-finite / non-positive tolerances.
        for tol in [f64::NAN, f64::INFINITY, 0.0, -1.0e-4] {
            let mut r = good.clone();
            r.force_tolerance_n = tol;
            cases.push(("bad force tolerance", r));
            let mut r = good.clone();
            r.moment_tolerance_nm = tol;
            cases.push(("bad moment tolerance", r));
        }
        // Overall flag not force-and-moment, both directions.
        let mut r = good.clone();
        r.passed = false;
        cases.push(("passed=false, both quantities pass", r));
        let mut r =
            EquilibriumReport::new([0.0, -100.0, 0.0], [0.0, 90.0, 0.0], [0.0; 3], [0.0; 3]);
        r.passed = true;
        cases.push(("passed=true, force fails", r));

        for (name, report) in &cases {
            let rows = equilibrium_rows(Some(report));
            assert_eq!(rows.len(), 3, "{name}: {rows:?}");
            for row in &rows {
                assert!(
                    row.value.starts_with("UNAVAILABLE"),
                    "{name}: inconsistent report must not render a verdict: {rows:?}"
                );
                assert_eq!(row.tone, RowTone::Warning, "{name}: {rows:?}");
                assert!(
                    !row.value.contains("PASS") && !row.value.contains("NaN"),
                    "{name}: no PASS/NaN in inconsistent rows: {rows:?}"
                );
            }
        }
    }

    #[test]
    fn equilibrium_derived_fields_must_match_resultant_vectors() {
        let good =
            EquilibriumReport::new([0.0, -100.0, 0.0], [0.0, 100.0, 0.0], [0.0; 3], [0.0; 3]);
        let mut cases: Vec<(&str, EquilibriumReport)> = Vec::new();
        // Reaction edited so the recorded vectors no longer cancel
        // (10 N imbalance), while the stored residual vector,
        // normalised residual and passing flags still claim PASS.
        let mut r = good.clone();
        r.reaction_force_n[1] = 90.0;
        cases.push(("reaction edited, stored derived fields claim PASS", r));
        // Residual vector edited alone; normalised/flags untouched.
        let mut r = good.clone();
        r.force_residual_n[1] = 10.0;
        cases.push(("residual vector edited alone", r));
        // Moment reaction edited; stored moment derived fields claim PASS.
        let mut r = good.clone();
        r.reaction_moment_nm[2] = 5.0;
        cases.push(("moment reaction edited, derived fields claim PASS", r));
        // Tolerance the producer cannot record for these vectors
        // (scale 100 N, so 1.000e-4 N exactly; also below the
        // 1.0e-6 floor a unit scale gives).
        let mut r = good.clone();
        r.force_tolerance_n = 5.0e-5;
        cases.push(("force tolerance not derived from vectors", r));
        let mut r = good.clone();
        r.moment_tolerance_nm = 1.0e-9;
        cases.push(("moment tolerance below producer floor", r));

        for (name, report) in &cases {
            let rows = equilibrium_rows(Some(report));
            assert_eq!(rows.len(), 3, "{name}: {rows:?}");
            for row in &rows {
                assert!(
                    row.value.starts_with("UNAVAILABLE"),
                    "{name}: derived fields disagreeing with the recorded \
                     vectors must not render a verdict: {rows:?}"
                );
                assert_eq!(row.tone, RowTone::Warning, "{name}: {rows:?}");
                assert!(
                    !row.value.contains("PASS"),
                    "{name}: no PASS in inconsistent rows: {rows:?}"
                );
            }
        }
    }

    #[test]
    fn equilibrium_consistent_failure_still_renders_fail_with_numbers() {
        // Genuinely failing but self-consistent: FAIL with numbers.
        let bad = EquilibriumReport::new([0.0, -100.0, 0.0], [0.0, 90.0, 0.0], [0.0; 3], [0.0; 3]);
        let rows = equilibrium_rows(Some(&bad));
        assert_eq!(
            rows[0].value,
            "FAIL — reactions do not cancel applied loads within tolerance."
        );
        assert_eq!(rows[0].tone, RowTone::Error);
        assert_eq!(
            rows[1].value,
            "FAIL · normalised 1.000e-1 (tol 1.0e-6), |ΣF| tol 1.000e-4 N"
        );
        assert_eq!(rows[1].tone, RowTone::Error);
        assert!(rows[2].value.starts_with("PASS"), "{rows:?}");

        // Producer-consistent non-finite residual: failing flags, so
        // FAIL, but NaN itself never prints as a number.
        let nan = EquilibriumReport::new(
            [0.0, -100.0, 0.0],
            [f64::NAN, 100.0, 0.0],
            [0.0; 3],
            [0.0; 3],
        );
        assert!(!nan.passed && !nan.force_passed);
        let rows = equilibrium_rows(Some(&nan));
        assert!(rows[0].value.starts_with("FAIL"), "{rows:?}");
        assert_eq!(rows[1].tone, RowTone::Error);
        assert!(
            rows[1].value.starts_with("FAIL · normalised UNAVAILABLE"),
            "{rows:?}"
        );
        assert!(
            rows.iter().all(|r| !r.value.contains("NaN")),
            "NaN must never print as a number: {rows:?}"
        );
    }

    #[test]
    fn provenance_missing_is_unverified_and_present_rows_are_complete() {
        let rows = provenance_rows(None);
        assert!(rows[0].value.contains("UNVERIFIED"));

        let p = AnalysisProvenance {
            document_hash: "a".repeat(64),
            body_hash: None,
            part_id: "bracket".into(),
            engineering_setup_hash: Some("b".repeat(64)),
            material: MaterialProvenance {
                name: "Al 7075-T6".into(),
                youngs_modulus_pa: None,
                poisson_ratio: None,
                density_kg_m3: 2810.0,
                yield_strength_pa: None,
                ultimate_strength_pa: None,
            },
            mesh_node_count: 10,
            mesh_element_count: 20,
            mesh_global_size_m: 0.005,
            mesh_min_size_m: None,
            mesh_max_size_m: None,
            mesh_element_family: "tet4".into(),
            fixed_face_names: vec!["FixedSupport_01".into()],
            fixed_node_count: 3,
            load_face_names: vec!["LoadFace_01".into()],
            point_load_count: 4,
            solver: "blackbird-structures".into(),
            solver_version: "0.1.0".into(),
            run_id: "run-1".into(),
            results_hash: "c".repeat(64),
            solver_scene_hash: "d".repeat(64),
            units: "SI (m, N, Pa, N*m)".into(),
            warnings: vec!["mesh_provenance_unavailable: coarse mesh".into()],
            equilibrium: EquilibriumReport::new([0.0; 3], [0.0; 3], [0.0; 3], [0.0; 3]),
            convergence_state: ConvergenceState::NotAssessed,
            recorded_at_unix_seconds: None,
        };
        let rows = provenance_rows(Some(&p));
        let text: Vec<String> = rows
            .iter()
            .map(|r| format!("{}={}", r.label, r.value))
            .collect();
        let joined = text.join("\n");
        for needle in [
            "Document hash=aaaaaaaaaaaaaaaa…",
            "Body hash=none reported",
            "Material=Al 7075-T6",
            "10 nodes, 20 elements",
            "FixedSupport_01 (3 nodes)",
            "LoadFace_01 (4 point loads)",
            "Convergence=NotAssessed",
            "Run warning=mesh_provenance_unavailable: coarse mesh",
        ] {
            assert!(joined.contains(needle), "missing {needle} in:\n{joined}");
        }
    }

    #[test]
    fn provenance_bad_global_size_and_blank_hashes_render_unavailable() {
        // Valid record renders exactly as before the guard.
        let rows = provenance_rows(Some(&naming_provenance()));
        let by_label = |rows: &[DisplayRow], label: &str| {
            rows.iter()
                .find(|r| r.label == label)
                .unwrap_or_else(|| panic!("no {label} row in {rows:?}"))
                .clone()
        };
        assert_eq!(by_label(&rows, "Document hash").value, "aaaaaaaaaaaaaaaa…");
        assert_eq!(by_label(&rows, "Document hash").tone, RowTone::Neutral);
        assert_eq!(
            by_label(&rows, "Mesh").value,
            "8 nodes, 4 elements (tet4, global size 0.0050 m)"
        );
        assert_eq!(by_label(&rows, "Mesh").tone, RowTone::Neutral);

        // Non-finite / non-positive global size: size UNAVAILABLE
        // with a warning; recorded counts still render.
        for size in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 0.0, -0.005] {
            let mut p = naming_provenance();
            p.mesh_global_size_m = size;
            let rows = provenance_rows(Some(&p));
            let mesh = by_label(&rows, "Mesh");
            assert_eq!(mesh.tone, RowTone::Warning, "size {size}: {rows:?}");
            assert!(
                mesh.value
                    .contains("8 nodes, 4 elements (tet4, global size UNAVAILABLE"),
                "size {size}: {rows:?}"
            );
            assert!(
                !mesh.value.contains("NaN") && !mesh.value.contains("inf"),
                "size {size} must not print as a number: {rows:?}"
            );
        }

        // Blank/whitespace required hashes: UNAVAILABLE warning,
        // never a blank neutral fact; other rows untouched.
        for (label, blank) in [
            ("Document hash", ""),
            ("Results hash", "   "),
            ("Solver scene hash", "\t\n"),
        ] {
            let mut p = naming_provenance();
            match label {
                "Document hash" => p.document_hash = blank.into(),
                "Results hash" => p.results_hash = blank.into(),
                _ => p.solver_scene_hash = blank.into(),
            }
            let rows = provenance_rows(Some(&p));
            let hash = by_label(&rows, label);
            assert_eq!(hash.tone, RowTone::Warning, "{label}: {rows:?}");
            assert!(hash.value.starts_with("UNAVAILABLE"), "{label}: {rows:?}");
            assert_eq!(by_label(&rows, "Mesh").tone, RowTone::Neutral);
        }
    }

    #[test]
    fn provenance_blank_optional_hashes_render_unavailable() {
        let by_label = |rows: &[DisplayRow], label: &str| {
            rows.iter()
                .find(|r| r.label == label)
                .unwrap_or_else(|| panic!("no {label} row in {rows:?}"))
                .clone()
        };
        // Nothing recorded (`None` in the fixture) keeps its
        // existing text and tone; a valid recorded hash renders
        // shortened and neutral, exactly as before the guard.
        let rows = provenance_rows(Some(&naming_provenance()));
        assert_eq!(
            by_label(&rows, "Body hash").value,
            "none reported by kernel"
        );
        assert_eq!(by_label(&rows, "Body hash").tone, RowTone::Neutral);
        assert_eq!(
            by_label(&rows, "Setup hash").value,
            "unavailable (serialisation failed at run time)"
        );
        assert_eq!(by_label(&rows, "Setup hash").tone, RowTone::Neutral);
        let mut p = naming_provenance();
        p.body_hash = Some("e".repeat(64));
        p.engineering_setup_hash = Some("f".repeat(64));
        let rows = provenance_rows(Some(&p));
        assert_eq!(by_label(&rows, "Body hash").value, "eeeeeeeeeeeeeeee…");
        assert_eq!(by_label(&rows, "Body hash").tone, RowTone::Neutral);
        assert_eq!(by_label(&rows, "Setup hash").value, "ffffffffffffffff…");
        assert_eq!(by_label(&rows, "Setup hash").tone, RowTone::Neutral);

        // Recorded-but-blank optional hashes identify nothing:
        // UNAVAILABLE with a warning, never a blank neutral fact;
        // the other optional hash row is untouched.
        for (label, blank) in [("Body hash", ""), ("Setup hash", "  \t")] {
            let mut p = naming_provenance();
            match label {
                "Body hash" => p.body_hash = Some(blank.into()),
                _ => p.engineering_setup_hash = Some(blank.into()),
            }
            let rows = provenance_rows(Some(&p));
            let hash = by_label(&rows, label);
            assert_eq!(hash.tone, RowTone::Warning, "{label}: {rows:?}");
            assert!(hash.value.starts_with("UNAVAILABLE"), "{label}: {rows:?}");
            assert_eq!(by_label(&rows, "Document hash").tone, RowTone::Neutral);
        }
    }

    #[test]
    fn provenance_producer_impossible_identity_mesh_and_faces_render_unavailable() {
        // The sole producer (the structural workflow) records a
        // non-blank part and material, a non-empty tet4/tet10 mesh, and
        // at least one named fixed and load face resolved to fixed
        // nodes / point loads; the workflow loader refuses a saved
        // file breaking the part/family/face-name pins. A record
        // breaking them was hand-edited or grafted, so the affected
        // row is UNAVAILABLE with a warning and its names/counts
        // withheld, never a blank or "none recorded" neutral fact.
        let by_label = |rows: &[DisplayRow], label: &str| {
            rows.iter()
                .find(|r| r.label == label)
                .unwrap_or_else(|| panic!("no {label} row in {rows:?}"))
                .clone()
        };
        // Valid record renders exactly as before the guard.
        let rows = provenance_rows(Some(&naming_provenance()));
        for (label, value) in [
            ("Part", "bracket"),
            ("Material", "Al 7075-T6"),
            ("Mesh", "8 nodes, 4 elements (tet4, global size 0.0050 m)"),
            ("Fixed faces", "FixedSupport_01 (3 nodes)"),
            ("Load faces", "LoadFace_01 (3 point loads)"),
        ] {
            assert_eq!(by_label(&rows, label).value, value, "{label}");
            assert_eq!(by_label(&rows, label).tone, RowTone::Neutral, "{label}");
        }
        // A quadratic (element_order 2) run records tet10 provenance;
        // it renders as fact, not UNAVAILABLE.
        let mut tet10 = naming_provenance();
        tet10.mesh_element_family = "tet10".into();
        let rows = provenance_rows(Some(&tet10));
        assert_eq!(
            by_label(&rows, "Mesh").value,
            "8 nodes, 4 elements (tet10, global size 0.0050 m)"
        );
        assert_eq!(by_label(&rows, "Mesh").tone, RowTone::Neutral);

        let part_unavailable = "UNAVAILABLE — recorded part id is blank; \
             the solved part cannot be established and is not assumed.";
        let material_unavailable = "UNAVAILABLE — recorded material name \
             is blank; the material solved with cannot be established \
             and is not assumed.";
        let mesh_unavailable = "UNAVAILABLE — recorded mesh counts/family \
             are inconsistent (node or element count is zero, or element \
             family is not 'tet4'/'tet10', the families this workflow \
             meshes with); counts, family and size not shown as fact.";
        let fixed_unavailable = "UNAVAILABLE — recorded fixed faces are \
             inconsistent (no fixed face named, a fixed face name is \
             blank, fixed node count is zero, or it exceeds the mesh \
             node count; a saved run always resolves at least one \
             named fixed face to fixed nodes of its mesh); faces and \
             count not shown as fact.";
        let load_unavailable = "UNAVAILABLE — recorded load faces are \
             inconsistent (no load face named, a load face name is \
             blank, or point load count is zero; a saved run always \
             resolves at least one named load face to point loads); \
             faces and count not shown as fact.";

        // Each mutation breaks one producer invariant; only its row
        // changes, the rest of the record still renders.
        type Mutate = Box<dyn Fn(&mut AnalysisProvenance)>;
        let cases: Vec<(&str, &str, Mutate)> = vec![
            (
                "Part",
                part_unavailable,
                Box::new(|p| p.part_id = "  ".into()),
            ),
            (
                "Material",
                material_unavailable,
                Box::new(|p| p.material.name = String::new()),
            ),
            (
                "Mesh",
                mesh_unavailable,
                Box::new(|p| p.mesh_node_count = 0),
            ),
            (
                "Mesh",
                mesh_unavailable,
                Box::new(|p| p.mesh_element_count = 0),
            ),
            (
                "Mesh",
                mesh_unavailable,
                Box::new(|p| p.mesh_element_family = "hex8".into()),
            ),
            (
                "Mesh",
                mesh_unavailable,
                Box::new(|p| p.mesh_element_family = "  ".into()),
            ),
            // Combined mesh breakage (zero count, wrong family, bad
            // size) is the same single UNAVAILABLE row.
            (
                "Mesh",
                mesh_unavailable,
                Box::new(|p| {
                    p.mesh_node_count = 0;
                    p.mesh_element_family = "hex8".into();
                    p.mesh_global_size_m = f64::NAN;
                }),
            ),
            (
                "Fixed faces",
                fixed_unavailable,
                Box::new(|p| p.fixed_face_names = Vec::new()),
            ),
            (
                "Fixed faces",
                fixed_unavailable,
                Box::new(|p| p.fixed_face_names = vec!["FixedSupport_01".into(), " ".into()]),
            ),
            (
                "Fixed faces",
                fixed_unavailable,
                Box::new(|p| p.fixed_node_count = 0),
            ),
            (
                "Load faces",
                load_unavailable,
                Box::new(|p| p.load_face_names = Vec::new()),
            ),
            (
                "Load faces",
                load_unavailable,
                Box::new(|p| p.load_face_names = vec!["\t".into()]),
            ),
            (
                "Load faces",
                load_unavailable,
                Box::new(|p| p.point_load_count = 0),
            ),
        ];
        for (label, expected, mutate) in cases {
            let mut p = naming_provenance();
            mutate(&mut p);
            let rows = provenance_rows(Some(&p));
            assert_eq!(by_label(&rows, label).value, expected, "{label}: {rows:?}");
            assert_eq!(
                by_label(&rows, label).tone,
                RowTone::Warning,
                "{label}: {rows:?}"
            );
            assert_eq!(
                by_label(&rows, "Document hash").tone,
                RowTone::Neutral,
                "{label}: {rows:?}"
            );
            if label != "Mesh" {
                assert_eq!(
                    by_label(&rows, "Mesh").value,
                    "8 nodes, 4 elements (tet4, global size 0.0050 m)",
                    "{label}: {rows:?}"
                );
            }
        }
    }

    #[test]
    fn provenance_producer_impossible_solver_units_hashes_bounds_and_warnings() {
        let by_label = |rows: &[DisplayRow], label: &str| {
            rows.iter()
                .find(|r| r.label == label)
                .unwrap_or_else(|| panic!("no {label} row in {rows:?}"))
                .clone()
        };
        // Valid record renders exactly as before the guard.
        let rows = provenance_rows(Some(&naming_provenance()));
        for (label, value) in [
            ("Solver", "blackbird-structures 0.1.0"),
            ("Units", "SI (m, N, Pa, N*m)"),
            ("Document hash", "aaaaaaaaaaaaaaaa…"),
        ] {
            assert_eq!(by_label(&rows, label).value, value, "{label}");
            assert_eq!(by_label(&rows, label).tone, RowTone::Neutral, "{label}");
        }
        assert!(rows.iter().all(|r| r.label != "Run warning"));

        type Mutate = Box<dyn Fn(&mut AnalysisProvenance)>;
        let cases: Vec<(&str, Mutate)> = vec![
            ("Solver", Box::new(|p| p.solver = " ".into())),
            ("Solver", Box::new(|p| p.solver_version = String::new())),
            ("Units", Box::new(|p| p.units = "SI".into())),
            ("Units", Box::new(|p| p.units = "imperial".into())),
            (
                "Document hash",
                Box::new(|p| p.document_hash = "abc".into()),
            ),
            (
                "Document hash",
                Box::new(|p| p.document_hash = "A".repeat(64)),
            ),
            (
                "Setup hash",
                Box::new(|p| p.engineering_setup_hash = Some("xyz".into())),
            ),
            ("Fixed faces", Box::new(|p| p.fixed_node_count = 9)),
            (
                "Run warning",
                Box::new(|p| p.warnings = vec!["coarse mesh".into()]),
            ),
            (
                "Run warning",
                Box::new(|p| {
                    p.warnings = vec![
                        "mesh_provenance_unavailable: a".into(),
                        "mesh_provenance_unavailable: b".into(),
                    ]
                }),
            ),
            (
                "Run warning",
                Box::new(|p| p.warnings = vec!["mesh_provenance_unavailable:  ".into()]),
            ),
        ];
        for (label, mutate) in cases {
            let mut p = naming_provenance();
            mutate(&mut p);
            let rows = provenance_rows(Some(&p));
            let row = by_label(&rows, label);
            assert_eq!(row.tone, RowTone::Warning, "{label}: {rows:?}");
            assert!(
                row.value.starts_with("UNAVAILABLE"),
                "{label}: {rows:?}"
            );
            assert_eq!(
                by_label(&rows, "Part").value,
                "bracket",
                "{label}: {rows:?}"
            );
        }

        // Mesh size bounds: min above global / max below global /
        // non-finite bound withhold only the size; counts render.
        for mutate in [
            Box::new(|p: &mut AnalysisProvenance| p.mesh_min_size_m = Some(0.01))
                as Mutate,
            Box::new(|p: &mut AnalysisProvenance| p.mesh_max_size_m = Some(0.001)),
            Box::new(|p: &mut AnalysisProvenance| {
                p.mesh_max_size_m = Some(f64::INFINITY)
            }),
        ] {
            let mut p = naming_provenance();
            mutate(&mut p);
            let rows = provenance_rows(Some(&p));
            let mesh = by_label(&rows, "Mesh");
            assert_eq!(mesh.tone, RowTone::Warning, "{rows:?}");
            assert!(
                mesh.value
                    .contains("8 nodes, 4 elements (tet4, global size UNAVAILABLE"),
                "{rows:?}"
            );
        }
        // Bounds containing the global size render as before.
        let mut p = naming_provenance();
        p.mesh_min_size_m = Some(0.001);
        p.mesh_max_size_m = Some(0.01);
        p.warnings = vec!["mesh_provenance_unavailable: no record".into()];
        let rows = provenance_rows(Some(&p));
        assert_eq!(
            by_label(&rows, "Mesh").value,
            "8 nodes, 4 elements (tet4, global size 0.0050 m)"
        );
        assert_eq!(
            by_label(&rows, "Run warning").value,
            "mesh_provenance_unavailable: no record"
        );
    }

    fn full_quality_report() -> MeshQualityReport {
        MeshQualityReport {
            node_count: 1234,
            element_count: 567,
            element_counts_by_kind: [("tet4".to_string(), 500), ("tri3".to_string(), 67)]
                .into_iter()
                .collect(),
            volume_element_count: 500,
            total_signed_volume_m3: 7.8125e-6,
            total_positive_volume_m3: 7.8125e-6,
            min_element_volume_m3: Some(5.0e-9),
            max_element_volume_m3: Some(4.0e-8),
            mean_element_volume_m3: Some(1.5625e-8),
            surface_element_count: 67,
            min_surface_area_m2: Some(1.0e-6),
            max_surface_area_m2: Some(9.0e-6),
            mean_surface_area_m2: Some(4.0e-6),
            aspect_measured_count: 500,
            aspect_ratio_min: Some(1.25),
            aspect_ratio_max: Some(12.34),
            aspect_ratio_mean: Some(2.5),
            worst_aspect_element_id: Some(42),
            poor_aspect_count: 3,
            tet_quality_measured_count: 480,
            tet_quality_min: Some(0.0876),
            tet_quality_mean: Some(0.6543),
            worst_tet_id: Some(7),
            poor_tet_quality_count: 5,
            hex8_scaled_jacobian_measured_count: 120,
            hex8_scaled_jacobian_min: Some(0.4321),
            hex8_scaled_jacobian_mean: Some(0.8765),
            worst_hex8_scaled_jacobian_element_id: Some(11),
            poor_hex8_scaled_jacobian_count: 0,
            tri_quality_measured_count: 67,
            tri_quality_min: Some(0.3456),
            tri_quality_mean: Some(0.7654),
            worst_tri_id: Some(13),
            poor_tri_quality_count: 2,
            quad4_scaled_jacobian_measured_count: 30,
            quad4_scaled_jacobian_min: Some(0.5678),
            quad4_scaled_jacobian_mean: Some(0.9012),
            worst_quad4_scaled_jacobian_element_id: Some(17),
            poor_quad4_scaled_jacobian_count: 0,
            tri_skewness_measured_count: 67,
            tri_skewness_max: Some(0.9123),
            tri_skewness_mean: Some(0.2345),
            worst_tri_skewness_element_id: Some(21),
            poor_tri_skewness_count: 1,
            quad4_skewness_measured_count: 30,
            quad4_skewness_max: Some(0.3456),
            quad4_skewness_mean: Some(0.1234),
            worst_quad4_skewness_element_id: Some(25),
            poor_quad4_skewness_count: 0,
            line_element_count: 24,
            min_line_length_m: Some(0.5),
            max_line_length_m: Some(5.0),
            mean_line_length_m: Some(2.75),
            longest_line_element_id: Some(23),
            shortest_line_element_id: Some(19),
            tet4_jacobian_det_measured_count: 500,
            tet10_scaled_jacobian_measured_count: 0,
            tet10_scaled_jacobian_min: None,
            tet10_scaled_jacobian_mean: None,
            worst_tet10_scaled_jacobian_element_id: None,
            poor_tet10_scaled_jacobian_count: 0,
            jacobian_condition_measured_count: 0,
            jacobian_condition_max: None,
            jacobian_condition_mean: None,
            worst_condition_element_id: None,
            scaled_jacobian_histogram: [0; 5],
            aspect_ratio_histogram: [0; 5],
            tet4_jacobian_det_min: Some(1.2345e-6),
            worst_tet4_jacobian_det_element_id: Some(7),
            hex8_jacobian_det_measured_count: 120,
            hex8_jacobian_det_min: Some(0.012345),
            worst_hex8_jacobian_det_element_id: Some(11),
            boundary_face_count: 67,
            covered_boundary_face_count: 67,
            uncovered_boundary_face_count: 0,
            non_manifold_face_count: 0,
            degenerate_count: 2,
            inverted_count: 1,
            nonfinite_count: 0,
            malformed_count: 1,
            characteristic_size_m: Some(0.0025),
            node_set_count: 2,
            element_set_count: 3,
            physical_tagged_element_count: 67,
            untagged_element_count: 500,
            physical_group_element_counts: [("fixed".to_string(), 20), ("load".to_string(), 47)]
                .into_iter()
                .collect(),
            blank_physical_tag_count: 0,
            unreferenced_node_count: 0,
            warnings: vec![
                "3 elements with aspect ratio above 10".to_string(),
                "1 inverted element".to_string(),
            ],
        }
    }

    #[test]
    fn mesh_quality_full_report_rows_are_exact() {
        let rows = mesh_quality_rows(Some(&full_quality_report()));
        let text: Vec<String> = rows
            .iter()
            .map(|r| format!("{}={}", r.label, r.value))
            .collect();
        // BTreeMap kind order is alphabetical: tet4 before tri3.
        assert_eq!(text[0], "Mesh=1234 nodes, 567 elements (tet4: 500, tri3: 67)");
        assert_eq!(
            text[1],
            "Characteristic size h=2.5000 mm (2.500e-3 m) — global isotropic \
             approximation: positive volume spread evenly over the 500 volume \
             elements; says nothing about local grading, anisotropy, or \
             boundary-layer spacing."
        );
        assert_eq!(
            text[2],
            "Element volume=min 5.0000e-9 m^3, max 4.0000e-8 m^3, \
             mean 1.5625e-8 m^3 (500 Tet4/Hex8 volume elements measured; \
             signed volumes — Tet4 signed volume, Hex8 5-tet approximate \
             signed volume, negative is inverted; total signed \
             7.8125e-6 m^3, total positive 7.8125e-6 m^3)"
        );
        assert_eq!(rows[2].tone, RowTone::Neutral);
        assert_eq!(
            text[3],
            "Surface area=min 1.0000e-6 m^2, max 9.0000e-6 m^2, \
             mean 4.0000e-6 m^2 (67 Tri3/Quad4 surface elements \
             measured; area magnitudes — Tri3 area, Quad4 \
             diagonal-cross area)"
        );
        assert_eq!(rows[3].tone, RowTone::Neutral);
        assert_eq!(
            text[4],
            "Aspect ratio=min 1.25, mean 2.50, max 12.34 on element 42 \
             (500 measured, 3 above the warn threshold; longest/shortest \
             edge, so 1 is equal-edged)"
        );
        assert_eq!(rows[4].tone, RowTone::Warning);
        assert_eq!(
            text[5],
            "Tet4 mean-ratio q=min 0.0876 on element 7, mean 0.6543 \
             (480 positive-volume tets measured, 5 below the warn threshold; \
             q = 1 is equilateral)"
        );
        assert_eq!(rows[5].tone, RowTone::Warning);
        assert_eq!(
            text[6],
            "Hex8 scaled Jacobian=min 0.4321 on element 11, mean 0.8765 \
             (120 Hex8 elements measured, 0 below the warn threshold; \
             1 is a perfect cube, negative is inverted)"
        );
        assert_eq!(rows[6].tone, RowTone::Neutral);
        assert_eq!(
            text[7],
            "Tri3 mean-ratio q=min 0.3456 on element 13, mean 0.7654 \
             (67 Tri3 elements measured, 2 below the warn threshold; \
             q = 1 is equilateral)"
        );
        assert_eq!(rows[7].tone, RowTone::Warning);
        assert_eq!(
            text[8],
            "Quad4 scaled Jacobian=min 0.5678 on element 17, mean 0.9012 \
             (30 Quad4 elements measured, 0 below the warn threshold; \
             1 is a perfect square, negative is concave)"
        );
        assert_eq!(rows[8].tone, RowTone::Neutral);
        assert_eq!(
            text[9],
            "Tri3 skewness=max 0.9123 on element 21, mean 0.2345 \
             (67 Tri3 elements measured, 1 above the warn threshold; \
             0 is equilateral, 1 is degenerate)"
        );
        assert_eq!(rows[9].tone, RowTone::Warning);
        assert_eq!(
            text[10],
            "Quad4 skewness=max 0.3456 on element 25, mean 0.1234 \
             (30 Quad4 elements measured, 0 above the warn threshold; \
             0 is a square, 1 is degenerate; concave corners read low \
             — see Quad4 scaled Jacobian)"
        );
        assert_eq!(rows[10].tone, RowTone::Neutral);
        assert_eq!(
            text[11],
            "Line elements (Bar2/Beam2)=min 5.0000e-1 m on element 19, \
             max 5.0000e0 m on element 23, mean 2.7500e0 m \
             (24 Bar2/Beam2 elements measured; length alone says nothing \
             about slenderness or buckling without cross-section)"
        );
        assert_eq!(rows[11].tone, RowTone::Neutral);
        assert_eq!(
            text[12],
            "Boundary-face coverage=67/67 boundary faces covered by surface \
             elements, 0 uncovered, 0 non-manifold (exact node-set match \
             only; no geometric tolerance)"
        );
        assert_eq!(rows[12].tone, RowTone::Neutral);
        assert_eq!(
            text[13],
            "Tet4 Jacobian determinant=min 1.2345e-6 m^3 on element 7 \
             (500 Tet4 elements measured; det(J) = 6 * signed volume, \
             constant per element, negative is inverted; magnitude \
             scales with element size, so no absolute positive threshold)"
        );
        assert_eq!(rows[13].tone, RowTone::Neutral);
        assert_eq!(
            text[14],
            "Hex8 Jacobian determinant (sampled)=min 1.2345e-2 on \
             element 11 (120 Hex8 elements measured; minimum sampled \
             det(J) over 8 corners + 2x2x2 Gauss points, m^3 per unit \
             natural volume; sampled only — positivity at the sample \
             points does not prove positivity everywhere; magnitude \
             scales with element size, so no absolute positive threshold)"
        );
        assert_eq!(rows[14].tone, RowTone::Neutral);
        assert_eq!(
            text[15],
            "Element health=2 degenerate, 1 inverted, 0 nonfinite, 1 malformed"
        );
        assert_eq!(rows[15].tone, RowTone::Error);
        assert_eq!(
            text[16],
            "Physical groups=67 of 567 elements tagged, 500 untagged; 2 node sets, \
             3 element sets; per-group counts: fixed: 20, load: 47"
        );
        assert_eq!(rows[16].tone, RowTone::Neutral);
        assert_eq!(
            text[17],
            "Unreferenced nodes=0 of 1234 nodes unreferenced (recorded value; \
             node-set membership alone does not count as an element reference)"
        );
        assert_eq!(rows[17].tone, RowTone::Neutral);
    }

    #[test]
    fn mesh_quality_warnings_pass_through_verbatim() {
        let rows = mesh_quality_rows(Some(&full_quality_report()));
        assert_eq!(rows.len(), 20, "{rows:?}");
        assert_eq!(rows[18].label, "Mesh warning");
        assert_eq!(rows[18].value, "3 elements with aspect ratio above 10");
        assert_eq!(rows[18].tone, RowTone::Warning);
        assert_eq!(rows[19].value, "1 inverted element");

        let mut clean = full_quality_report();
        clean.warnings.clear();
        clean.degenerate_count = 0;
        clean.inverted_count = 0;
        clean.malformed_count = 0;
        let rows = mesh_quality_rows(Some(&clean));
        assert_eq!(rows[15].tone, RowTone::Ok);
        assert_eq!(rows[18].label, "Mesh warnings");
        assert_eq!(rows[18].value, "none reported by the quality report");
        assert_eq!(rows[18].tone, RowTone::Ok);
    }

    #[test]
    fn mesh_quality_missing_metrics_are_unavailable_not_fabricated() {
        // Default report: empty mesh, every optional metric None.
        let rows = mesh_quality_rows(Some(&MeshQualityReport::default()));
        let joined = rows
            .iter()
            .map(|r| format!("{}={}", r.label, r.value))
            .collect::<Vec<_>>()
            .join("\n");
        for needle in [
            "Mesh=0 nodes, 0 elements (no elements by kind reported)",
            "Characteristic size h=unavailable — no positive-volume elements measured.",
            "Element volume=UNAVAILABLE — no Tet4/Hex8 volume elements measured (none present, or all excluded as malformed/non-finite); not assumed good.",
            "Surface area=UNAVAILABLE — no Tri3/Quad4 surface elements measured (none present, or all excluded as malformed/non-finite); not assumed good.",
            "Aspect ratio=UNAVAILABLE — no elements contributed an aspect ratio (none present, or all excluded as malformed/non-finite); not assumed good.",
            "Tet4 mean-ratio q=unavailable — no positive-volume Tet4 elements measured.",
            "Hex8 scaled Jacobian=UNAVAILABLE — no Hex8 elements measured for scaled Jacobian (none present, all excluded as degenerate/non-finite, or a legacy report written before it was recorded); not assumed good.",
            "Tri3 mean-ratio q=UNAVAILABLE — no Tri3 elements measured for mean-ratio q (none present, all excluded as degenerate/non-finite, or a legacy report written before it was recorded); not assumed good.",
            "Quad4 scaled Jacobian=UNAVAILABLE — no Quad4 elements measured for scaled Jacobian (none present, all excluded as degenerate/non-finite, or a legacy report written before it was recorded); not assumed good.",
            "Tri3 skewness=UNAVAILABLE — no Tri3 elements measured for skewness (none present, all excluded as degenerate/non-finite, or a legacy report written before it was recorded); not assumed good.",
            "Quad4 skewness=UNAVAILABLE — no Quad4 elements measured for skewness (none present, all excluded as degenerate/non-finite, or a legacy report written before it was recorded); not assumed good.",
            "Line elements (Bar2/Beam2)=UNAVAILABLE — no Bar2/Beam2 line elements measured for length (none present, all excluded as malformed/non-finite, or a legacy report written before it was recorded); not assumed good.",
            "Boundary-face coverage=UNAVAILABLE — no boundary-face coverage recorded (no volume elements, or a legacy report written before it was recorded); not assumed covered.",
            "Tet4 Jacobian determinant=UNAVAILABLE — no Tet4 elements measured for Jacobian determinant (none present, all excluded as malformed/non-finite, or a legacy report written before it was recorded); not assumed good.",
            "Hex8 Jacobian determinant (sampled)=UNAVAILABLE — no Hex8 elements measured for Jacobian determinant (none present, all excluded as malformed/non-finite, or a legacy report written before it was recorded); not assumed good.",
            "Element health=0 degenerate, 0 inverted, 0 nonfinite, 0 malformed",
            "Physical groups=0 of 0 elements tagged, 0 untagged; 0 node sets, 0 element sets; per-group counts: none (no tagged elements)",
            "Unreferenced nodes=0 of 0 nodes unreferenced (recorded value; node-set membership alone does not count as an element reference)",
        ] {
            assert!(joined.contains(needle), "missing {needle} in:\n{joined}");
        }

        // Present metric without its element id: value shown, id marked
        // unavailable rather than guessed.
        let mut no_id = full_quality_report();
        no_id.worst_aspect_element_id = None;
        no_id.worst_tet_id = None;
        no_id.tet_quality_mean = None;
        no_id.worst_hex8_scaled_jacobian_element_id = None;
        no_id.hex8_scaled_jacobian_mean = None;
        no_id.worst_tri_id = None;
        no_id.tri_quality_mean = None;
        no_id.worst_quad4_scaled_jacobian_element_id = None;
        no_id.quad4_scaled_jacobian_mean = None;
        no_id.worst_tet4_jacobian_det_element_id = None;
        no_id.worst_hex8_jacobian_det_element_id = None;
        no_id.longest_line_element_id = None;
        no_id.shortest_line_element_id = None;
        no_id.mean_line_length_m = None;
        let rows = mesh_quality_rows(Some(&no_id));
        assert!(
            rows[4].value.contains("max 12.34, element id unavailable"),
            "{rows:?}"
        );
        assert!(
            rows[5]
                .value
                .contains("min 0.0876, element id unavailable, mean unavailable"),
            "{rows:?}"
        );
        assert!(
            rows[6]
                .value
                .contains("min 0.4321, element id unavailable, mean unavailable"),
            "{rows:?}"
        );
        assert!(
            rows[7]
                .value
                .contains("min 0.3456, element id unavailable, mean unavailable"),
            "{rows:?}"
        );
        assert!(
            rows[8]
                .value
                .contains("min 0.5678, element id unavailable, mean unavailable"),
            "{rows:?}"
        );
        assert!(
            rows[11].value.contains(
                "min 5.0000e-1 m, element id unavailable, \
                 max 5.0000e0 m, element id unavailable, mean unavailable"
            ),
            "{rows:?}"
        );
        assert!(
            rows[13]
                .value
                .contains("min 1.2345e-6 m^3, element id unavailable"),
            "{rows:?}"
        );
        assert!(
            rows[14]
                .value
                .contains("min 1.2345e-2, element id unavailable"),
            "{rows:?}"
        );
    }

    #[test]
    fn mesh_quality_hex8_scaled_jacobian_poor_warns_and_nonfinite_unavailable() {
        // Poor elements below the warn threshold: Warning tone, count
        // and worst element shown.
        let mut poor = full_quality_report();
        poor.hex8_scaled_jacobian_min = Some(0.1234);
        poor.poor_hex8_scaled_jacobian_count = 4;
        let rows = mesh_quality_rows(Some(&poor));
        assert_eq!(rows[6].label, "Hex8 scaled Jacobian");
        assert!(
            rows[6].value.contains("min 0.1234 on element 11")
                && rows[6].value.contains("4 below the warn threshold"),
            "{rows:?}"
        );
        assert_eq!(rows[6].tone, RowTone::Warning);

        // A non-finite minimum is never rendered: UNAVAILABLE instead,
        // and no NaN/inf text anywhere in the rows.
        let mut nonfinite = full_quality_report();
        nonfinite.hex8_scaled_jacobian_min = Some(f64::NAN);
        nonfinite.hex8_scaled_jacobian_mean = Some(f64::INFINITY);
        let rows = mesh_quality_rows(Some(&nonfinite));
        assert!(rows[6].value.contains("UNAVAILABLE"), "{rows:?}");
        let joined = rows
            .iter()
            .map(|r| format!("{}={}", r.label, r.value))
            .collect::<Vec<_>>()
            .join("\n");
        assert!(
            !joined.contains("NaN") && !joined.contains("inf"),
            "{joined}"
        );

        // Finite minimum but non-finite mean: mean unavailable, the
        // measured minimum still shown.
        let mut bad_mean = full_quality_report();
        bad_mean.hex8_scaled_jacobian_mean = Some(f64::NAN);
        let rows = mesh_quality_rows(Some(&bad_mean));
        assert!(
            rows[6]
                .value
                .contains("min 0.4321 on element 11, mean unavailable"),
            "{rows:?}"
        );
        assert!(!rows[6].value.contains("NaN"), "{rows:?}");
    }

    #[test]
    fn mesh_quality_shell_shape_quality_poor_warns_and_nonfinite_unavailable() {
        // Poor elements below the warn threshold: Warning tone, count
        // and worst element shown, for both shell metrics.
        let mut poor = full_quality_report();
        poor.tri_quality_min = Some(0.1234);
        poor.poor_tri_quality_count = 4;
        poor.quad4_scaled_jacobian_min = Some(0.1234);
        poor.poor_quad4_scaled_jacobian_count = 3;
        let rows = mesh_quality_rows(Some(&poor));
        assert_eq!(rows[7].label, "Tri3 mean-ratio q");
        assert!(
            rows[7].value.contains("min 0.1234 on element 13")
                && rows[7].value.contains("4 below the warn threshold"),
            "{rows:?}"
        );
        assert_eq!(rows[7].tone, RowTone::Warning);
        assert_eq!(rows[8].label, "Quad4 scaled Jacobian");
        assert!(
            rows[8].value.contains("min 0.1234 on element 17")
                && rows[8].value.contains("3 below the warn threshold"),
            "{rows:?}"
        );
        assert_eq!(rows[8].tone, RowTone::Warning);

        // A non-finite minimum is never rendered: UNAVAILABLE instead,
        // and no NaN/inf text anywhere in the rows.
        let mut nonfinite = full_quality_report();
        nonfinite.tri_quality_min = Some(f64::NAN);
        nonfinite.tri_quality_mean = Some(f64::INFINITY);
        nonfinite.quad4_scaled_jacobian_min = Some(f64::NAN);
        nonfinite.quad4_scaled_jacobian_mean = Some(f64::INFINITY);
        let rows = mesh_quality_rows(Some(&nonfinite));
        assert!(rows[7].value.contains("UNAVAILABLE"), "{rows:?}");
        assert!(rows[8].value.contains("UNAVAILABLE"), "{rows:?}");
        let joined = rows
            .iter()
            .map(|r| format!("{}={}", r.label, r.value))
            .collect::<Vec<_>>()
            .join("\n");
        assert!(
            !joined.contains("NaN") && !joined.contains("inf"),
            "{joined}"
        );

        // Finite minimum but non-finite mean: mean unavailable, the
        // measured minimum still shown.
        let mut bad_mean = full_quality_report();
        bad_mean.tri_quality_mean = Some(f64::NAN);
        bad_mean.quad4_scaled_jacobian_mean = Some(f64::NAN);
        let rows = mesh_quality_rows(Some(&bad_mean));
        assert!(
            rows[7]
                .value
                .contains("min 0.3456 on element 13, mean unavailable"),
            "{rows:?}"
        );
        assert!(
            rows[8]
                .value
                .contains("min 0.5678 on element 17, mean unavailable"),
            "{rows:?}"
        );
        assert!(!rows[7].value.contains("NaN"), "{rows:?}");
        assert!(!rows[8].value.contains("NaN"), "{rows:?}");
    }

    #[test]
    fn mesh_quality_line_elements_zero_length_warns_and_nonfinite_unavailable() {
        // A zero minimum is a degenerate line: Warning tone, clearly
        // labelled, shortest element named.
        let mut zero = full_quality_report();
        zero.min_line_length_m = Some(0.0);
        let rows = mesh_quality_rows(Some(&zero));
        assert_eq!(rows[11].label, "Line elements (Bar2/Beam2)");
        assert!(
            rows[11].value.contains("min 0.0000e0 m on element 19")
                && rows[11]
                    .value
                    .contains("WARNING: degenerate zero-length line element present"),
            "{rows:?}"
        );
        assert_eq!(rows[11].tone, RowTone::Warning);

        // Non-finite min/max are never rendered: UNAVAILABLE with a
        // warning tone instead (recorded but inconsistent), and no
        // NaN/inf text anywhere in the rows. A zero measured count
        // with stale length fields, or a partial min/max pair, is
        // likewise UNAVAILABLE with a warning tone.
        for mutate in [
            (|q: &mut MeshQualityReport| q.min_line_length_m = Some(f64::NAN))
                as fn(&mut MeshQualityReport),
            |q: &mut MeshQualityReport| q.max_line_length_m = Some(f64::INFINITY),
            |q: &mut MeshQualityReport| q.line_element_count = 0,
            |q: &mut MeshQualityReport| q.max_line_length_m = None,
        ] {
            let mut bad = full_quality_report();
            mutate(&mut bad);
            let rows = mesh_quality_rows(Some(&bad));
            assert!(rows[11].value.contains("UNAVAILABLE"), "{rows:?}");
            assert_eq!(rows[11].tone, RowTone::Warning, "{rows:?}");
            let joined = rows
                .iter()
                .map(|r| format!("{}={}", r.label, r.value))
                .collect::<Vec<_>>()
                .join("\n");
            assert!(
                !joined.contains("NaN") && !joined.contains("inf"),
                "{joined}"
            );
        }

        // Finite min/max but non-finite mean: mean unavailable, the
        // measured lengths still shown, no warning for a positive min.
        let mut bad_mean = full_quality_report();
        bad_mean.mean_line_length_m = Some(f64::NAN);
        let rows = mesh_quality_rows(Some(&bad_mean));
        assert!(
            rows[11].value.contains(
                "min 5.0000e-1 m on element 19, max 5.0000e0 m on element 23, \
                 mean unavailable"
            ),
            "{rows:?}"
        );
        assert_eq!(rows[11].tone, RowTone::Neutral);
        assert!(!rows[11].value.contains("NaN"), "{rows:?}");
    }

    #[test]
    fn mesh_quality_jacobian_det_warns_and_nonfinite_unavailable() {
        // Non-positive minima: Warning tone, scientific notation,
        // worst element and measured count shown.
        let mut poor = full_quality_report();
        poor.tet4_jacobian_det_min = Some(-1.0);
        poor.hex8_jacobian_det_min = Some(-0.125);
        let rows = mesh_quality_rows(Some(&poor));
        assert_eq!(rows[13].label, "Tet4 Jacobian determinant");
        assert!(
            rows[13].value.contains("min -1.0000e0 m^3 on element 7")
                && rows[13].value.contains("500 Tet4 elements measured")
                && rows[13].value.contains("WARNING: determinant <= 1e-15"),
            "{rows:?}"
        );
        assert_eq!(rows[13].tone, RowTone::Warning);
        assert_eq!(rows[14].label, "Hex8 Jacobian determinant (sampled)");
        assert!(
            rows[14].value.contains("min -1.2500e-1 on element 11")
                && rows[14].value.contains("120 Hex8 elements measured")
                && rows[14]
                    .value
                    .contains("inverted/degenerate at the sample points"),
            "{rows:?}"
        );
        assert_eq!(rows[14].tone, RowTone::Warning);

        // The warn boundary is the structures degenerate eps: at
        // eps it warns, just above it does not (no absolute positive
        // threshold is invented for a size-dependent magnitude).
        let mut at_eps = full_quality_report();
        at_eps.tet4_jacobian_det_min = Some(MESH_QUALITY_DEGENERATE_MEASURE_EPS);
        at_eps.hex8_jacobian_det_min = Some(2.0 * MESH_QUALITY_DEGENERATE_MEASURE_EPS);
        let rows = mesh_quality_rows(Some(&at_eps));
        assert_eq!(rows[13].tone, RowTone::Warning);
        assert_eq!(rows[14].tone, RowTone::Neutral);
        assert!(!rows[14].value.contains("WARNING"), "{rows:?}");

        // Non-finite, missing-with-measured-count, or unmeasured
        // (zero count with stale fields) minima are never rendered:
        // UNAVAILABLE with a warning tone instead (recorded but
        // inconsistent; per-row tones are pinned in
        // mesh_quality_jacobian_det_states), and no NaN/inf text
        // anywhere in the rows.
        for mutate in [
            (|q: &mut MeshQualityReport| q.tet4_jacobian_det_min = Some(f64::NAN))
                as fn(&mut MeshQualityReport),
            |q: &mut MeshQualityReport| q.hex8_jacobian_det_min = Some(f64::INFINITY),
            |q: &mut MeshQualityReport| q.tet4_jacobian_det_measured_count = 0,
            |q: &mut MeshQualityReport| q.hex8_jacobian_det_measured_count = 0,
            |q: &mut MeshQualityReport| q.tet4_jacobian_det_min = None,
            |q: &mut MeshQualityReport| q.hex8_jacobian_det_min = None,
        ] {
            let mut bad = full_quality_report();
            mutate(&mut bad);
            let rows = mesh_quality_rows(Some(&bad));
            assert!(
                rows[13].value.contains("UNAVAILABLE") || rows[14].value.contains("UNAVAILABLE"),
                "{rows:?}"
            );
            let joined = rows
                .iter()
                .map(|r| format!("{}={}", r.label, r.value))
                .collect::<Vec<_>>()
                .join("\n");
            assert!(
                !joined.contains("NaN") && !joined.contains("inf"),
                "{joined}"
            );
        }
    }

    #[test]
    fn mesh_quality_line_element_length_states() {
        fn find_row(report: &MeshQualityReport) -> DisplayRow {
            mesh_quality_rows(Some(report))
                .into_iter()
                .find(|r| r.label == "Line elements (Bar2/Beam2)")
                .unwrap_or_else(|| panic!("Line elements (Bar2/Beam2) row present"))
        }

        // Valid statistics render min/max/mean with both element
        // ids and the measured count, neutrally; a mean exactly at
        // either bound of [min, max] still renders.
        let row = find_row(&full_quality_report());
        assert!(
            row.value.contains(
                "min 5.0000e-1 m on element 19, max 5.0000e0 m on element 23, \
                 mean 2.7500e0 m (24 Bar2/Beam2 elements measured"
            ),
            "{row:?}"
        );
        assert_eq!(row.tone, RowTone::Neutral);
        for (mean, rendered) in [(0.5, "mean 5.0000e-1 m"), (5.0, "mean 5.0000e0 m")] {
            let mut at_bound = full_quality_report();
            at_bound.mean_line_length_m = Some(mean);
            let row = find_row(&at_bound);
            assert!(row.value.contains(rendered), "{row:?}");
            assert_eq!(row.tone, RowTone::Neutral, "{row:?}");
        }

        // A mean that is non-finite, negative, or outside
        // [min, max] is filtered to "unavailable"; the measured
        // min/max still show, neutrally for a positive minimum.
        for mean in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.0, 0.25, 5.5] {
            let mut bad_mean = full_quality_report();
            bad_mean.mean_line_length_m = Some(mean);
            let row = find_row(&bad_mean);
            assert!(
                row.value.contains(
                    "min 5.0000e-1 m on element 19, max 5.0000e0 m on element 23, \
                     mean unavailable"
                ),
                "{row:?}"
            );
            assert_eq!(row.tone, RowTone::Neutral, "{row:?}");
            assert!(
                !row.value.contains("NaN") && !row.value.contains("inf"),
                "{row:?}"
            );
        }

        // Nothing recorded (legacy/default report, or lengths and
        // count all cleared): the existing UNAVAILABLE text with a
        // neutral tone, never assumed good.
        let mut none = full_quality_report();
        none.min_line_length_m = None;
        none.max_line_length_m = None;
        none.mean_line_length_m = None;
        none.line_element_count = 0;
        for report in [MeshQualityReport::default(), none] {
            let row = find_row(&report);
            assert_eq!(
                row.value,
                "UNAVAILABLE — no Bar2/Beam2 line elements measured for length \
                 (none present, all excluded as malformed/non-finite, or a \
                 legacy report written before it was recorded); not assumed good."
            );
            assert_eq!(row.tone, RowTone::Neutral, "{row:?}");
        }

        // Recorded but inconsistent statistics are never rendered:
        // UNAVAILABLE with a warning tone, and no NaN/inf text
        // anywhere in the rows.
        for mutate in [
            (|q: &mut MeshQualityReport| q.min_line_length_m = Some(f64::NAN))
                as fn(&mut MeshQualityReport),
            |q: &mut MeshQualityReport| q.max_line_length_m = Some(f64::INFINITY),
            |q: &mut MeshQualityReport| q.min_line_length_m = Some(f64::NEG_INFINITY),
            // Lengths are magnitudes: a negative minimum (or a
            // maximum below the minimum) cannot be measured.
            |q: &mut MeshQualityReport| q.min_line_length_m = Some(-0.5),
            |q: &mut MeshQualityReport| q.max_line_length_m = Some(0.25),
            // Partial statistics: only one of min/max, or only a mean.
            |q: &mut MeshQualityReport| q.max_line_length_m = None,
            |q: &mut MeshQualityReport| q.min_line_length_m = None,
            |q: &mut MeshQualityReport| {
                q.min_line_length_m = None;
                q.max_line_length_m = None;
            },
            // Measured elements with no lengths recorded.
            |q: &mut MeshQualityReport| {
                q.min_line_length_m = None;
                q.max_line_length_m = None;
                q.mean_line_length_m = None;
            },
            // Lengths recorded with no measured elements.
            |q: &mut MeshQualityReport| q.line_element_count = 0,
            |q: &mut MeshQualityReport| {
                q.line_element_count = 0;
                q.min_line_length_m = None;
                q.max_line_length_m = None;
            },
        ] {
            let mut bad = full_quality_report();
            mutate(&mut bad);
            let row = find_row(&bad);
            assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
            assert_eq!(row.tone, RowTone::Warning, "{row:?}");
            let joined = mesh_quality_rows(Some(&bad))
                .iter()
                .map(|r| format!("{}={}", r.label, r.value))
                .collect::<Vec<_>>()
                .join("\n");
            assert!(
                !joined.contains("NaN") && !joined.contains("inf"),
                "{joined}"
            );
        }
    }

    #[test]
    fn mesh_quality_jacobian_det_states() {
        fn find_row(report: &MeshQualityReport, label: &str) -> DisplayRow {
            mesh_quality_rows(Some(report))
                .into_iter()
                .find(|r| r.label == label)
                .unwrap_or_else(|| panic!("{label} row present"))
        }

        // Valid minima render with the worst element and measured
        // count, neutrally above the degenerate eps.
        let report = full_quality_report();
        let row = find_row(&report, "Tet4 Jacobian determinant");
        assert!(
            row.value
                .contains("min 1.2345e-6 m^3 on element 7 (500 Tet4 elements measured"),
            "{row:?}"
        );
        assert_eq!(row.tone, RowTone::Neutral);
        let row = find_row(&report, "Hex8 Jacobian determinant (sampled)");
        assert!(
            row.value
                .contains("min 1.2345e-2 on element 11 (120 Hex8 elements measured"),
            "{row:?}"
        );
        assert_eq!(row.tone, RowTone::Neutral);

        // Nothing recorded (legacy/default report, or minimum and
        // count both cleared): the existing UNAVAILABLE text with a
        // neutral tone, never assumed good.
        let mut none = full_quality_report();
        none.tet4_jacobian_det_min = None;
        none.tet4_jacobian_det_measured_count = 0;
        none.hex8_jacobian_det_min = None;
        none.hex8_jacobian_det_measured_count = 0;
        for report in [MeshQualityReport::default(), none] {
            let row = find_row(&report, "Tet4 Jacobian determinant");
            assert_eq!(
                row.value,
                "UNAVAILABLE — no Tet4 elements measured for Jacobian \
                 determinant (none present, all excluded as \
                 malformed/non-finite, or a legacy report written before \
                 it was recorded); not assumed good."
            );
            assert_eq!(row.tone, RowTone::Neutral, "{row:?}");
            let row = find_row(&report, "Hex8 Jacobian determinant (sampled)");
            assert_eq!(
                row.value,
                "UNAVAILABLE — no Hex8 elements measured for Jacobian \
                 determinant (none present, all excluded as \
                 malformed/non-finite, or a legacy report written before \
                 it was recorded); not assumed good."
            );
            assert_eq!(row.tone, RowTone::Neutral, "{row:?}");
        }

        // Recorded but inconsistent statistics are never rendered:
        // a non-finite minimum, a minimum with no measured
        // elements behind it, or measured elements with no minimum
        // recorded are UNAVAILABLE with a warning tone, and no
        // NaN/inf text anywhere in the rows.
        for (mutate, label) in [
            (
                (|q: &mut MeshQualityReport| q.tet4_jacobian_det_min = Some(f64::NAN))
                    as fn(&mut MeshQualityReport),
                "Tet4 Jacobian determinant",
            ),
            (
                |q: &mut MeshQualityReport| q.tet4_jacobian_det_min = Some(f64::INFINITY),
                "Tet4 Jacobian determinant",
            ),
            (
                |q: &mut MeshQualityReport| q.tet4_jacobian_det_min = Some(f64::NEG_INFINITY),
                "Tet4 Jacobian determinant",
            ),
            (
                |q: &mut MeshQualityReport| q.tet4_jacobian_det_measured_count = 0,
                "Tet4 Jacobian determinant",
            ),
            (
                |q: &mut MeshQualityReport| q.tet4_jacobian_det_min = None,
                "Tet4 Jacobian determinant",
            ),
            (
                |q: &mut MeshQualityReport| q.hex8_jacobian_det_min = Some(f64::NAN),
                "Hex8 Jacobian determinant (sampled)",
            ),
            (
                |q: &mut MeshQualityReport| q.hex8_jacobian_det_min = Some(f64::INFINITY),
                "Hex8 Jacobian determinant (sampled)",
            ),
            (
                |q: &mut MeshQualityReport| q.hex8_jacobian_det_min = Some(f64::NEG_INFINITY),
                "Hex8 Jacobian determinant (sampled)",
            ),
            (
                |q: &mut MeshQualityReport| q.hex8_jacobian_det_measured_count = 0,
                "Hex8 Jacobian determinant (sampled)",
            ),
            (
                |q: &mut MeshQualityReport| q.hex8_jacobian_det_min = None,
                "Hex8 Jacobian determinant (sampled)",
            ),
        ] {
            let mut bad = full_quality_report();
            mutate(&mut bad);
            let row = find_row(&bad, label);
            assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
            assert_eq!(row.tone, RowTone::Warning, "{row:?}");
            let joined = mesh_quality_rows(Some(&bad))
                .iter()
                .map(|r| format!("{}={}", r.label, r.value))
                .collect::<Vec<_>>()
                .join("\n");
            assert!(
                !joined.contains("NaN") && !joined.contains("inf"),
                "{joined}"
            );
        }
    }

    #[test]
    fn mesh_quality_boundary_coverage_states() {
        fn coverage_row(report: &MeshQualityReport) -> DisplayRow {
            mesh_quality_rows(Some(report))
                .into_iter()
                .find(|r| r.label == "Boundary-face coverage")
                .expect("boundary coverage row present")
        }

        // Legacy / no-volume report: all-zero fields are UNAVAILABLE,
        // never assumed fully covered.
        let row = coverage_row(&MeshQualityReport::default());
        assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
        assert!(row.value.contains("not assumed covered"), "{row:?}");
        assert_eq!(row.tone, RowTone::Neutral);

        // Full coverage (the full report fixture): neutral.
        let row = coverage_row(&full_quality_report());
        assert!(
            row.value.starts_with("67/67 boundary faces covered"),
            "{row:?}"
        );
        assert!(row.value.contains("0 uncovered, 0 non-manifold"), "{row:?}");
        assert_eq!(row.tone, RowTone::Neutral);

        // Partial coverage warns with the uncovered count.
        let mut partial = full_quality_report();
        partial.covered_boundary_face_count = 60;
        partial.uncovered_boundary_face_count = 7;
        let row = coverage_row(&partial);
        assert!(
            row.value.starts_with("60/67 boundary faces covered"),
            "{row:?}"
        );
        assert!(row.value.contains("7 uncovered, 0 non-manifold"), "{row:?}");
        assert_eq!(row.tone, RowTone::Warning);

        // Non-manifold faces warn even at full boundary coverage.
        let mut non_manifold = full_quality_report();
        non_manifold.non_manifold_face_count = 2;
        let row = coverage_row(&non_manifold);
        assert!(row.value.contains("0 uncovered, 2 non-manifold"), "{row:?}");
        assert_eq!(row.tone, RowTone::Warning);

        // Inconsistent recorded counts are UNAVAILABLE with a
        // warning tone naming the inconsistency, never rendered as
        // a coverage figure (and integer counts cannot render
        // NaN/Inf): covered above the boundary total, and covered
        // plus uncovered not equalling it.
        for mutate in [
            (|q: &mut MeshQualityReport| q.covered_boundary_face_count = 68)
                as fn(&mut MeshQualityReport),
            |q: &mut MeshQualityReport| q.uncovered_boundary_face_count = 1,
            |q: &mut MeshQualityReport| {
                q.covered_boundary_face_count = 60;
                q.uncovered_boundary_face_count = 6;
            },
        ] {
            let mut inconsistent = full_quality_report();
            mutate(&mut inconsistent);
            let row = coverage_row(&inconsistent);
            assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
            assert!(row.value.contains("inconsistent"), "{row:?}");
            assert!(
                !row.value.contains("NaN") && !row.value.contains("inf"),
                "{row:?}"
            );
            assert_eq!(row.tone, RowTone::Warning, "{row:?}");
        }

        // Non-manifold faces alone (no boundary faces, none covered
        // or uncovered) are consistent and still render, warning
        // for the non-manifold count.
        let non_manifold_only = MeshQualityReport {
            non_manifold_face_count: 3,
            ..MeshQualityReport::default()
        };
        let row = coverage_row(&non_manifold_only);
        assert!(
            row.value.starts_with("0/0 boundary faces covered"),
            "{row:?}"
        );
        assert!(row.value.contains("0 uncovered, 3 non-manifold"), "{row:?}");
        assert_eq!(row.tone, RowTone::Warning);
    }

    #[test]
    fn mesh_quality_physical_groups_and_unreferenced_nodes() {
        fn find_row(report: &MeshQualityReport, label: &str) -> DisplayRow {
            mesh_quality_rows(Some(report))
                .into_iter()
                .find(|r| r.label == label)
                .unwrap_or_else(|| panic!("{label} row present"))
        }

        // Recorded detail: per-group counts sorted by name, and a
        // recorded 0 unreferenced shown as the recorded value.
        let row = find_row(&full_quality_report(), "Physical groups");
        assert!(
            row.value.contains("per-group counts: fixed: 20, load: 47"),
            "{row:?}"
        );
        assert_eq!(row.tone, RowTone::Neutral);
        let row = find_row(&full_quality_report(), "Unreferenced nodes");
        assert!(row.value.starts_with("0 of 1234"), "{row:?}");
        assert!(row.value.contains("recorded value"), "{row:?}");
        assert_eq!(row.tone, RowTone::Neutral);

        // More than 8 groups: first 8 listed, remainder named as
        // "+N more groups", never truncated silently.
        let mut many = full_quality_report();
        many.physical_group_element_counts =
            (1..=10).map(|i| (format!("g{i:02}"), 1_usize)).collect();
        many.physical_tagged_element_count = 10;
        many.untagged_element_count = 557;
        let row = find_row(&many, "Physical groups");
        assert!(row.value.contains("g01: 1"), "{row:?}");
        assert!(row.value.contains("g08: 1"), "{row:?}");
        assert!(row.value.contains("+2 more groups (not listed)"), "{row:?}");
        assert!(!row.value.contains("g09"), "{row:?}");
        assert_eq!(row.tone, RowTone::Neutral);

        // Blank tags: no named group for them, warning tone, and the
        // counts still reconcile (named 2 + blank 1 = tagged 3).
        let mut blank = full_quality_report();
        blank.physical_group_element_counts = [("solid".to_string(), 2)].into_iter().collect();
        blank.blank_physical_tag_count = 1;
        blank.physical_tagged_element_count = 3;
        blank.untagged_element_count = 564;
        let row = find_row(&blank, "Physical groups");
        assert!(row.value.contains("per-group counts: solid: 2"), "{row:?}");
        assert!(
            row.value.contains(
                "WARNING: 1 element(s) carry a blank (empty or \
                 whitespace-only) physical tag"
            ),
            "{row:?}"
        );
        assert_eq!(row.tone, RowTone::Warning);

        // Legacy report: tagged elements recorded but per-group
        // detail defaulted empty. The detail is UNAVAILABLE, never
        // "no groups", and the defaulted unreferenced 0 is likewise
        // UNAVAILABLE rather than proof every node is referenced.
        let mut legacy = full_quality_report();
        legacy.physical_group_element_counts.clear();
        legacy.blank_physical_tag_count = 0;
        legacy.unreferenced_node_count = 0;
        let row = find_row(&legacy, "Physical groups");
        assert!(
            row.value.contains("per-group counts UNAVAILABLE"),
            "{row:?}"
        );
        assert!(row.value.contains("not assumed to be no groups"), "{row:?}");
        assert_eq!(row.tone, RowTone::Warning);
        let row = find_row(&legacy, "Unreferenced nodes");
        assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
        assert!(
            row.value
                .contains("not assumed that every node is referenced"),
            "{row:?}"
        );
        assert_eq!(row.tone, RowTone::Warning);

        // A recorded unreferenced count above 0 warns with the count,
        // even on an otherwise legacy-shaped report (a legacy default
        // is 0, so a positive count was recorded).
        let mut orphaned = legacy.clone();
        orphaned.unreferenced_node_count = 5;
        let row = find_row(&orphaned, "Unreferenced nodes");
        assert!(row.value.starts_with("5 of 1234 nodes"), "{row:?}");
        assert!(
            row.value.contains("WARNING: unreferenced nodes present"),
            "{row:?}"
        );
        assert_eq!(row.tone, RowTone::Warning);

        // Inconsistent counts (unreferenced above the node total)
        // are UNAVAILABLE, never rendered as a fact; integer counts
        // cannot render NaN/Inf.
        let mut inconsistent = full_quality_report();
        inconsistent.unreferenced_node_count = inconsistent.node_count + 1;
        let row = find_row(&inconsistent, "Unreferenced nodes");
        assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
        assert!(
            !row.value.contains("NaN") && !row.value.contains("inf"),
            "{row:?}"
        );
        assert_eq!(row.tone, RowTone::Warning);
    }

    #[test]
    fn mesh_quality_mesh_health_and_physical_group_count_states() {
        fn find_row(report: &MeshQualityReport, label: &str) -> DisplayRow {
            mesh_quality_rows(Some(report))
                .into_iter()
                .find(|r| r.label == label)
                .unwrap_or_else(|| panic!("{label} row present"))
        }

        // Valid full report: the three rows render exactly as
        // recorded (also pinned by the exact-rows test above), and
        // an empty kind map with zero elements is valid, not a
        // mismatch.
        let row = find_row(&full_quality_report(), "Mesh");
        assert_eq!(row.value, "1234 nodes, 567 elements (tet4: 500, tri3: 67)");
        assert_eq!(row.tone, RowTone::Neutral);
        let row = find_row(&full_quality_report(), "Element health");
        assert_eq!(
            row.value,
            "2 degenerate, 1 inverted, 0 nonfinite, 1 malformed"
        );
        assert_eq!(row.tone, RowTone::Error);
        let row = find_row(&full_quality_report(), "Physical groups");
        assert_eq!(
            row.value,
            "67 of 567 elements tagged, 500 untagged; 2 node sets, \
             3 element sets; per-group counts: fixed: 20, load: 47"
        );
        assert_eq!(row.tone, RowTone::Neutral);
        let row = find_row(&MeshQualityReport::default(), "Mesh");
        assert_eq!(
            row.value,
            "0 nodes, 0 elements (no elements by kind reported)"
        );
        assert_eq!(row.tone, RowTone::Neutral);

        // Kind counts not summing to the element total, in either
        // direction: the breakdown is UNAVAILABLE, never rendered
        // as fact, while the totals are stated only as recorded.
        for tet4_count in [499_usize, 501] {
            let mut bad = full_quality_report();
            bad.element_counts_by_kind
                .insert("tet4".to_string(), tet4_count);
            let row = find_row(&bad, "Mesh");
            assert!(
                row.value
                    .starts_with("UNAVAILABLE — recorded element counts by kind do not reconcile"),
                "{row:?}"
            );
            assert!(row.value.contains("567 elements recorded"), "{row:?}");
            assert!(row.value.contains("not assumed good"), "{row:?}");
            assert!(!row.value.contains("tet4:"), "{row:?}");
            assert_eq!(row.tone, RowTone::Warning);
        }

        // A zero-count kind cannot come from the producer (entries
        // only increment), even when the sum still reconciles.
        let mut zero_kind = full_quality_report();
        zero_kind
            .element_counts_by_kind
            .insert("hex8".to_string(), 0);
        let row = find_row(&zero_kind, "Mesh");
        assert!(row.value.starts_with("UNAVAILABLE"), "{row:?}");
        assert!(!row.value.contains("hex8"), "{row:?}");
        assert_eq!(row.tone, RowTone::Warning);

        // A blank or whitespace-only kind name likewise, even when
        // the sum reconciles.
        for blank_name in ["", "  "] {
            let mut blank_kind = full_quality_report();
            blank_kind.element_counts_by_kind = [
                ("tet4".to_string(), 500_usize),
                (blank_name.to_string(), 67),
            ]
            .into_iter()
            .collect();
            let row = find_row(&blank_kind, "Mesh");
            assert!(row.value.starts_with("UNAVAILABLE"), "{row:?}");
            assert!(!row.value.contains("tet4:"), "{row:?}");
            assert_eq!(row.tone, RowTone::Warning);
        }

        // Each health count above the element total is
        // inconsistent: UNAVAILABLE, never assumed healthy, and the
        // recorded figures are not rendered.
        for field in 0..4 {
            let mut bad = full_quality_report();
            match field {
                0 => bad.degenerate_count = bad.element_count + 1,
                1 => bad.inverted_count = bad.element_count + 1,
                2 => bad.nonfinite_count = bad.element_count + 1,
                _ => bad.malformed_count = bad.element_count + 1,
            }
            let row = find_row(&bad, "Element health");
            assert!(
                row.value
                    .starts_with("UNAVAILABLE — a recorded element-health count exceeds"),
                "{row:?}"
            );
            assert!(row.value.contains("not assumed healthy"), "{row:?}");
            assert!(!row.value.contains("568"), "{row:?}");
            assert_eq!(row.tone, RowTone::Warning);
        }

        // Boundary: every health count equal to the element total
        // is valid — the counts may overlap on the same elements,
        // so their sum is not guarded.
        let mut boundary = full_quality_report();
        boundary.degenerate_count = boundary.element_count;
        boundary.inverted_count = boundary.element_count;
        boundary.nonfinite_count = boundary.element_count;
        boundary.malformed_count = boundary.element_count;
        let row = find_row(&boundary, "Element health");
        assert_eq!(
            row.value,
            "567 degenerate, 567 inverted, 567 nonfinite, 567 malformed"
        );
        assert_eq!(row.tone, RowTone::Error);

        // Tagged plus untagged not equalling the element total, in
        // either direction: the whole row is UNAVAILABLE and no
        // tagged/untagged or per-group figure renders as fact.
        for untagged_count in [499_usize, 501] {
            let mut bad = full_quality_report();
            bad.untagged_element_count = untagged_count;
            let row = find_row(&bad, "Physical groups");
            assert!(
                row.value
                    .starts_with("UNAVAILABLE — recorded tagged and untagged element counts"),
                "{row:?}"
            );
            assert!(!row.value.contains("67 of 567"), "{row:?}");
            assert!(!row.value.contains("per-group counts: fixed"), "{row:?}");
            assert_eq!(row.tone, RowTone::Warning);
        }

        // Saturating sum: an overflowing tagged count mismatches
        // rather than wrapping or panicking.
        let mut overflow = full_quality_report();
        overflow.physical_tagged_element_count = usize::MAX;
        overflow.untagged_element_count = 1;
        let row = find_row(&overflow, "Physical groups");
        assert!(row.value.starts_with("UNAVAILABLE"), "{row:?}");
        assert_eq!(row.tone, RowTone::Warning);
    }

    #[test]
    fn mesh_quality_element_volume_and_surface_area_states() {
        fn find_row(report: &MeshQualityReport, label: &str) -> DisplayRow {
            mesh_quality_rows(Some(report))
                .into_iter()
                .find(|r| r.label == label)
                .unwrap_or_else(|| panic!("{label} row present"))
        }

        // Normal values render in scientific notation with counts,
        // totals, and the signed-volume / area-magnitude semantics.
        let row = find_row(&full_quality_report(), "Element volume");
        assert!(
            row.value.contains("min 5.0000e-9 m^3, max 4.0000e-8 m^3")
                && row.value.contains("mean 1.5625e-8 m^3")
                && row.value.contains("500 Tet4/Hex8 volume elements measured")
                && row.value.contains("total signed 7.8125e-6 m^3")
                && row.value.contains("total positive 7.8125e-6 m^3")
                && !row.value.contains("WARNING"),
            "{row:?}"
        );
        assert_eq!(row.tone, RowTone::Neutral);
        let row = find_row(&full_quality_report(), "Surface area");
        assert!(
            row.value.contains("min 1.0000e-6 m^2, max 9.0000e-6 m^2")
                && row.value.contains("mean 4.0000e-6 m^2")
                && row
                    .value
                    .contains("67 Tri3/Quad4 surface elements measured")
                && !row.value.contains("WARNING"),
            "{row:?}"
        );
        assert_eq!(row.tone, RowTone::Neutral);

        // A negative minimum warns as inverted/degenerate, and a
        // signed total below the positive total warns that
        // negative-volume elements contribute.
        let mut inverted = full_quality_report();
        inverted.min_element_volume_m3 = Some(-2.0e-8);
        inverted.total_signed_volume_m3 = 5.0e-6;
        let row = find_row(&inverted, "Element volume");
        assert!(
            row.value.contains("min -2.0000e-8 m^3")
                && row.value.contains(
                    "WARNING: minimum signed volume <= 1e-15 m^3 indicates \
                     an inverted/degenerate volume element"
                )
                && row.value.contains(
                    "WARNING: total signed volume is below total positive \
                     volume, so negative-volume (inverted) elements contribute"
                ),
            "{row:?}"
        );
        assert_eq!(row.tone, RowTone::Warning);

        // The degenerate boundary is the structures eps: at eps the
        // volume and area rows warn, just above it they do not (no
        // absolute positive threshold is invented beyond eps). Equal
        // signed/positive totals earn no totals warning.
        let mut at_eps = full_quality_report();
        at_eps.min_element_volume_m3 = Some(MESH_QUALITY_DEGENERATE_MEASURE_EPS);
        at_eps.min_surface_area_m2 = Some(MESH_QUALITY_DEGENERATE_MEASURE_EPS);
        let row = find_row(&at_eps, "Element volume");
        assert_eq!(row.tone, RowTone::Warning);
        assert!(
            !row.value.contains("total signed volume is below"),
            "{row:?}"
        );
        let row = find_row(&at_eps, "Surface area");
        assert_eq!(row.tone, RowTone::Warning);
        assert!(
            row.value.contains(
                "WARNING: minimum area <= 1e-15 m^2 indicates a \
                 degenerate surface element"
            ),
            "{row:?}"
        );
        let mut above_eps = full_quality_report();
        above_eps.min_element_volume_m3 = Some(2.0 * MESH_QUALITY_DEGENERATE_MEASURE_EPS);
        above_eps.min_surface_area_m2 = Some(2.0 * MESH_QUALITY_DEGENERATE_MEASURE_EPS);
        assert_eq!(
            find_row(&above_eps, "Element volume").tone,
            RowTone::Neutral
        );
        assert_eq!(find_row(&above_eps, "Surface area").tone, RowTone::Neutral);

        // Nothing measured (legacy/default report): UNAVAILABLE with
        // a neutral tone, never assumed good.
        let row = find_row(&MeshQualityReport::default(), "Element volume");
        assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
        assert_eq!(row.tone, RowTone::Neutral);
        let row = find_row(&MeshQualityReport::default(), "Surface area");
        assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
        assert_eq!(row.tone, RowTone::Neutral);

        // Non-finite or inconsistent statistics/totals are never
        // rendered: UNAVAILABLE with a warning tone, and no NaN/inf
        // text anywhere in the rows.
        for mutate in [
            (|q: &mut MeshQualityReport| q.min_element_volume_m3 = Some(f64::NAN))
                as fn(&mut MeshQualityReport),
            |q: &mut MeshQualityReport| q.max_element_volume_m3 = Some(f64::INFINITY),
            |q: &mut MeshQualityReport| q.mean_element_volume_m3 = None,
            |q: &mut MeshQualityReport| q.total_signed_volume_m3 = f64::NAN,
            |q: &mut MeshQualityReport| q.total_positive_volume_m3 = f64::INFINITY,
            // min above max, and mean outside [min, max].
            |q: &mut MeshQualityReport| q.min_element_volume_m3 = Some(5.0e-8),
            |q: &mut MeshQualityReport| q.mean_element_volume_m3 = Some(5.0e-8),
            // Signed total above the positive total is impossible.
            |q: &mut MeshQualityReport| q.total_signed_volume_m3 = 9.0e-6,
            // Statistics recorded but a zero measured count.
            |q: &mut MeshQualityReport| q.volume_element_count = 0,
        ] {
            let mut bad = full_quality_report();
            mutate(&mut bad);
            let row = find_row(&bad, "Element volume");
            assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
            assert_eq!(row.tone, RowTone::Warning, "{row:?}");
            let joined = mesh_quality_rows(Some(&bad))
                .iter()
                .map(|r| format!("{}={}", r.label, r.value))
                .collect::<Vec<_>>()
                .join("\n");
            assert!(
                !joined.contains("NaN") && !joined.contains("inf"),
                "{joined}"
            );
        }
        for mutate in [
            (|q: &mut MeshQualityReport| q.min_surface_area_m2 = Some(f64::NAN))
                as fn(&mut MeshQualityReport),
            |q: &mut MeshQualityReport| q.max_surface_area_m2 = Some(f64::INFINITY),
            |q: &mut MeshQualityReport| q.mean_surface_area_m2 = None,
            // Areas are magnitudes: a negative minimum is impossible.
            |q: &mut MeshQualityReport| q.min_surface_area_m2 = Some(-1.0e-6),
            // min above max, and mean outside [min, max].
            |q: &mut MeshQualityReport| q.min_surface_area_m2 = Some(1.0e-5),
            |q: &mut MeshQualityReport| q.mean_surface_area_m2 = Some(1.0e-5),
            // Statistics recorded but a zero measured count.
            |q: &mut MeshQualityReport| q.surface_element_count = 0,
        ] {
            let mut bad = full_quality_report();
            mutate(&mut bad);
            let row = find_row(&bad, "Surface area");
            assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
            assert_eq!(row.tone, RowTone::Warning, "{row:?}");
            let joined = mesh_quality_rows(Some(&bad))
                .iter()
                .map(|r| format!("{}={}", r.label, r.value))
                .collect::<Vec<_>>()
                .join("\n");
            assert!(
                !joined.contains("NaN") && !joined.contains("inf"),
                "{joined}"
            );
        }
    }

    #[test]
    fn mesh_quality_aspect_ratio_states() {
        fn find_row(report: &MeshQualityReport) -> DisplayRow {
            mesh_quality_rows(Some(report))
                .into_iter()
                .find(|r| r.label == "Aspect ratio")
                .unwrap_or_else(|| panic!("Aspect ratio row present"))
        }

        // Full statistics render min/mean/max with the worst element
        // and both counts; poor elements above the warn threshold
        // warn, none is neutral.
        let row = find_row(&full_quality_report());
        assert!(
            row.value
                .contains("min 1.25, mean 2.50, max 12.34 on element 42")
                && row
                    .value
                    .contains("500 measured, 3 above the warn threshold"),
            "{row:?}"
        );
        assert_eq!(row.tone, RowTone::Warning);
        let mut clean = full_quality_report();
        clean.poor_aspect_count = 0;
        assert_eq!(find_row(&clean).tone, RowTone::Neutral);

        // A minimum of exactly 1 (equal longest/shortest edge) is
        // the smallest possible ratio and renders.
        let mut unit = full_quality_report();
        unit.aspect_ratio_min = Some(1.0);
        unit.aspect_ratio_mean = Some(1.0);
        unit.aspect_ratio_max = Some(1.0);
        unit.poor_aspect_count = 0;
        let row = find_row(&unit);
        assert!(
            row.value.contains("min 1.00, mean 1.00, max 1.00"),
            "{row:?}"
        );
        assert_eq!(row.tone, RowTone::Neutral);

        // Nothing measured (legacy/default report): UNAVAILABLE with
        // a neutral tone, never assumed good.
        let row = find_row(&MeshQualityReport::default());
        assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
        assert_eq!(row.tone, RowTone::Neutral);

        // Non-finite or inconsistent statistics/counts are never
        // rendered: UNAVAILABLE with a warning tone, and no NaN/inf
        // text anywhere in the rows.
        for mutate in [
            (|q: &mut MeshQualityReport| q.aspect_ratio_min = Some(f64::NAN))
                as fn(&mut MeshQualityReport),
            |q: &mut MeshQualityReport| q.aspect_ratio_max = Some(f64::INFINITY),
            |q: &mut MeshQualityReport| q.aspect_ratio_mean = Some(f64::NEG_INFINITY),
            // Incomplete statistics for a measured count.
            |q: &mut MeshQualityReport| q.aspect_ratio_min = None,
            |q: &mut MeshQualityReport| q.aspect_ratio_mean = None,
            // Longest/shortest edge cannot be below 1.
            |q: &mut MeshQualityReport| q.aspect_ratio_min = Some(0.99),
            // min above max, and mean outside [min, max] either way.
            |q: &mut MeshQualityReport| q.aspect_ratio_min = Some(13.0),
            |q: &mut MeshQualityReport| q.aspect_ratio_mean = Some(1.0),
            |q: &mut MeshQualityReport| q.aspect_ratio_mean = Some(13.0),
            // More poor elements than measured, and statistics or a
            // poor count recorded but a zero measured count.
            |q: &mut MeshQualityReport| q.poor_aspect_count = 501,
            |q: &mut MeshQualityReport| q.aspect_measured_count = 0,
            |q: &mut MeshQualityReport| {
                q.aspect_measured_count = 0;
                q.aspect_ratio_min = None;
                q.aspect_ratio_max = None;
                q.aspect_ratio_mean = None;
            },
        ] {
            let mut bad = full_quality_report();
            mutate(&mut bad);
            let row = find_row(&bad);
            assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
            assert_eq!(row.tone, RowTone::Warning, "{row:?}");
            let joined = mesh_quality_rows(Some(&bad))
                .iter()
                .map(|r| format!("{}={}", r.label, r.value))
                .collect::<Vec<_>>()
                .join("\n");
            assert!(
                !joined.contains("NaN") && !joined.contains("inf"),
                "{joined}"
            );
        }
    }

    #[test]
    fn mesh_quality_characteristic_size_states() {
        fn find_row(report: &MeshQualityReport) -> DisplayRow {
            mesh_quality_rows(Some(report))
                .into_iter()
                .find(|r| r.label == "Characteristic size h")
                .unwrap_or_else(|| panic!("Characteristic size h row present"))
        }

        // A valid recorded size renders neutrally; no size recorded
        // is the existing neutral unavailable text.
        let row = find_row(&full_quality_report());
        assert!(row.value.starts_with("2.5000 mm"), "{row:?}");
        assert_eq!(row.tone, RowTone::Neutral);
        let mut none = full_quality_report();
        none.characteristic_size_m = None;
        let row = find_row(&none);
        assert_eq!(
            row.value,
            "unavailable — no positive-volume elements measured."
        );
        assert_eq!(row.tone, RowTone::Neutral);

        // A recorded size that is non-finite, non-positive, or has
        // no volume elements behind it is never rendered as a size:
        // UNAVAILABLE with a warning tone, and no NaN/inf text
        // anywhere in the rows.
        for mutate in [
            (|q: &mut MeshQualityReport| q.characteristic_size_m = Some(f64::NAN))
                as fn(&mut MeshQualityReport),
            |q: &mut MeshQualityReport| q.characteristic_size_m = Some(f64::INFINITY),
            |q: &mut MeshQualityReport| q.characteristic_size_m = Some(f64::NEG_INFINITY),
            |q: &mut MeshQualityReport| q.characteristic_size_m = Some(-0.0025),
            |q: &mut MeshQualityReport| q.characteristic_size_m = Some(0.0),
            |q: &mut MeshQualityReport| q.volume_element_count = 0,
        ] {
            let mut bad = full_quality_report();
            mutate(&mut bad);
            let row = find_row(&bad);
            assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
            assert_eq!(row.tone, RowTone::Warning, "{row:?}");
            let joined = mesh_quality_rows(Some(&bad))
                .iter()
                .map(|r| format!("{}={}", r.label, r.value))
                .collect::<Vec<_>>()
                .join("\n");
            assert!(
                !joined.contains("NaN") && !joined.contains("inf"),
                "{joined}"
            );
        }
    }

    #[test]
    fn mesh_quality_tet4_mean_ratio_q_states() {
        fn find_row(report: &MeshQualityReport) -> DisplayRow {
            mesh_quality_rows(Some(report))
                .into_iter()
                .find(|r| r.label == "Tet4 mean-ratio q")
                .unwrap_or_else(|| panic!("Tet4 mean-ratio q row present"))
        }

        // The boundary q = 1 (equilateral) renders; nothing
        // measured is the existing neutral unavailable text.
        let mut unit = full_quality_report();
        unit.tet_quality_min = Some(1.0);
        unit.tet_quality_mean = Some(1.0);
        unit.poor_tet_quality_count = 0;
        let row = find_row(&unit);
        assert!(row.value.contains("min 1.0000"), "{row:?}");
        assert_eq!(row.tone, RowTone::Neutral);
        let mut none = full_quality_report();
        none.tet_quality_min = None;
        none.tet_quality_mean = None;
        none.tet_quality_measured_count = 0;
        none.poor_tet_quality_count = 0;
        let row = find_row(&none);
        assert_eq!(
            row.value,
            "unavailable — no positive-volume Tet4 elements measured."
        );
        assert_eq!(row.tone, RowTone::Neutral);

        // A minimum recorded with no measured tets, a minimum
        // outside (0, 1], more poor elements than measured, or
        // counts/a mean recorded with no minimum are never
        // rendered: UNAVAILABLE with a warning tone, and no NaN/inf
        // text anywhere in the rows.
        for mutate in [
            (|q: &mut MeshQualityReport| q.tet_quality_min = Some(f64::NAN))
                as fn(&mut MeshQualityReport),
            |q: &mut MeshQualityReport| q.tet_quality_min = Some(f64::INFINITY),
            |q: &mut MeshQualityReport| q.tet_quality_min = Some(1.5),
            |q: &mut MeshQualityReport| q.tet_quality_min = Some(0.0),
            |q: &mut MeshQualityReport| q.tet_quality_min = Some(-0.5),
            |q: &mut MeshQualityReport| q.tet_quality_measured_count = 0,
            |q: &mut MeshQualityReport| {
                q.poor_tet_quality_count = q.tet_quality_measured_count + 1;
            },
            // Measured tets recorded but no minimum.
            |q: &mut MeshQualityReport| q.tet_quality_min = None,
        ] {
            let mut bad = full_quality_report();
            mutate(&mut bad);
            let row = find_row(&bad);
            assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
            assert_eq!(row.tone, RowTone::Warning, "{row:?}");
            let joined = mesh_quality_rows(Some(&bad))
                .iter()
                .map(|r| format!("{}={}", r.label, r.value))
                .collect::<Vec<_>>()
                .join("\n");
            assert!(
                !joined.contains("NaN") && !joined.contains("inf"),
                "{joined}"
            );
        }

        // A mean that is non-finite or outside [min, 1] is filtered
        // to "unavailable"; the measured minimum still shows.
        for mean in [f64::NAN, f64::INFINITY, 0.05, 1.5] {
            let mut bad_mean = full_quality_report();
            bad_mean.tet_quality_mean = Some(mean);
            bad_mean.poor_tet_quality_count = 0;
            let row = find_row(&bad_mean);
            assert!(
                row.value
                    .contains("min 0.0876 on element 7, mean unavailable"),
                "{row:?}"
            );
            assert_eq!(row.tone, RowTone::Neutral, "{row:?}");
            assert!(
                !row.value.contains("NaN") && !row.value.contains("inf"),
                "{row:?}"
            );
        }
    }

    #[test]
    fn mesh_quality_hex8_tri3_quad4_skewness_states() {
        fn find_row(report: &MeshQualityReport, label: &str) -> DisplayRow {
            mesh_quality_rows(Some(report))
                .into_iter()
                .find(|r| r.label == label)
                .unwrap_or_else(|| panic!("{label} row present"))
        }
        type Mutate = fn(&mut MeshQualityReport);

        // Valid boundary values still render: scaled Jacobian at
        // -1/1, Tri3 q at 1, skewness at 0/1.
        for (label, mutate, needle) in [
            (
                "Hex8 scaled Jacobian",
                (|q: &mut MeshQualityReport| {
                    q.hex8_scaled_jacobian_min = Some(-1.0);
                    q.hex8_scaled_jacobian_mean = Some(-1.0);
                }) as Mutate,
                "min -1.0000 on element 11, mean -1.0000",
            ),
            (
                "Tri3 mean-ratio q",
                (|q: &mut MeshQualityReport| {
                    q.tri_quality_min = Some(1.0);
                    q.tri_quality_mean = Some(1.0);
                    q.poor_tri_quality_count = 0;
                }) as Mutate,
                "min 1.0000 on element 13, mean 1.0000",
            ),
            (
                "Quad4 scaled Jacobian",
                (|q: &mut MeshQualityReport| {
                    q.quad4_scaled_jacobian_min = Some(-1.0);
                    q.quad4_scaled_jacobian_mean = Some(0.0);
                }) as Mutate,
                "min -1.0000 on element 17, mean 0.0000",
            ),
            (
                "Tri3 skewness",
                (|q: &mut MeshQualityReport| {
                    q.tri_skewness_max = Some(0.0);
                    q.tri_skewness_mean = Some(0.0);
                    q.poor_tri_skewness_count = 0;
                }) as Mutate,
                "max 0.0000 on element 21, mean 0.0000",
            ),
            (
                "Quad4 skewness",
                (|q: &mut MeshQualityReport| {
                    q.quad4_skewness_max = Some(1.0);
                    q.quad4_skewness_mean = Some(1.0);
                }) as Mutate,
                "max 1.0000 on element 25, mean 1.0000",
            ),
        ] {
            let mut valid = full_quality_report();
            mutate(&mut valid);
            let row = find_row(&valid, label);
            assert!(row.value.contains(needle), "{row:?}");
            assert_eq!(row.tone, RowTone::Neutral, "{row:?}");
        }

        // Nothing recorded is the existing neutral unavailable text.
        for (label, mutate, expected) in [
            (
                "Hex8 scaled Jacobian",
                (|q: &mut MeshQualityReport| {
                    q.hex8_scaled_jacobian_min = None;
                    q.hex8_scaled_jacobian_mean = None;
                    q.hex8_scaled_jacobian_measured_count = 0;
                    q.poor_hex8_scaled_jacobian_count = 0;
                }) as Mutate,
                "UNAVAILABLE — no Hex8 elements measured for scaled Jacobian \
                 (none present, all excluded as degenerate/non-finite, or a \
                 legacy report written before it was recorded); not assumed good.",
            ),
            (
                "Tri3 mean-ratio q",
                (|q: &mut MeshQualityReport| {
                    q.tri_quality_min = None;
                    q.tri_quality_mean = None;
                    q.tri_quality_measured_count = 0;
                    q.poor_tri_quality_count = 0;
                }) as Mutate,
                "UNAVAILABLE — no Tri3 elements measured for mean-ratio q \
                 (none present, all excluded as degenerate/non-finite, or a \
                 legacy report written before it was recorded); not assumed good.",
            ),
            (
                "Quad4 scaled Jacobian",
                (|q: &mut MeshQualityReport| {
                    q.quad4_scaled_jacobian_min = None;
                    q.quad4_scaled_jacobian_mean = None;
                    q.quad4_scaled_jacobian_measured_count = 0;
                    q.poor_quad4_scaled_jacobian_count = 0;
                }) as Mutate,
                "UNAVAILABLE — no Quad4 elements measured for scaled Jacobian \
                 (none present, all excluded as degenerate/non-finite, or a \
                 legacy report written before it was recorded); not assumed good.",
            ),
            (
                "Tri3 skewness",
                (|q: &mut MeshQualityReport| {
                    q.tri_skewness_max = None;
                    q.tri_skewness_mean = None;
                    q.tri_skewness_measured_count = 0;
                    q.poor_tri_skewness_count = 0;
                }) as Mutate,
                "UNAVAILABLE — no Tri3 elements measured for skewness \
                 (none present, all excluded as degenerate/non-finite, or a \
                 legacy report written before it was recorded); not assumed good.",
            ),
            (
                "Quad4 skewness",
                (|q: &mut MeshQualityReport| {
                    q.quad4_skewness_max = None;
                    q.quad4_skewness_mean = None;
                    q.quad4_skewness_measured_count = 0;
                    q.poor_quad4_skewness_count = 0;
                }) as Mutate,
                "UNAVAILABLE — no Quad4 elements measured for skewness \
                 (none present, all excluded as degenerate/non-finite, or a \
                 legacy report written before it was recorded); not assumed good.",
            ),
        ] {
            let mut none = full_quality_report();
            mutate(&mut none);
            let row = find_row(&none, label);
            assert_eq!(row.value, expected, "{row:?}");
            assert_eq!(row.tone, RowTone::Neutral, "{row:?}");
        }

        // A minimum/maximum outside its mathematical range, recorded
        // with no measured elements, more poor elements than
        // measured, or counts/a mean recorded with no minimum/maximum
        // are never rendered: UNAVAILABLE with a warning tone, and no
        // NaN/inf text anywhere in the rows.
        let invalid: Vec<(&str, Vec<Mutate>)> = vec![
            (
                "Hex8 scaled Jacobian",
                vec![
                    |q| q.hex8_scaled_jacobian_min = Some(f64::NAN),
                    |q| q.hex8_scaled_jacobian_min = Some(f64::INFINITY),
                    |q| q.hex8_scaled_jacobian_min = Some(1.5),
                    |q| q.hex8_scaled_jacobian_min = Some(-1.5),
                    |q| q.hex8_scaled_jacobian_measured_count = 0,
                    |q| {
                        q.poor_hex8_scaled_jacobian_count =
                            q.hex8_scaled_jacobian_measured_count + 1;
                    },
                    // Measured elements recorded but no minimum.
                    |q| q.hex8_scaled_jacobian_min = None,
                    // Only a mean recorded.
                    |q| {
                        q.hex8_scaled_jacobian_min = None;
                        q.hex8_scaled_jacobian_measured_count = 0;
                        q.poor_hex8_scaled_jacobian_count = 0;
                    },
                    // Only a poor count recorded.
                    |q| {
                        q.hex8_scaled_jacobian_min = None;
                        q.hex8_scaled_jacobian_mean = None;
                        q.hex8_scaled_jacobian_measured_count = 0;
                        q.poor_hex8_scaled_jacobian_count = 1;
                    },
                ],
            ),
            (
                "Tri3 mean-ratio q",
                vec![
                    |q| q.tri_quality_min = Some(f64::NAN),
                    |q| q.tri_quality_min = Some(f64::INFINITY),
                    |q| q.tri_quality_min = Some(1.5),
                    |q| q.tri_quality_min = Some(0.0),
                    |q| q.tri_quality_min = Some(-0.5),
                    |q| q.tri_quality_measured_count = 0,
                    |q| q.poor_tri_quality_count = q.tri_quality_measured_count + 1,
                    |q| q.tri_quality_min = None,
                    |q| {
                        q.tri_quality_min = None;
                        q.tri_quality_measured_count = 0;
                        q.poor_tri_quality_count = 0;
                    },
                    |q| {
                        q.tri_quality_min = None;
                        q.tri_quality_mean = None;
                        q.tri_quality_measured_count = 0;
                        q.poor_tri_quality_count = 1;
                    },
                ],
            ),
            (
                "Quad4 scaled Jacobian",
                vec![
                    |q| q.quad4_scaled_jacobian_min = Some(f64::NAN),
                    |q| q.quad4_scaled_jacobian_min = Some(f64::INFINITY),
                    |q| q.quad4_scaled_jacobian_min = Some(1.5),
                    |q| q.quad4_scaled_jacobian_min = Some(-1.5),
                    |q| q.quad4_scaled_jacobian_measured_count = 0,
                    |q| {
                        q.poor_quad4_scaled_jacobian_count =
                            q.quad4_scaled_jacobian_measured_count + 1;
                    },
                    |q| q.quad4_scaled_jacobian_min = None,
                    |q| {
                        q.quad4_scaled_jacobian_min = None;
                        q.quad4_scaled_jacobian_measured_count = 0;
                        q.poor_quad4_scaled_jacobian_count = 0;
                    },
                    |q| {
                        q.quad4_scaled_jacobian_min = None;
                        q.quad4_scaled_jacobian_mean = None;
                        q.quad4_scaled_jacobian_measured_count = 0;
                        q.poor_quad4_scaled_jacobian_count = 1;
                    },
                ],
            ),
            (
                "Tri3 skewness",
                vec![
                    |q| q.tri_skewness_max = Some(f64::NAN),
                    |q| q.tri_skewness_max = Some(f64::INFINITY),
                    |q| q.tri_skewness_max = Some(1.5),
                    |q| q.tri_skewness_max = Some(-0.1),
                    |q| q.tri_skewness_measured_count = 0,
                    |q| q.poor_tri_skewness_count = q.tri_skewness_measured_count + 1,
                    // Measured elements recorded but no maximum.
                    |q| q.tri_skewness_max = None,
                    // Only a mean recorded.
                    |q| {
                        q.tri_skewness_max = None;
                        q.tri_skewness_measured_count = 0;
                        q.poor_tri_skewness_count = 0;
                    },
                    // Only a poor count recorded.
                    |q| {
                        q.tri_skewness_max = None;
                        q.tri_skewness_mean = None;
                        q.tri_skewness_measured_count = 0;
                        q.poor_tri_skewness_count = 1;
                    },
                ],
            ),
            (
                "Quad4 skewness",
                vec![
                    |q| q.quad4_skewness_max = Some(f64::NAN),
                    |q| q.quad4_skewness_max = Some(f64::INFINITY),
                    |q| q.quad4_skewness_max = Some(1.5),
                    |q| q.quad4_skewness_max = Some(-0.1),
                    |q| q.quad4_skewness_measured_count = 0,
                    |q| {
                        q.poor_quad4_skewness_count = q.quad4_skewness_measured_count + 1;
                    },
                    |q| q.quad4_skewness_max = None,
                    |q| {
                        q.quad4_skewness_max = None;
                        q.quad4_skewness_measured_count = 0;
                        q.poor_quad4_skewness_count = 0;
                    },
                    |q| {
                        q.quad4_skewness_max = None;
                        q.quad4_skewness_mean = None;
                        q.quad4_skewness_measured_count = 0;
                        q.poor_quad4_skewness_count = 1;
                    },
                ],
            ),
        ];
        for (label, mutations) in invalid {
            for mutate in mutations {
                let mut bad = full_quality_report();
                mutate(&mut bad);
                let row = find_row(&bad, label);
                assert!(row.value.contains("UNAVAILABLE"), "{row:?}");
                assert_eq!(row.tone, RowTone::Warning, "{row:?}");
                let joined = mesh_quality_rows(Some(&bad))
                    .iter()
                    .map(|r| format!("{}={}", r.label, r.value))
                    .collect::<Vec<_>>()
                    .join("\n");
                assert!(
                    !joined.contains("NaN") && !joined.contains("inf"),
                    "{joined}"
                );
            }
        }

        // A mean that is non-finite or inconsistent with the
        // minimum/maximum (below the min, above 1, or above the
        // skewness max / below 0) is filtered to "unavailable"; the
        // measured minimum/maximum still shows.
        let bad_means: Vec<(&str, &str, Vec<Mutate>)> = vec![
            (
                "Hex8 scaled Jacobian",
                "min 0.4321 on element 11, mean unavailable",
                vec![
                    |q| q.hex8_scaled_jacobian_mean = Some(f64::NAN),
                    |q| q.hex8_scaled_jacobian_mean = Some(f64::INFINITY),
                    |q| q.hex8_scaled_jacobian_mean = Some(0.4),
                    |q| q.hex8_scaled_jacobian_mean = Some(1.5),
                ],
            ),
            (
                "Tri3 mean-ratio q",
                "min 0.3456 on element 13, mean unavailable",
                vec![
                    |q| {
                        q.tri_quality_mean = Some(f64::NAN);
                        q.poor_tri_quality_count = 0;
                    },
                    |q| {
                        q.tri_quality_mean = Some(0.3);
                        q.poor_tri_quality_count = 0;
                    },
                    |q| {
                        q.tri_quality_mean = Some(1.5);
                        q.poor_tri_quality_count = 0;
                    },
                ],
            ),
            (
                "Quad4 scaled Jacobian",
                "min 0.5678 on element 17, mean unavailable",
                vec![
                    |q| q.quad4_scaled_jacobian_mean = Some(f64::NAN),
                    |q| q.quad4_scaled_jacobian_mean = Some(0.5),
                    |q| q.quad4_scaled_jacobian_mean = Some(1.5),
                ],
            ),
            (
                "Tri3 skewness",
                "max 0.9123 on element 21, mean unavailable",
                vec![
                    |q| {
                        q.tri_skewness_mean = Some(f64::NAN);
                        q.poor_tri_skewness_count = 0;
                    },
                    |q| {
                        q.tri_skewness_mean = Some(-0.1);
                        q.poor_tri_skewness_count = 0;
                    },
                    // Above the recorded max, though within [0, 1].
                    |q| {
                        q.tri_skewness_mean = Some(0.95);
                        q.poor_tri_skewness_count = 0;
                    },
                ],
            ),
            (
                "Quad4 skewness",
                "max 0.3456 on element 25, mean unavailable",
                vec![
                    |q| q.quad4_skewness_mean = Some(f64::INFINITY),
                    |q| q.quad4_skewness_mean = Some(-0.1),
                    |q| q.quad4_skewness_mean = Some(0.5),
                ],
            ),
        ];
        for (label, needle, mutations) in bad_means {
            for mutate in mutations {
                let mut bad_mean = full_quality_report();
                mutate(&mut bad_mean);
                let row = find_row(&bad_mean, label);
                assert!(row.value.contains(needle), "{row:?}");
                assert_eq!(row.tone, RowTone::Neutral, "{row:?}");
                assert!(
                    !row.value.contains("NaN") && !row.value.contains("inf"),
                    "{row:?}"
                );
            }
        }
    }

    #[test]
    fn mesh_quality_missing_report_is_unavailable_not_good() {
        let rows = mesh_quality_rows(None);
        assert_eq!(rows.len(), 1);
        assert!(rows[0].value.contains("UNAVAILABLE"), "{rows:?}");
        assert!(rows[0].value.contains("not assumed good"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Warning);
    }

    fn stress_summary_with_regions() -> StressSingularitySummary {
        StressSingularitySummary {
            quantity: "elemental_von_mises_pa".to_string(),
            averaging: AveragingPolicy::Elemental,
            averaging_note: "elemental values only; no nodal averaging or \
                             extrapolation is performed here"
                .to_string(),
            element_count: 100,
            singular_element_count: 5,
            global_max: LabelledStressPeak {
                element_id: 42,
                von_mises_pa: 250e6,
                singular_region_labels: vec!["sharp corner".to_string(), "fixed edge".to_string()],
            },
            max_away_from_singular: Some(LabelledStressPeak {
                element_id: 7,
                von_mises_pa: 120e6,
                singular_region_labels: Vec::new(),
            }),
            singular_regions: vec![
                SingularRegionPeak {
                    label: "sharp corner".to_string(),
                    element_count: 3,
                    max: LabelledStressPeak {
                        element_id: 42,
                        von_mises_pa: 250e6,
                        singular_region_labels: vec![
                            "sharp corner".to_string(),
                            "fixed edge".to_string(),
                        ],
                    },
                },
                SingularRegionPeak {
                    label: "fixed edge".to_string(),
                    element_count: 4,
                    max: LabelledStressPeak {
                        element_id: 9,
                        von_mises_pa: 200e6,
                        singular_region_labels: vec!["fixed edge".to_string()],
                    },
                },
            ],
            note: "a peak inside a singular region may grow without bound \
                   under refinement and must not be reported as converged"
                .to_string(),
        }
    }

    #[test]
    fn stress_singularity_none_is_unavailable() {
        let rows = stress_singularity_rows(None);
        assert_eq!(rows.len(), 1);
        assert!(rows[0].value.contains("UNAVAILABLE"), "{rows:?}");
        assert!(rows[0].value.contains("nothing loaded"), "{rows:?}");
        assert!(rows[0].value.contains("not assumed"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Warning);
    }

    #[test]
    fn stress_singularity_error_names_refusal_verbatim() {
        let summary: Result<StressSingularitySummary, String> = Err(
            "field 'element_von_mises_pa': got 3 values for 4 mesh elements; \
             lengths must match exactly"
                .to_string(),
        );
        let rows = stress_singularity_rows(Some(&summary));
        assert_eq!(rows.len(), 1);
        assert!(rows[0].value.contains("could not be computed"), "{rows:?}");
        assert!(
            rows[0].value.contains(
                "field 'element_von_mises_pa': got 3 values for 4 mesh \
                 elements; lengths must match exactly"
            ),
            "{rows:?}"
        );
        assert!(rows[0].value.contains("global max not guessed"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Error);
    }

    #[test]
    fn stress_singularity_with_regions_labels_each_peak() {
        let summary = Ok(stress_summary_with_regions());
        let rows = stress_singularity_rows(Some(&summary));
        let text: Vec<String> = rows
            .iter()
            .map(|r| format!("{}={}", r.label, r.value))
            .collect();
        assert_eq!(rows.len(), 7, "{rows:?}");
        assert_eq!(
            text[0],
            "Quantity / averaging=elemental_von_mises_pa — elemental, \
             unaveraged; elemental values only; no nodal averaging or \
             extrapolation is performed here"
        );
        assert_eq!(
            text[1],
            "Elements=100 elements, 5 in named singular regions"
        );
        assert_eq!(
            text[2],
            "Global max=250.000 MPa (2.500e8 Pa) on element 42, in singular \
             region(s): sharp corner, fixed edge"
        );
        assert_eq!(rows[2].tone, RowTone::Warning);
        assert_eq!(
            text[3],
            "Max away from singular=120.000 MPa (1.200e8 Pa) on element 7, \
             in no named singular region"
        );
        assert_eq!(
            text[4],
            "Singular region · sharp corner=3 elements, max 250.000 MPa \
             (2.500e8 Pa) on element 42, in singular region(s): sharp \
             corner, fixed edge"
        );
        assert_eq!(
            text[5],
            "Singular region · fixed edge=4 elements, max 200.000 MPa \
             (2.000e8 Pa) on element 9, in singular region(s): fixed edge"
        );
        assert_eq!(
            text[6],
            "Note=a peak inside a singular region may grow without bound \
             under refinement and must not be reported as converged"
        );
    }

    #[test]
    fn stress_singularity_without_regions_away_is_unavailable_not_global() {
        let mut summary = stress_summary_with_regions();
        summary.singular_element_count = 0;
        summary.global_max.singular_region_labels.clear();
        summary.max_away_from_singular = None;
        summary.singular_regions.clear();
        summary.note = "no singular regions supplied: the away-from-singular \
                        maximum is unavailable"
            .to_string();
        let summary = Ok(summary);
        let rows = stress_singularity_rows(Some(&summary));
        assert_eq!(rows.len(), 5, "{rows:?}");
        assert_eq!(
            rows[2].value,
            "250.000 MPa (2.500e8 Pa) on element 42, in no named singular region"
        );
        assert_eq!(rows[3].label, "Max away from singular");
        assert!(rows[3].value.contains("UNAVAILABLE"), "{rows:?}");
        assert!(
            rows[3]
                .value
                .contains("no singular regions could be named from the"),
            "{rows:?}"
        );
        assert!(rows[3].value.contains("not guessed"), "{rows:?}");
        assert!(
            rows[3]
                .value
                .contains("must not be read as converged or away-from-singular"),
            "{rows:?}"
        );
        // The unavailable away maximum must not reuse the global value.
        assert!(!rows[3].value.contains("250.000 MPa"), "{rows:?}");
        assert_eq!(rows[3].tone, RowTone::Warning);
        assert_eq!(
            rows[4].value,
            "no singular regions supplied: the away-from-singular maximum \
             is unavailable"
        );
    }

    #[test]
    fn stress_singularity_all_elements_singular_away_unavailable_counts_reconcile() {
        let mut summary = stress_summary_with_regions();
        summary.singular_element_count = 100;
        summary.singular_regions[0].element_count = 60;
        summary.singular_regions[1].element_count = 40;
        summary.max_away_from_singular = None;
        let summary = Ok(summary);
        let rows = stress_singularity_rows(Some(&summary));
        assert_eq!(rows[1].value, "100 elements, 100 in named singular regions");
        assert_eq!(rows[1].tone, RowTone::Neutral);
        assert!(
            rows[3]
                .value
                .contains("every element is in a named singular region"),
            "{rows:?}"
        );
        assert_eq!(rows[3].tone, RowTone::Warning);
    }

    #[test]
    fn stress_singularity_inconsistent_recorded_summary_rows_unavailable() {
        // Each mutation breaks one producer invariant; the named
        // row renders UNAVAILABLE with a warning and no figure as
        // fact, and no NaN/inf ever prints.
        type SummaryMutation = Box<dyn Fn(&mut StressSingularitySummary)>;
        let cases: Vec<(&str, SummaryMutation)> = vec![
            (
                "Quantity / averaging",
                Box::new(|s| s.quantity = "von_mises".into()),
            ),
            (
                "Quantity / averaging",
                Box::new(|s| s.averaging = AveragingPolicy::NodalAveraged),
            ),
            (
                "Quantity / averaging",
                Box::new(|s| s.averaging_note = "  ".into()),
            ),
            ("Elements", Box::new(|s| s.element_count = 0)),
            ("Elements", Box::new(|s| s.singular_element_count = 101)),
            // Singular count above the sum of region counts (3 + 4).
            ("Elements", Box::new(|s| s.singular_element_count = 8)),
            (
                "Elements",
                Box::new(|s| s.singular_regions[0].element_count = 0),
            ),
            // Region count above the singular total.
            (
                "Elements",
                Box::new(|s| s.singular_regions[0].element_count = 6),
            ),
            (
                "Global max",
                Box::new(|s| s.global_max.von_mises_pa = f64::NAN),
            ),
            ("Global max", Box::new(|s| s.global_max.von_mises_pa = -1.0)),
            (
                "Global max",
                Box::new(|s| s.global_max.singular_region_labels = vec!["ghost".into()]),
            ),
            // Unlabelled global peak that is not the away maximum.
            (
                "Global max",
                Box::new(|s| s.global_max.singular_region_labels.clear()),
            ),
            // Same element as the global peak, different value.
            (
                "Singular region · sharp corner",
                Box::new(|s| s.singular_regions[0].max.von_mises_pa = 240e6),
            ),
            (
                "Singular region · sharp corner",
                Box::new(|s| s.singular_regions[0].label = " ".into()),
            ),
            // Region peak labels missing the region itself.
            (
                "Singular region · fixed edge",
                Box::new(|s| {
                    s.singular_regions[1].max.singular_region_labels = vec!["sharp corner".into()]
                }),
            ),
            // Region peak above the global maximum.
            (
                "Singular region · fixed edge",
                Box::new(|s| s.singular_regions[1].max.von_mises_pa = 260e6),
            ),
            (
                "Max away from singular",
                Box::new(|s| {
                    s.max_away_from_singular.as_mut().unwrap().von_mises_pa = f64::INFINITY
                }),
            ),
            (
                "Max away from singular",
                Box::new(|s| {
                    s.max_away_from_singular
                        .as_mut()
                        .unwrap()
                        .singular_region_labels = vec!["sharp corner".into()]
                }),
            ),
            // Away peak above the global maximum.
            (
                "Max away from singular",
                Box::new(|s| s.max_away_from_singular.as_mut().unwrap().von_mises_pa = 260e6),
            ),
            // Equal away peak with a smaller element id than the
            // global peak beats the smallest-id tie break.
            (
                "Max away from singular",
                Box::new(|s| s.max_away_from_singular.as_mut().unwrap().von_mises_pa = 250e6),
            ),
            // Away maximum missing although regions were named and
            // not every element is in one.
            (
                "Max away from singular",
                Box::new(|s| s.max_away_from_singular = None),
            ),
            ("Note", Box::new(|s| s.note = String::new())),
        ];
        for (label, mutate) in cases {
            let mut summary = stress_summary_with_regions();
            mutate(&mut summary);
            let summary = Ok(summary);
            let rows = stress_singularity_rows(Some(&summary));
            let row = rows
                .iter()
                .find(|r| r.label == label || r.label == "Singular region")
                .unwrap_or_else(|| panic!("no row {label} in {rows:?}"));
            assert!(row.value.starts_with("UNAVAILABLE"), "{label}: {rows:?}");
            assert_eq!(row.tone, RowTone::Warning, "{label}: {rows:?}");
            assert!(
                rows.iter()
                    .all(|r| !r.value.contains("NaN") && !r.value.contains("inf")),
                "{label}: {rows:?}"
            );
        }

        // An away maximum recorded when no regions were named.
        let mut summary = stress_summary_with_regions();
        summary.singular_element_count = 0;
        summary.global_max.singular_region_labels.clear();
        summary.singular_regions.clear();
        let summary = Ok(summary);
        let rows = stress_singularity_rows(Some(&summary));
        assert!(rows[3].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(rows[3].value.contains("inconsistent"), "{rows:?}");
        assert_eq!(rows[3].tone, RowTone::Warning);

        // Unaffected rows still render: a blank note alone does not
        // falsify the peaks.
        let mut summary = stress_summary_with_regions();
        summary.note = String::new();
        let summary = Ok(summary);
        let rows = stress_singularity_rows(Some(&summary));
        assert_eq!(
            rows[2].value,
            "250.000 MPa (2.500e8 Pa) on element 42, in singular \
             region(s): sharp corner, fixed edge"
        );
        assert!(rows[6].value.starts_with("UNAVAILABLE"), "{rows:?}");
    }

    /// Scene whose mesh node sets are surface groups: `face_1` fixed,
    /// `face_3` loaded, `face_2`/`face_4` free sides sharing the
    /// junction edge nodes 2 and 5 respectively.
    fn naming_scene() -> StructScene {
        use blackbird_structures::assemble::PointLoad;
        use blackbird_structures::{ElementKind, ElementRecord};
        let element = |id: usize, nodes: [usize; 4]| ElementRecord {
            id,
            kind: ElementKind::Tet4,
            nodes: nodes.to_vec(),
            physical_tag: None,
        };
        StructScene {
            schema_version: "test".into(),
            case_name: "naming".into(),
            seed: 0,
            analysis: Default::default(),
            material: "test".into(),
            bar_area_m2: 1.0e-4,
            sections: Default::default(),
            mesh: StructMesh {
                nodes: (0..8).map(|i| [i as f64, 0.0, 0.0]).collect(),
                elements: vec![
                    element(0, [0, 1, 2, 3]),
                    element(1, [2, 3, 4, 5]),
                    element(2, [4, 5, 6, 7]),
                    element(3, [5, 6, 7, 1]),
                ],
                node_sets: [
                    ("face_1".to_string(), vec![0, 1, 2]),
                    ("face_2".to_string(), vec![2, 3, 4]),
                    ("face_3".to_string(), vec![5, 6, 7]),
                    ("face_4".to_string(), vec![3, 4, 5]),
                ]
                .into_iter()
                .collect(),
                element_sets: Default::default(),
            },
            dirichlet_bcs: Vec::new(),
            constraint_presets: vec![ConstraintPreset::Fixed {
                nodes: vec![0, 1, 2],
            }],
            point_loads: [5, 6, 7]
                .iter()
                .map(|&node| PointLoad {
                    node,
                    force: [0.0, -10.0, 0.0],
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

    fn naming_provenance() -> AnalysisProvenance {
        AnalysisProvenance {
            document_hash: "a".repeat(64),
            body_hash: None,
            part_id: "bracket".into(),
            engineering_setup_hash: None,
            material: MaterialProvenance {
                name: "Al 7075-T6".into(),
                youngs_modulus_pa: None,
                poisson_ratio: None,
                density_kg_m3: 2810.0,
                yield_strength_pa: None,
                ultimate_strength_pa: None,
            },
            mesh_node_count: 8,
            mesh_element_count: 4,
            mesh_global_size_m: 0.005,
            mesh_min_size_m: None,
            mesh_max_size_m: None,
            mesh_element_family: "tet4".into(),
            fixed_face_names: vec!["FixedSupport_01".into()],
            fixed_node_count: 3,
            load_face_names: vec!["LoadFace_01".into()],
            point_load_count: 3,
            solver: "blackbird-structures".into(),
            solver_version: "0.1.0".into(),
            run_id: "run-1".into(),
            results_hash: "c".repeat(64),
            solver_scene_hash: "d".repeat(64),
            units: "SI (m, N, Pa, N*m)".into(),
            warnings: Vec::new(),
            equilibrium: EquilibriumReport::new([0.0; 3], [0.0; 3], [0.0; 3], [0.0; 3]),
            convergence_state: ConvergenceState::NotAssessed,
            recorded_at_unix_seconds: None,
        }
    }

    #[test]
    fn naming_isolates_support_and_load_junction_edges() {
        let scene = naming_scene();
        let bindings = vec![FaceMeshBinding {
            kernel_face_id: 7,
            surface_group: "face_1".into(),
            node_count: 3,
            area_rel_error: 0.0,
            centroid_error_m: 0.0,
            confidence: 1.0,
            score_margin: None,
            candidates_considered: 1,
            tolerance: None,
        }];
        let provenance = naming_provenance();
        let naming = singular_region_naming(&scene, &bindings, Some(&provenance));
        assert_eq!(naming.regions.len(), 2, "{naming:?}");
        // Fixed face_1 junction node is 2 (shared with free face_2);
        // elements touching it are 0 and 1. CAD face id from binding.
        assert_eq!(
            naming.regions[0].label,
            "fixed support edge · face_1 (CAD face 7)"
        );
        assert_eq!(naming.regions[0].element_ids, vec![0, 1]);
        // Load face_3 junction node is 5 (shared with free face_4);
        // no binding, so no CAD face id is invented.
        assert_eq!(naming.regions[1].label, "load edge · face_3");
        assert_eq!(naming.regions[1].element_ids, vec![1, 2, 3]);
        let unavailable = naming.unavailable.join("\n");
        assert!(
            unavailable.contains("load edge · face_3: CAD-face association UNAVAILABLE"),
            "{unavailable}"
        );
        assert!(
            unavailable.contains("re-entrant/sharp-corner regions UNAVAILABLE"),
            "{unavailable}"
        );
        assert!(
            unavailable.contains("FixedSupport_01") && unavailable.contains("LoadFace_01"),
            "{unavailable}"
        );
        // The named regions make the away maximum computable and the
        // global peak on a junction element is labelled as such.
        let values = vec![(0, 900.0), (1, 100.0), (2, 300.0), (3, 200.0)];
        let summary =
            blackbird_structures::summarize_element_stress(&scene.mesh, &values, &naming.regions)
                .unwrap();
        assert_eq!(summary.global_max.element_id, 0);
        assert_eq!(
            summary.global_max.singular_region_labels,
            vec!["fixed support edge · face_1 (CAD face 7)".to_string()]
        );
        // Every element touches a junction node here, so no away
        // maximum exists — stated, not guessed.
        assert_eq!(summary.max_away_from_singular, None);
    }

    #[test]
    fn naming_without_node_sets_falls_back_to_labelled_adjacent_exclusion() {
        let mut scene = naming_scene();
        scene.mesh.node_sets.clear();
        let naming = singular_region_naming(&scene, &[], None);
        assert_eq!(naming.regions.len(), 2, "{naming:?}");
        assert!(
            naming.regions[0]
                .label
                .starts_with("fixed support-adjacent elements (junction edge not isolated:"),
            "{naming:?}"
        );
        assert!(
            naming.regions[0].label.contains("no node sets"),
            "{naming:?}"
        );
        // Elements touching fixed nodes 0,1,2.
        assert_eq!(naming.regions[0].element_ids, vec![0, 1, 3]);
        assert!(
            naming.regions[1]
                .label
                .starts_with("load-adjacent elements"),
            "{naming:?}"
        );
        assert_eq!(naming.regions[1].element_ids, vec![1, 2, 3]);
        let unavailable = naming.unavailable.join("\n");
        assert!(unavailable.contains("no provenance block"), "{unavailable}");
    }

    #[test]
    fn naming_single_loaded_node_is_a_point_load_and_empty_scene_names_nothing() {
        let mut scene = naming_scene();
        scene.point_loads.truncate(1);
        let naming = singular_region_naming(&scene, &[], None);
        assert!(
            naming
                .regions
                .iter()
                .any(|r| r.label == "point load · node 5" && r.element_ids == vec![1, 2, 3]),
            "{naming:?}"
        );

        let mut empty = naming_scene();
        empty.constraint_presets.clear();
        empty.point_loads.clear();
        let naming = singular_region_naming(&empty, &[], None);
        assert!(naming.regions.is_empty(), "{naming:?}");
        let unavailable = naming.unavailable.join("\n");
        assert!(
            unavailable.contains("support region UNAVAILABLE"),
            "{unavailable}"
        );
        assert!(
            unavailable.contains("load region UNAVAILABLE"),
            "{unavailable}"
        );
        let rows = singular_region_naming_rows(Some(&naming));
        assert!(
            rows[0].value.contains("no singular regions could be named"),
            "{rows:?}"
        );
        assert_eq!(rows[0].tone, RowTone::Warning);
        assert!(rows.len() > 1, "{rows:?}");
        assert!(rows[1..]
            .iter()
            .all(|r| r.label == "Region naming unavailable" && r.tone == RowTone::Warning));
    }

    #[test]
    fn naming_rows_none_is_unavailable_and_named_regions_are_listed() {
        let rows = singular_region_naming_rows(None);
        assert_eq!(rows.len(), 1);
        assert!(rows[0].value.contains("UNAVAILABLE"), "{rows:?}");

        let naming = singular_region_naming(&naming_scene(), &[], None);
        let rows = singular_region_naming_rows(Some(&naming));
        assert!(rows[0].value.contains("2 region(s) named"), "{rows:?}");
        assert!(
            rows[0].value.contains("fixed support edge · face_1"),
            "{rows:?}"
        );
        assert!(rows[0].value.contains("not proof"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Neutral);
    }

    #[test]
    fn naming_rows_inconsistent_recorded_naming_unavailable() {
        let region = |label: &str, element_ids: Vec<usize>| SingularRegion {
            label: label.into(),
            element_ids,
        };
        let valid = SingularRegionNaming {
            regions: vec![region("fixed support edge · face_1", vec![0, 1])],
            unavailable: vec!["re-entrant/sharp-corner regions UNAVAILABLE".into()],
        };
        let rows = singular_region_naming_rows(Some(&valid));
        assert!(rows[0].value.contains("1 region(s) named"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Neutral);
        assert_eq!(rows.len(), 2, "{rows:?}");

        // Blank/duplicate labels and empty/duplicate/unsorted ids
        // each make the region list UNAVAILABLE; the recorded
        // unavailable reason still renders.
        for regions in [
            vec![region("  ", vec![0, 1])],
            vec![
                region("fixed support edge · face_1", vec![0, 1]),
                region("fixed support edge · face_1", vec![2]),
            ],
            vec![region("fixed support edge · face_1", Vec::new())],
            vec![region("fixed support edge · face_1", vec![1, 1])],
            vec![region("fixed support edge · face_1", vec![2, 1])],
        ] {
            let naming = SingularRegionNaming {
                regions,
                unavailable: valid.unavailable.clone(),
            };
            let rows = singular_region_naming_rows(Some(&naming));
            assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");
            assert_eq!(rows[0].tone, RowTone::Warning, "{rows:?}");
            assert!(
                rows[1].value.contains("re-entrant/sharp-corner"),
                "{rows:?}"
            );
        }

        // No unavailable reasons recorded: the regions still render,
        // but an explicit UNAVAILABLE row replaces the implication
        // that every naming succeeded.
        let naming = SingularRegionNaming {
            regions: valid.regions.clone(),
            unavailable: Vec::new(),
        };
        let rows = singular_region_naming_rows(Some(&naming));
        assert!(rows[0].value.contains("1 region(s) named"), "{rows:?}");
        assert_eq!(rows.len(), 2, "{rows:?}");
        assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert_eq!(rows[1].tone, RowTone::Warning);

        // Blank and duplicated reasons render UNAVAILABLE, never a
        // blank row or the same reason twice as fact.
        for unavailable in [
            vec![" ".to_string()],
            vec![
                "re-entrant/sharp-corner regions UNAVAILABLE".to_string(),
                "re-entrant/sharp-corner regions UNAVAILABLE".to_string(),
            ],
        ] {
            let naming = SingularRegionNaming {
                regions: valid.regions.clone(),
                unavailable,
            };
            let rows = singular_region_naming_rows(Some(&naming));
            assert!(rows[0].value.contains("1 region(s) named"), "{rows:?}");
            assert!(
                rows[1..].iter().any(|r| r.value.starts_with("UNAVAILABLE")),
                "{rows:?}"
            );
            assert!(rows.iter().all(|r| !r.value.trim().is_empty()), "{rows:?}");
        }
    }

    fn mesh_provenance_fixture() -> blackbird_structures::mesh_provenance::MeshProvenance {
        use blackbird_structures::mesh_provenance::{
            BoundaryElementProvenance, MeshProvenance, NamedSetProvenance, PhysicalGroupProvenance,
        };
        use blackbird_structures::ElementKind;
        let boundary = |element_id: usize, group: &str, cad_face: CadFaceAssociation| {
            BoundaryElementProvenance {
                element_id,
                kind: ElementKind::Tri3,
                physical_group: Some(group.to_string()),
                cad_face,
            }
        };
        MeshProvenance {
            schema: MESH_PROVENANCE_SCHEMA.to_string(),
            source_part_id: Some("bracket".to_string()),
            geometry_revision: None,
            geometry_hash: Some("g".repeat(64)),
            mesh_revision: None,
            mesh_hash: "m".repeat(64),
            node_count: 8,
            element_count: 10,
            element_counts_by_kind: [("tet4".to_string(), 6), ("tri3".to_string(), 4)]
                .into_iter()
                .collect(),
            physical_groups: vec![
                PhysicalGroupProvenance {
                    name: "fixed".to_string(),
                    element_count: 2,
                    boundary_element_count: 2,
                    cad_face: CadFaceAssociation::Known { kernel_face_id: 7 },
                },
                PhysicalGroupProvenance {
                    name: "load".to_string(),
                    element_count: 2,
                    boundary_element_count: 2,
                    cad_face: CadFaceAssociation::Unavailable,
                },
            ],
            untagged_element_count: 6,
            node_sets: vec![NamedSetProvenance {
                name: "fixed_nodes".to_string(),
                count: 3,
            }],
            element_sets: Vec::new(),
            boundary_elements: vec![
                boundary(1, "fixed", CadFaceAssociation::Known { kernel_face_id: 7 }),
                boundary(2, "fixed", CadFaceAssociation::Known { kernel_face_id: 7 }),
                boundary(3, "load", CadFaceAssociation::Unavailable),
                boundary(4, "load", CadFaceAssociation::Unavailable),
            ],
        }
    }

    #[test]
    fn mesh_provenance_none_is_unavailable_not_assumed() {
        let rows = mesh_provenance_rows(None);
        assert_eq!(rows.len(), 1, "{rows:?}");
        assert_eq!(rows[0].label, "Mesh provenance");
        assert!(rows[0].value.contains("UNAVAILABLE"), "{rows:?}");
        assert!(rows[0].value.contains("not assumed"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Warning);
    }

    #[test]
    fn mesh_provenance_rows_name_known_and_unavailable_cad_faces() {
        let rows = mesh_provenance_rows(Some(&mesh_provenance_fixture()));
        let text: Vec<String> = rows
            .iter()
            .map(|r| format!("{}={}", r.label, r.value))
            .collect();
        let joined = text.join("\n");
        for needle in [
            "Schema=blackbird.mesh_provenance.v1",
            "Source part=bracket",
            "Geometry revision=UNAVAILABLE — not recorded; not invented",
            "Geometry hash=gggggggggggggggg… (truncated for display)",
            "Mesh revision=UNAVAILABLE — not recorded; not invented",
            "Mesh hash=mmmmmmmmmmmmmmmm… (truncated for display)",
            "Mesh=8 nodes, 10 elements",
            "Elements by kind=tet4: 6, tri3: 4",
            "Physical groups=2 recorded",
            "Physical group · fixed=2 elements, 2 boundary elements, \
             CAD face Known, kernel face id 7",
            "Physical group · load=2 elements, 2 boundary elements, \
             CAD-face association UNAVAILABLE",
            "Untagged elements=6 of 10 elements carry no physical tag",
            "Node sets=fixed_nodes: 3",
            "Element sets=none recorded",
            "Boundary elements=4 boundary elements: 2 trace to a Known CAD \
             face, 2 with CAD-face association UNAVAILABLE",
        ] {
            assert!(joined.contains(needle), "missing {needle} in:\n{joined}");
        }
        // Boundary elements are summarised, never listed one by one, and
        // the unavailable group is never relabelled with the known face.
        assert!(!joined.contains("element 1"), "{joined}");
        let load = rows
            .iter()
            .find(|r| r.label == "Physical group · load")
            .unwrap();
        assert!(!load.value.contains("kernel face id"), "{load:?}");
        assert_eq!(load.tone, RowTone::Warning);
        let untagged = rows
            .iter()
            .find(|r| r.label == "Untagged elements")
            .unwrap();
        assert_eq!(untagged.tone, RowTone::Warning);
        let boundary = rows
            .iter()
            .find(|r| r.label == "Boundary elements")
            .unwrap();
        assert_eq!(boundary.tone, RowTone::Warning);
    }

    #[test]
    fn mesh_provenance_missing_identity_and_empty_collections_are_explicit() {
        // Producer-consistent empty collections: no physical
        // groups (every element untagged) and no boundary
        // elements (no Tri3/Quad4 kinds). An empty kind map
        // beside 10 elements would be an inconsistent record,
        // covered by the guard tests below.
        let mut p = mesh_provenance_fixture();
        p.source_part_id = None;
        p.geometry_hash = None;
        p.element_counts_by_kind = [("tet4".to_string(), 10)].into_iter().collect();
        p.physical_groups.clear();
        p.untagged_element_count = 10;
        p.node_sets.clear();
        p.boundary_elements.clear();
        let rows = mesh_provenance_rows(Some(&p));
        let joined = rows
            .iter()
            .map(|r| format!("{}={}", r.label, r.value))
            .collect::<Vec<_>>()
            .join("\n");
        for needle in [
            "Source part=UNAVAILABLE — not recorded; not invented",
            "Geometry hash=UNAVAILABLE — not recorded; not invented",
            "Elements by kind=tet4: 10",
            "Physical groups=none recorded — no element traces to a \
             physical group or CAD face",
            "Untagged elements=10 of 10 elements carry no physical tag",
            "Node sets=none recorded",
            "Boundary elements=0 boundary elements recorded; none trace \
             to a CAD face",
        ] {
            assert!(joined.contains(needle), "missing {needle} in:\n{joined}");
        }
        let untagged = rows
            .iter()
            .find(|r| r.label == "Untagged elements")
            .unwrap();
        assert_eq!(untagged.tone, RowTone::Warning);
    }

    fn mesh_provenance_row(rows: &[DisplayRow], label: &str) -> DisplayRow {
        rows.iter()
            .find(|r| r.label == label)
            .unwrap_or_else(|| panic!("no {label} row in {rows:?}"))
            .clone()
    }

    #[test]
    fn mesh_provenance_blank_identity_and_empty_mesh_render_unavailable() {
        // Valid record renders exactly as before the guards.
        let rows = mesh_provenance_rows(Some(&mesh_provenance_fixture()));
        assert_eq!(
            mesh_provenance_row(&rows, "Mesh").value,
            "8 nodes, 10 elements"
        );
        assert_eq!(mesh_provenance_row(&rows, "Mesh").tone, RowTone::Neutral);

        // Supplied-but-blank identity fields: the producer refuses
        // them, so each renders UNAVAILABLE with a warning while
        // unaffected rows still render.
        for label in [
            "Source part",
            "Geometry revision",
            "Geometry hash",
            "Mesh revision",
            "Mesh hash",
        ] {
            let mut p = mesh_provenance_fixture();
            match label {
                "Source part" => p.source_part_id = Some("  ".to_string()),
                "Geometry revision" => p.geometry_revision = Some(String::new()),
                "Geometry hash" => p.geometry_hash = Some("\t".to_string()),
                "Mesh revision" => p.mesh_revision = Some(" ".to_string()),
                _ => p.mesh_hash = "   ".to_string(),
            }
            let rows = mesh_provenance_rows(Some(&p));
            let row = mesh_provenance_row(&rows, label);
            assert_eq!(row.tone, RowTone::Warning, "{label}: {rows:?}");
            assert!(row.value.starts_with("UNAVAILABLE"), "{label}: {rows:?}");
            assert_eq!(mesh_provenance_row(&rows, "Mesh").tone, RowTone::Neutral);
        }

        // Zero node/element counts: provenance for an empty mesh
        // is refused by the producer, so the counts never render
        // as fact.
        for zero_nodes in [true, false] {
            let mut p = mesh_provenance_fixture();
            if zero_nodes {
                p.node_count = 0;
            } else {
                p.element_count = 0;
            }
            let rows = mesh_provenance_rows(Some(&p));
            let mesh = mesh_provenance_row(&rows, "Mesh");
            assert_eq!(mesh.tone, RowTone::Warning, "{rows:?}");
            assert!(mesh.value.starts_with("UNAVAILABLE"), "{rows:?}");
            assert!(!mesh.value.contains("0 nodes"), "{rows:?}");
            assert_eq!(
                mesh_provenance_row(&rows, "Source part").value,
                "bracket",
                "{rows:?}"
            );
        }
    }

    #[test]
    fn mesh_provenance_inconsistent_kind_counts_render_unavailable() {
        let assert_unavailable = |p: &blackbird_structures::mesh_provenance::MeshProvenance,
                                  why: &str| {
            let rows = mesh_provenance_rows(Some(p));
            let kinds = mesh_provenance_row(&rows, "Elements by kind");
            assert_eq!(kinds.tone, RowTone::Warning, "{why}: {rows:?}");
            assert!(kinds.value.starts_with("UNAVAILABLE"), "{why}: {rows:?}");
            // The boundary count cannot be reconciled against
            // inconsistent kind counts, so it is UNAVAILABLE too.
            let boundary = mesh_provenance_row(&rows, "Boundary elements");
            assert_eq!(boundary.tone, RowTone::Warning, "{why}: {rows:?}");
            assert!(boundary.value.starts_with("UNAVAILABLE"), "{why}: {rows:?}");
            assert_eq!(
                mesh_provenance_row(&rows, "Mesh").tone,
                RowTone::Neutral,
                "{why}: {rows:?}"
            );
        };

        let mut p = mesh_provenance_fixture();
        p.element_counts_by_kind.clear();
        assert_unavailable(&p, "empty kind map beside 10 elements");

        let mut p = mesh_provenance_fixture();
        p.element_counts_by_kind = [("tet4".to_string(), 0), ("tri3".to_string(), 10)]
            .into_iter()
            .collect();
        assert_unavailable(&p, "zero kind count");

        let mut p = mesh_provenance_fixture();
        p.element_counts_by_kind = [("pyramid5".to_string(), 6), ("tri3".to_string(), 4)]
            .into_iter()
            .collect();
        assert_unavailable(&p, "unknown kind name");

        let mut p = mesh_provenance_fixture();
        p.element_counts_by_kind = [("".to_string(), 6), ("tri3".to_string(), 4)]
            .into_iter()
            .collect();
        assert_unavailable(&p, "blank kind name");

        let mut p = mesh_provenance_fixture();
        p.element_counts_by_kind = [("tet4".to_string(), 5), ("tri3".to_string(), 4)]
            .into_iter()
            .collect();
        assert_unavailable(&p, "kind counts do not sum to element total");

        // Hand-edited huge counts saturate instead of overflowing.
        let mut p = mesh_provenance_fixture();
        p.element_counts_by_kind = [
            ("tet4".to_string(), usize::MAX),
            ("tri3".to_string(), usize::MAX),
        ]
        .into_iter()
        .collect();
        assert_unavailable(&p, "huge kind counts");
    }

    #[test]
    fn mesh_provenance_inconsistent_physical_groups_render_unavailable() {
        let assert_groups_unavailable =
            |p: &blackbird_structures::mesh_provenance::MeshProvenance, why: &str| {
                let rows = mesh_provenance_rows(Some(p));
                let summary = mesh_provenance_row(&rows, "Physical groups");
                assert_eq!(summary.tone, RowTone::Warning, "{why}: {rows:?}");
                assert!(summary.value.starts_with("UNAVAILABLE"), "{why}: {rows:?}");
                // Per-group counts never render as fact: no
                // per-group rows, one UNAVAILABLE details row.
                assert!(
                    !rows.iter().any(|r| r.label.starts_with("Physical group ·")),
                    "{why}: {rows:?}"
                );
                let details = mesh_provenance_row(&rows, "Physical group details");
                assert_eq!(details.tone, RowTone::Warning, "{why}: {rows:?}");
                assert!(details.value.starts_with("UNAVAILABLE"), "{why}: {rows:?}");
                rows
            };

        // Duplicate group names (counts still reconcile, so the
        // untagged share still renders).
        let mut p = mesh_provenance_fixture();
        p.physical_groups[1].name = "fixed".to_string();
        for boundary in &mut p.boundary_elements {
            if boundary.physical_group.as_deref() == Some("load") {
                boundary.physical_group = Some("fixed".to_string());
            }
        }
        let rows = assert_groups_unavailable(&p, "duplicate group names");
        assert!(
            mesh_provenance_row(&rows, "Untagged elements")
                .value
                .starts_with("6 of 10"),
            "{rows:?}"
        );

        // A group with no elements (untagged adjusted so the
        // counts still reconcile).
        let mut p = mesh_provenance_fixture();
        p.physical_groups[1].element_count = 0;
        p.physical_groups[1].boundary_element_count = 0;
        p.untagged_element_count = 8;
        assert_groups_unavailable(&p, "group with no elements");

        // More boundary than total elements in a group.
        let mut p = mesh_provenance_fixture();
        p.physical_groups[0].boundary_element_count = 3;
        assert_groups_unavailable(&p, "boundary count above element count");

        // Group counts plus untagged do not sum to the element
        // total: the untagged share is impossible and renders
        // UNAVAILABLE too, never "X of Y" as fact.
        let mut p = mesh_provenance_fixture();
        p.untagged_element_count = 5;
        let rows = assert_groups_unavailable(&p, "group/untagged sum mismatch");
        let untagged = mesh_provenance_row(&rows, "Untagged elements");
        assert_eq!(untagged.tone, RowTone::Warning, "{rows:?}");
        assert!(untagged.value.starts_with("UNAVAILABLE"), "{rows:?}");

        let mut p = mesh_provenance_fixture();
        p.untagged_element_count = 11;
        let rows = assert_groups_unavailable(&p, "untagged above element total");
        let untagged = mesh_provenance_row(&rows, "Untagged elements");
        assert!(untagged.value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(!untagged.value.contains("11 of 10"), "{rows:?}");

        // Hand-edited huge group counts saturate, never overflow.
        let mut p = mesh_provenance_fixture();
        p.physical_groups[0].element_count = usize::MAX;
        assert_groups_unavailable(&p, "huge group count");

        // A blank group name alone is producer-possible (an
        // element tagged `Some("")`) and still renders.
        let mut p = mesh_provenance_fixture();
        p.physical_groups[0].name = String::new();
        for boundary in &mut p.boundary_elements {
            if boundary.physical_group.as_deref() == Some("fixed") {
                boundary.physical_group = Some(String::new());
            }
        }
        let rows = mesh_provenance_rows(Some(&p));
        assert_eq!(
            mesh_provenance_row(&rows, "Physical groups").value,
            "2 recorded",
            "{rows:?}"
        );
        assert!(
            rows.iter().any(|r| r.label == "Physical group · "),
            "{rows:?}"
        );
    }

    #[test]
    fn mesh_provenance_duplicate_set_names_render_unavailable() {
        use blackbird_structures::mesh_provenance::NamedSetProvenance;

        let mut p = mesh_provenance_fixture();
        p.node_sets.push(NamedSetProvenance {
            name: "fixed_nodes".to_string(),
            count: 1,
        });
        let rows = mesh_provenance_rows(Some(&p));
        let node_sets = mesh_provenance_row(&rows, "Node sets");
        assert_eq!(node_sets.tone, RowTone::Warning, "{rows:?}");
        assert!(node_sets.value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert_eq!(
            mesh_provenance_row(&rows, "Element sets").value,
            "none recorded",
            "{rows:?}"
        );

        let mut p = mesh_provenance_fixture();
        p.element_sets = vec![
            NamedSetProvenance {
                name: "skin".to_string(),
                count: 2,
            },
            NamedSetProvenance {
                name: "skin".to_string(),
                count: 3,
            },
        ];
        let rows = mesh_provenance_rows(Some(&p));
        let element_sets = mesh_provenance_row(&rows, "Element sets");
        assert_eq!(element_sets.tone, RowTone::Warning, "{rows:?}");
        assert!(element_sets.value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert_eq!(
            mesh_provenance_row(&rows, "Node sets").value,
            "fixed_nodes: 3",
            "{rows:?}"
        );

        // Blank set names and counts above the node/element
        // totals are not producer-guaranteed away, so they still
        // render as recorded.
        let mut p = mesh_provenance_fixture();
        p.node_sets = vec![NamedSetProvenance {
            name: String::new(),
            count: 999,
        }];
        p.element_sets = vec![NamedSetProvenance {
            name: "skin".to_string(),
            count: 999,
        }];
        let rows = mesh_provenance_rows(Some(&p));
        assert_eq!(
            mesh_provenance_row(&rows, "Node sets").value,
            ": 999",
            "{rows:?}"
        );
        assert_eq!(
            mesh_provenance_row(&rows, "Node sets").tone,
            RowTone::Neutral,
            "{rows:?}"
        );
        assert_eq!(
            mesh_provenance_row(&rows, "Element sets").value,
            "skin: 999",
            "{rows:?}"
        );
    }

    #[test]
    fn mesh_provenance_inconsistent_boundary_elements_render_unavailable() {
        let assert_boundary_unavailable =
            |p: &blackbird_structures::mesh_provenance::MeshProvenance, why: &str| {
                let rows = mesh_provenance_rows(Some(p));
                let boundary = mesh_provenance_row(&rows, "Boundary elements");
                assert_eq!(boundary.tone, RowTone::Warning, "{why}: {rows:?}");
                assert!(boundary.value.starts_with("UNAVAILABLE"), "{why}: {rows:?}");
                rows
            };

        // Duplicate boundary element ids.
        let mut p = mesh_provenance_fixture();
        p.boundary_elements[1].element_id = 1;
        assert_boundary_unavailable(&p, "duplicate boundary element ids");

        // A boundary element that is not Tri3/Quad4.
        let mut p = mesh_provenance_fixture();
        p.boundary_elements[0].kind = blackbird_structures::ElementKind::Tet4;
        assert_boundary_unavailable(&p, "non-boundary kind recorded as boundary");

        // Boundary count not matching the tri3+quad4 kind counts
        // (group boundary count adjusted so only this check
        // fires; the kind row itself still renders).
        let mut p = mesh_provenance_fixture();
        p.boundary_elements.pop();
        p.physical_groups[1].boundary_element_count = 1;
        let rows = assert_boundary_unavailable(&p, "boundary count vs kind counts");
        assert_eq!(
            mesh_provenance_row(&rows, "Elements by kind").value,
            "tet4: 6, tri3: 4",
            "{rows:?}"
        );

        // Per-group boundary counts exceeding the boundary total
        // (group/untagged counts adjusted so the groups
        // themselves still reconcile).
        let mut p = mesh_provenance_fixture();
        p.physical_groups[0].element_count = 3;
        p.physical_groups[0].boundary_element_count = 3;
        p.untagged_element_count = 5;
        let rows = assert_boundary_unavailable(&p, "group boundary sum above total");
        assert_eq!(
            mesh_provenance_row(&rows, "Physical groups").value,
            "2 recorded",
            "{rows:?}"
        );

        // A boundary element naming a physical group that is
        // not recorded.
        let mut p = mesh_provenance_fixture();
        p.boundary_elements[0].physical_group = Some("ghost".to_string());
        assert_boundary_unavailable(&p, "boundary element in unrecorded group");
    }

    fn peak_level(
        label: &str,
        peak_pa: f64,
        peak_element_id: Option<usize>,
        peak_centroid_m: Option<[f64; 3]>,
    ) -> MeshStudyLevelResult {
        MeshStudyLevelResult {
            label: label.into(),
            mesh_size_m: 0.004,
            node_count: 100,
            element_count: 500,
            max_displacement_m: 1.0e-3,
            max_von_mises_pa: peak_pa,
            force_residual_n: 0.0,
            moment_residual_nm: 0.0,
            run_id: None,
            results_hash: None,
            results_path: None,
            characteristic_size_m: None,
            quality: None,
            mesh_provenance: None,
            peak_stress_element_id: peak_element_id,
            peak_stress_centroid_m: peak_centroid_m,
            p95_von_mises_pa: None,
        }
    }

    fn peak_assessment(
        classification: PeakStressGrowth,
        relative_changes_percent: Vec<f64>,
    ) -> PeakStressGrowthAssessment {
        PeakStressGrowthAssessment {
            classification,
            levels: 3,
            relative_changes_percent,
            reason: "recorded reason".into(),
            note: "recorded note: 'settling' is not a convergence claim".into(),
        }
    }

    #[test]
    fn peak_stress_growth_none_is_single_unavailable_row() {
        // Even with levels present, no recorded assessment is one
        // UNAVAILABLE row; nothing is assumed about the peak.
        let levels = vec![peak_level(
            "fine",
            165.0e6,
            Some(42),
            Some([0.01, 0.0, 0.0]),
        )];
        let rows = peak_stress_growth_rows(None, &levels);
        assert_eq!(rows.len(), 1, "{rows:?}");
        assert_eq!(rows[0].label, "Peak-stress growth");
        assert!(rows[0].value.contains("UNAVAILABLE"), "{rows:?}");
        assert!(rows[0].value.contains("not assumed"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Warning);
    }

    #[test]
    fn peak_stress_growth_growing_warns_singularity_and_not_converged() {
        let growth = peak_assessment(
            PeakStressGrowth::GrowingWithoutBoundSuspected,
            vec![30.0, 26.923_076_9],
        );
        let rows = peak_stress_growth_rows(Some(&growth), &[]);
        assert_eq!(rows[0].label, "Peak-stress growth");
        assert_eq!(rows[0].tone, RowTone::Warning);
        for needle in [
            "GROWING WITHOUT BOUND SUSPECTED",
            "singularity suspected",
            "must not be reported as converged",
            "forces the study overall status to NotConverged",
        ] {
            assert!(
                rows[0].value.contains(needle),
                "missing {needle} in {rows:?}"
            );
        }
        let joined = rows
            .iter()
            .map(|r| format!("{}={}", r.label, r.value))
            .collect::<Vec<_>>()
            .join("\n");
        for needle in [
            "Levels assessed=3 refinement level(s)",
            "Peak change per refinement=+30.00%, +26.92%",
            "Reason=recorded reason",
            "Note=recorded note",
        ] {
            assert!(joined.contains(needle), "missing {needle} in:\n{joined}");
        }
    }

    #[test]
    fn peak_stress_growth_settling_is_not_a_convergence_claim() {
        let growth = peak_assessment(PeakStressGrowth::Settling, vec![10.0, 4.545_454_5]);
        let rows = peak_stress_growth_rows(Some(&growth), &[]);
        assert!(rows[0].value.starts_with("SETTLING"), "{rows:?}");
        assert!(
            rows[0].value.contains("NOT a convergence claim"),
            "{rows:?}"
        );
        assert!(
            rows[0]
                .value
                .contains("must still not be reported as converged"),
            "{rows:?}"
        );
        // Settling is never rendered as a passing/green verdict.
        assert_eq!(rows[0].tone, RowTone::Neutral);
        assert!(rows[2].value.contains("+10.00%, +4.55%"), "{rows:?}");
    }

    #[test]
    fn peak_stress_growth_insufficient_data_is_plain_and_not_settled() {
        // Non-monotonic sequence: insufficient data, changes shown.
        let growth = peak_assessment(
            PeakStressGrowth::InsufficientData,
            vec![30.0, -15.384_615_384_615_385],
        );
        let rows = peak_stress_growth_rows(Some(&growth), &[]);
        assert!(rows[0].value.starts_with("INSUFFICIENT DATA"), "{rows:?}");
        assert!(
            rows[0]
                .value
                .contains("not evidence the peak stress has settled"),
            "{rows:?}"
        );
        assert_eq!(rows[0].tone, RowTone::Neutral);
        assert_eq!(rows[2].value, "+30.00%, -15.38%", "{rows:?}");

        // Fewer than two levels: no refinement step recorded.
        let mut growth = peak_assessment(PeakStressGrowth::InsufficientData, Vec::new());
        growth.levels = 1;
        let rows = peak_stress_growth_rows(Some(&growth), &[]);
        assert!(rows[0].value.starts_with("INSUFFICIENT DATA"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Neutral);
        assert!(rows[2].value.contains("unavailable"), "{rows:?}");
        assert_eq!(rows[2].tone, RowTone::Neutral);
    }

    #[test]
    fn peak_stress_growth_per_level_peak_and_legacy_unavailable() {
        let growth = peak_assessment(
            PeakStressGrowth::GrowingWithoutBoundSuspected,
            vec![
                (130.0e6 - 100.0e6) / 100.0e6 * 100.0,
                (165.0e6 - 130.0e6) / 130.0e6 * 100.0,
            ],
        );
        let mut levels = vec![
            peak_level("coarse", 100.0e6, Some(7), Some([0.01, 0.002, -0.001])),
            peak_level("medium", 130.0e6, Some(9), None),
            peak_level("fine", 165.0e6, None, None),
        ];
        for (level, count) in levels.iter_mut().zip([500, 4_000, 32_000]) {
            level.element_count = count;
        }
        let rows = peak_stress_growth_rows(Some(&growth), &levels);
        let peaks: Vec<&DisplayRow> = rows
            .iter()
            .filter(|r| r.label.starts_with("Peak · "))
            .collect();
        assert_eq!(peaks.len(), 3, "{rows:?}");
        assert_eq!(peaks[0].label, "Peak · coarse");
        assert_eq!(
            peaks[0].value,
            "100.000 MPa (1.000e8 Pa), on element 7, centroid \
             [10.0000, 2.0000, -1.0000] mm ([0.010000, 0.002000, -0.001000] m)"
        );
        assert_eq!(peaks[0].tone, RowTone::Neutral);
        // Recorded id without a centroid: id shown, centroid UNAVAILABLE.
        assert!(peaks[1].value.contains("130.000 MPa"), "{peaks:?}");
        assert!(peaks[1].value.contains("on element 9"), "{peaks:?}");
        assert!(peaks[1].value.contains("centroid UNAVAILABLE"), "{peaks:?}");
        assert_eq!(peaks[1].tone, RowTone::Warning);
        // Legacy level with neither recorded: UNAVAILABLE, never guessed.
        assert!(peaks[2].value.contains("165.000 MPa"), "{peaks:?}");
        assert!(
            peaks[2].value.contains("peak element/centroid UNAVAILABLE"),
            "{peaks:?}"
        );
        assert!(peaks[2].value.contains("not guessed"), "{peaks:?}");
        assert_eq!(peaks[2].tone, RowTone::Warning);
    }

    #[test]
    fn peak_stress_growth_inconsistent_recorded_assessment_unavailable() {
        // Growing/settling below three levels.
        for classification in [
            PeakStressGrowth::GrowingWithoutBoundSuspected,
            PeakStressGrowth::Settling,
        ] {
            let mut growth = peak_assessment(classification, vec![30.0]);
            growth.levels = 2;
            let rows = peak_stress_growth_rows(Some(&growth), &[]);
            assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");
            assert_eq!(rows[0].tone, RowTone::Warning, "{rows:?}");
            // The recorded change itself still renders.
            assert_eq!(rows[2].value, "+30.00%", "{rows:?}");
        }

        // Change count not matching the assessed levels, and
        // impossible change values: verdict and changes both
        // UNAVAILABLE, never NaN/inf as a figure.
        for changes in [
            Vec::new(),
            vec![30.0],
            vec![f64::NAN, 10.0],
            vec![30.0, -150.0],
        ] {
            let growth = peak_assessment(PeakStressGrowth::InsufficientData, changes);
            let rows = peak_stress_growth_rows(Some(&growth), &[]);
            assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");
            assert_eq!(rows[0].tone, RowTone::Warning, "{rows:?}");
            assert!(rows[2].value.starts_with("UNAVAILABLE"), "{rows:?}");
            assert_eq!(rows[2].tone, RowTone::Warning, "{rows:?}");
            assert!(
                rows.iter()
                    .all(|r| !r.value.contains("NaN") && !r.value.contains("inf%")),
                "{rows:?}"
            );
        }

        // A positive-infinity change is the producer's own overflow
        // on an extreme peak ratio: the figure is UNAVAILABLE but
        // the growing verdict is not thereby falsified.
        let growth = peak_assessment(
            PeakStressGrowth::GrowingWithoutBoundSuspected,
            vec![30.0, f64::INFINITY],
        );
        let rows = peak_stress_growth_rows(Some(&growth), &[]);
        assert!(
            rows[0].value.starts_with("GROWING WITHOUT BOUND SUSPECTED"),
            "{rows:?}"
        );
        assert!(rows[2].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(!rows[2].value.contains("inf"), "{rows:?}");

        // Labels the recorded changes cannot produce: growing with
        // decaying/immaterial increments, settling with
        // non-decaying growth or a mixed-sign sequence.
        for (classification, changes) in [
            (
                PeakStressGrowth::GrowingWithoutBoundSuspected,
                vec![30.0, 4.5],
            ),
            (
                PeakStressGrowth::GrowingWithoutBoundSuspected,
                vec![30.0, 0.5],
            ),
            (PeakStressGrowth::Settling, vec![30.0, 26.92]),
            (PeakStressGrowth::Settling, vec![30.0, -5.0]),
            (PeakStressGrowth::Settling, vec![-5.0, 30.0]),
        ] {
            let growth = peak_assessment(classification, changes);
            let rows = peak_stress_growth_rows(Some(&growth), &[]);
            assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");
            assert_eq!(rows[0].tone, RowTone::Warning, "{rows:?}");
            // The recorded changes themselves still render.
            assert_eq!(rows[2].tone, RowTone::Neutral, "{rows:?}");
        }

        // Insufficient data beside growing-looking changes stays
        // valid without the full sequence: non-refining element
        // counts, invisible in the changes, also produce it.
        let growth = peak_assessment(PeakStressGrowth::InsufficientData, vec![30.0, 26.92]);
        let rows = peak_stress_growth_rows(Some(&growth), &[]);
        assert!(rows[0].value.starts_with("INSUFFICIENT DATA"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Neutral, "{rows:?}");

        // Blank reason/note render UNAVAILABLE, verdict unaffected.
        let mut growth = peak_assessment(PeakStressGrowth::Settling, vec![10.0, 4.545_454_5]);
        growth.reason = " ".into();
        growth.note = String::new();
        let rows = peak_stress_growth_rows(Some(&growth), &[]);
        assert!(rows[0].value.starts_with("SETTLING"), "{rows:?}");
        assert!(rows[3].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(rows[4].value.starts_with("UNAVAILABLE"), "{rows:?}");
    }

    #[test]
    fn peak_stress_growth_full_sequence_cross_checked_against_levels() {
        let refining_levels = |peaks: [f64; 3]| {
            let mut levels = vec![
                peak_level("coarse", peaks[0], Some(7), Some([0.01, 0.0, 0.0])),
                peak_level("medium", peaks[1], Some(9), Some([0.01, 0.0, 0.0])),
                peak_level("fine", peaks[2], Some(11), Some([0.01, 0.0, 0.0])),
            ];
            for (level, count) in levels.iter_mut().zip([500, 4_000, 32_000]) {
                level.element_count = count;
            }
            levels
        };
        let exact_changes = |peaks: [f64; 3]| {
            vec![
                (peaks[1] - peaks[0]) / peaks[0] * 100.0,
                (peaks[2] - peaks[1]) / peaks[1] * 100.0,
            ]
        };

        // Valid full sequence renders exactly as before.
        let peaks = [100.0e6, 130.0e6, 165.0e6];
        let growth = peak_assessment(
            PeakStressGrowth::GrowingWithoutBoundSuspected,
            exact_changes(peaks),
        );
        let rows = peak_stress_growth_rows(Some(&growth), &refining_levels(peaks));
        assert!(
            rows[0].value.starts_with("GROWING WITHOUT BOUND SUSPECTED"),
            "{rows:?}"
        );
        assert_eq!(rows[2].value, "+30.00%, +26.92%", "{rows:?}");

        // Classification the level peaks/counts cannot produce:
        // settling recorded over a growing sequence, and growing
        // recorded over non-refining element counts.
        let growth = peak_assessment(PeakStressGrowth::Settling, exact_changes(peaks));
        let rows = peak_stress_growth_rows(Some(&growth), &refining_levels(peaks));
        assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");
        let mut flat_levels = refining_levels(peaks);
        for level in &mut flat_levels {
            level.element_count = 500;
        }
        let growth = peak_assessment(
            PeakStressGrowth::GrowingWithoutBoundSuspected,
            exact_changes(peaks),
        );
        let rows = peak_stress_growth_rows(Some(&growth), &flat_levels);
        assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");

        // Recorded changes that do not match the level peaks: the
        // changes row is UNAVAILABLE, the verdict (supported by the
        // peaks themselves) still renders.
        let growth = peak_assessment(
            PeakStressGrowth::GrowingWithoutBoundSuspected,
            vec![30.0, 10.0],
        );
        let rows = peak_stress_growth_rows(Some(&growth), &refining_levels(peaks));
        assert!(
            rows[0].value.starts_with("GROWING WITHOUT BOUND SUSPECTED"),
            "{rows:?}"
        );
        assert!(rows[2].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert_eq!(rows[2].tone, RowTone::Warning, "{rows:?}");

        // An assessed level the producer would have refused (zero
        // element count, blank label) falsifies the verdict.
        for mutate in [
            (|levels: &mut Vec<MeshStudyLevelResult>| levels[1].element_count = 0)
                as fn(&mut Vec<MeshStudyLevelResult>),
            |levels: &mut Vec<MeshStudyLevelResult>| levels[1].label = " ".into(),
        ] {
            let mut levels = refining_levels(peaks);
            mutate(&mut levels);
            let growth = peak_assessment(
                PeakStressGrowth::GrowingWithoutBoundSuspected,
                exact_changes(peaks),
            );
            let rows = peak_stress_growth_rows(Some(&growth), &levels);
            assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");
        }
    }

    #[test]
    fn peak_stress_growth_per_level_inconsistent_peak_and_centroid() {
        let growth = peak_assessment(PeakStressGrowth::InsufficientData, vec![30.0, 26.92]);
        // Non-positive and non-finite peaks: no figure as fact,
        // warning tone even with a recorded location, never NaN.
        for peak in [0.0, -5.0e6, f64::NAN, f64::INFINITY] {
            let levels = vec![peak_level("fine", peak, Some(42), Some([0.01, 0.0, 0.0]))];
            let rows = peak_stress_growth_rows(Some(&growth), &levels);
            let peak_row = rows.last().unwrap();
            assert!(
                peak_row.value.contains("UNAVAILABLE") || peak_row.value.contains("unavailable"),
                "{peak_row:?}"
            );
            assert_eq!(peak_row.tone, RowTone::Warning, "{peak_row:?}");
            assert!(
                !peak_row.value.contains("NaN") && !peak_row.value.contains("inf"),
                "{peak_row:?}"
            );
            // The recorded location still renders.
            assert!(peak_row.value.contains("on element 42"), "{peak_row:?}");
        }

        // A recorded non-finite centroid is not "not recorded": it
        // renders UNAVAILABLE as recorded, with the peak figure
        // still shown.
        let levels = vec![peak_level(
            "fine",
            165.0e6,
            Some(42),
            Some([f64::NAN, 0.0, 0.0]),
        )];
        let rows = peak_stress_growth_rows(Some(&growth), &levels);
        let peak_row = rows.last().unwrap();
        assert!(peak_row.value.contains("165.000 MPa"), "{peak_row:?}");
        assert!(
            peak_row.value.contains("centroid UNAVAILABLE — recorded"),
            "{peak_row:?}"
        );
        assert!(!peak_row.value.contains("not recorded"), "{peak_row:?}");
        assert!(!peak_row.value.contains("NaN"), "{peak_row:?}");
        assert_eq!(peak_row.tone, RowTone::Warning, "{peak_row:?}");

        // Blank level label: named as blank, warning tone, peak
        // figure still shown.
        let levels = vec![peak_level(" ", 165.0e6, Some(42), Some([0.01, 0.0, 0.0]))];
        let rows = peak_stress_growth_rows(Some(&growth), &levels);
        let peak_row = rows.last().unwrap();
        assert_eq!(peak_row.label, "Peak · (blank level label recorded)");
        assert!(peak_row.value.contains("165.000 MPa"), "{peak_row:?}");
        assert_eq!(peak_row.tone, RowTone::Warning, "{peak_row:?}");
    }

    fn convergence_report(
        criterion_percent: f64,
        displacement_status: ConvergenceStatus,
        stress_status: ConvergenceStatus,
    ) -> ConvergenceReport {
        ConvergenceReport {
            criterion_percent,
            levels: 3,
            finest_label: "fine".into(),
            displacement_change_percent: 0.42,
            stress_change_percent: 8.55,
            observed_order_displacement: Some(1.87),
            observed_order_stress: None,
            displacement_status,
            stress_status,
            // Coupled single-criterion verdict: must never be rendered.
            status: ConvergenceStatus::NotConverged,
            note: "recorded convergence note".into(),
        }
    }

    fn mesh_study_report(overall_status: ConvergenceStatus) -> MeshStudyReport {
        MeshStudyReport {
            schema_version: "test".into(),
            // The producer copies each criterion from the config
            // tolerance, so the displacement tolerance here is the
            // 1% the displacement report below is assessed at (the
            // stress tolerance keeps the default 5%).
            config: blackbird_structures::MeshStudyConfig {
                displacement_tol_percent: 1.0,
                ..Default::default()
            },
            geometry_hash: "geom".into(),
            bc_hash: "bc".into(),
            material: "steel".into(),
            levels: Vec::new(),
            // Displacement judged at 1%: converged. Its coupled status
            // is NotConverged only because stress exceeds 1%.
            displacement_convergence: convergence_report(
                1.0,
                ConvergenceStatus::Converged,
                ConvergenceStatus::NotConverged,
            ),
            // Stress judged at its own looser 5%: still not converged
            // at 8.55%, and that per-quantity verdict is what shows.
            stress_convergence: convergence_report(
                5.0,
                ConvergenceStatus::Converged,
                ConvergenceStatus::NotConverged,
            ),
            richardson_displacement: None,
            richardson_stress: None,
            peak_stress_growth: None,
            p95_stress_change_percent: None,
            p95_stress_status: None,
            overall_status,
            warnings: Vec::new(),
        }
    }

    #[test]
    fn mesh_study_convergence_none_is_single_unavailable_row() {
        let rows = mesh_study_convergence_rows(None);
        assert_eq!(rows.len(), 1, "{rows:?}");
        assert!(rows[0].value.contains("UNAVAILABLE"), "{rows:?}");
        assert!(rows[0].value.contains("not assumed"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Warning);
    }

    #[test]
    fn mesh_study_convergence_shows_per_quantity_verdicts_at_own_tolerances() {
        let rep = mesh_study_report(ConvergenceStatus::NotConverged);
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert_eq!(rows[0].label, "Overall");
        assert!(rows[0].value.starts_with("NOT CONVERGED"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Warning);
        // Displacement passes at its own 1% tolerance even though the
        // coupled status in its report is NotConverged.
        assert_eq!(rows[1].label, "Displacement");
        assert!(rows[1].value.starts_with("CONVERGED"), "{rows:?}");
        assert!(rows[1].value.contains("0.42%"), "{rows:?}");
        assert!(rows[1].value.contains("1.00% tolerance"), "{rows:?}");
        assert!(rows[1].value.contains("observed order 1.87"), "{rows:?}");
        assert_eq!(rows[1].tone, RowTone::Ok);
        // Stress fails at its own 5% tolerance; no observed order is
        // invented for the non-monotonic sequence.
        assert_eq!(rows[2].label, "Peak stress");
        assert!(rows[2].value.starts_with("NOT CONVERGED"), "{rows:?}");
        assert!(rows[2].value.contains("8.55%"), "{rows:?}");
        assert!(rows[2].value.contains("5.00% tolerance"), "{rows:?}");
        assert!(rows[2].value.contains("observed order unavailable"), "{rows:?}");
        assert_eq!(rows[2].tone, RowTone::Warning);
        assert!(
            rows.iter()
                .any(|r| r.value.contains("recorded convergence note")),
            "{rows:?}"
        );
    }

    fn peak_growth_assessment(
        classification: PeakStressGrowth,
        levels: usize,
    ) -> PeakStressGrowthAssessment {
        PeakStressGrowthAssessment {
            classification,
            levels,
            relative_changes_percent: vec![1.0; levels.saturating_sub(1)],
            reason: "recorded growth reason".into(),
            note: "recorded growth note".into(),
        }
    }

    /// A producer-consistent converged study: displacement 0.42%
    /// against its 1% tolerance, stress 4.00% against its 5%
    /// tolerance (still over the 1% displacement criterion, so the
    /// displacement report's coupled status stays NotConverged),
    /// settling peak-stress growth over the same three levels.
    fn converged_mesh_study_report() -> MeshStudyReport {
        let mut rep = mesh_study_report(ConvergenceStatus::Converged);
        for report in [
            &mut rep.displacement_convergence,
            &mut rep.stress_convergence,
        ] {
            report.stress_change_percent = 4.0;
        }
        // Stress judged at the 5% stress tolerance converges; judged
        // at the 1% displacement criterion it does not.
        rep.stress_convergence.stress_status = ConvergenceStatus::Converged;
        rep.stress_convergence.status = ConvergenceStatus::Converged;
        rep.peak_stress_growth = Some(peak_growth_assessment(PeakStressGrowth::Settling, 3));
        rep
    }

    #[test]
    fn mesh_study_convergence_valid_converged_renders_as_recorded() {
        let rep = converged_mesh_study_report();
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert_eq!(rows.len(), 5, "{rows:?}");
        assert_eq!(
            rows[0].value,
            "CONVERGED — as recorded at run time: displacement and peak \
             stress each met their own tolerance and no unbounded \
             peak-stress growth was suspected."
        );
        assert_eq!(rows[0].tone, RowTone::Ok);
        assert_eq!(
            rows[1].value,
            "CONVERGED — finest-level change 0.42% against its own 1.00% \
             tolerance (3 level(s), finest 'fine'); observed order 1.87"
        );
        assert_eq!(rows[1].tone, RowTone::Ok);
        assert_eq!(
            rows[2].value,
            "CONVERGED — finest-level change 4.00% against its own 5.00% \
             tolerance (3 level(s), finest 'fine'); observed order \
             unavailable (fewer than three levels or non-monotonic sequence)"
        );
        assert_eq!(rows[2].tone, RowTone::Ok);
        assert_eq!(rows[3].value, "recorded convergence note");
        assert_eq!(rows[4].value, "recorded convergence note");
    }

    #[test]
    fn mesh_study_convergence_overall_must_follow_quantities_and_growth() {
        // Overall Converged beside a NotConverged quantity: the
        // quantity rows still render, the overall claim does not.
        let rep = mesh_study_report(ConvergenceStatus::Converged);
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Warning);
        assert!(rows[1].value.starts_with("CONVERGED"), "{rows:?}");
        assert!(rows[2].value.starts_with("NOT CONVERGED"), "{rows:?}");

        // Overall NotConverged beside two converged quantities and
        // settling growth cannot come from the producer either.
        let mut rep = converged_mesh_study_report();
        rep.overall_status = ConvergenceStatus::NotConverged;
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(rows[1].value.starts_with("CONVERGED"), "{rows:?}");
        assert!(rows[2].value.starts_with("CONVERGED"), "{rows:?}");

        // Suspected unbounded growth forces NotConverged even when
        // both quantities converged: that overall verdict renders,
        // and flipping it to Converged does not.
        let mut rep = converged_mesh_study_report();
        rep.peak_stress_growth = Some(peak_growth_assessment(
            PeakStressGrowth::GrowingWithoutBoundSuspected,
            3,
        ));
        rep.overall_status = ConvergenceStatus::NotConverged;
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[0].value.starts_with("NOT CONVERGED"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Warning);
        rep.overall_status = ConvergenceStatus::Converged;
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");

        // A growth assessment over a different level count, or a
        // settling label below three levels, cannot come from this
        // study: overall UNAVAILABLE, quantities unaffected.
        for growth in [
            peak_growth_assessment(PeakStressGrowth::Settling, 4),
            peak_growth_assessment(PeakStressGrowth::Settling, 2),
        ] {
            let mut rep = converged_mesh_study_report();
            rep.peak_stress_growth = Some(growth);
            let rows = mesh_study_convergence_rows(Some(&rep));
            assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");
            assert!(rows[1].value.starts_with("CONVERGED"), "{rows:?}");
            assert!(rows[2].value.starts_with("CONVERGED"), "{rows:?}");
        }
    }

    #[test]
    fn mesh_study_convergence_legacy_report_makes_no_growth_claim() {
        // No growth assessment recorded (legacy report): the
        // converged verdict stands on the two quantities, but the
        // no-unbounded-growth claim is not derivable and not made.
        let mut rep = converged_mesh_study_report();
        rep.peak_stress_growth = None;
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[0].value.starts_with("CONVERGED"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Ok);
        assert!(
            rows[0].value.contains("was not recorded (legacy report)"),
            "{rows:?}"
        );
        assert!(
            !rows[0]
                .value
                .contains("no unbounded peak-stress growth was suspected"),
            "{rows:?}"
        );
    }

    #[test]
    fn mesh_study_convergence_status_must_follow_change_and_criterion() {
        // Converged with the change over the criterion.
        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        for report in [
            &mut rep.displacement_convergence,
            &mut rep.stress_convergence,
        ] {
            report.displacement_change_percent = 2.5;
        }
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert_eq!(rows[1].tone, RowTone::Warning);
        assert!(!rows[1].value.contains("2.50%"), "{rows:?}");
        assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(rows[2].value.starts_with("NOT CONVERGED"), "{rows:?}");

        // NotConverged with the change inside the criterion needs an
        // unsettled sequence, impossible below three levels.
        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        for report in [
            &mut rep.displacement_convergence,
            &mut rep.stress_convergence,
        ] {
            report.levels = 2;
            report.observed_order_displacement = None;
            report.displacement_status = ConvergenceStatus::NotConverged;
            report.status = ConvergenceStatus::NotConverged;
        }
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");

        // A present observed order proves the sequence settled, so
        // NotConverged inside the criterion is impossible beside it.
        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        rep.displacement_convergence.displacement_status = ConvergenceStatus::NotConverged;
        rep.displacement_convergence.status = ConvergenceStatus::NotConverged;
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");

        // The same verdict with no observed order at three levels is
        // the unsettled-sequence case and renders as recorded.
        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        for report in [
            &mut rep.displacement_convergence,
            &mut rep.stress_convergence,
        ] {
            report.observed_order_displacement = None;
            report.displacement_status = ConvergenceStatus::NotConverged;
            report.status = ConvergenceStatus::NotConverged;
        }
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[1].value.starts_with("NOT CONVERGED"), "{rows:?}");
        assert!(rows[1].value.contains("0.42%"), "{rows:?}");
        assert!(rows[0].value.starts_with("NOT CONVERGED"), "{rows:?}");

        // Equality converges: change exactly at the criterion.
        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        for report in [
            &mut rep.displacement_convergence,
            &mut rep.stress_convergence,
        ] {
            report.displacement_change_percent = 1.0;
        }
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[1].value.starts_with("CONVERGED"), "{rows:?}");
        assert!(rows[1].value.contains("1.00%"), "{rows:?}");
    }

    #[test]
    fn mesh_study_convergence_inconsistent_figures_are_unavailable() {
        // Negative, NaN and negative-infinite changes cannot come
        // from finite positive peaks; no figure renders as fact and
        // NaN/inf never appears.
        for change in [-0.42, f64::NAN, f64::NEG_INFINITY] {
            let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
            for report in [
                &mut rep.displacement_convergence,
                &mut rep.stress_convergence,
            ] {
                report.displacement_change_percent = change;
                report.displacement_status = ConvergenceStatus::NotConverged;
                report.status = ConvergenceStatus::NotConverged;
            }
            let rows = mesh_study_convergence_rows(Some(&rep));
            assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");
            assert_eq!(rows[1].tone, RowTone::Warning);
            assert!(
                !rows[1].value.contains("NaN") && !rows[1].value.contains("inf%"),
                "{rows:?}"
            );
            assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");
            assert!(rows[2].value.starts_with("NOT CONVERGED"), "{rows:?}");
        }

        // Positive infinity is the producer's own overflow on an
        // extreme peak ratio: the NotConverged verdict stands, the
        // figure itself renders unavailable, never as inf%.
        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        for report in [
            &mut rep.displacement_convergence,
            &mut rep.stress_convergence,
        ] {
            report.displacement_change_percent = f64::INFINITY;
            report.observed_order_displacement = None;
            report.displacement_status = ConvergenceStatus::NotConverged;
            report.status = ConvergenceStatus::NotConverged;
        }
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[1].value.starts_with("NOT CONVERGED"), "{rows:?}");
        assert!(
            rows[1].value.contains("unavailable (non-finite"),
            "{rows:?}"
        );
        assert!(!rows[1].value.contains("inf%"), "{rows:?}");
        assert!(rows[0].value.starts_with("NOT CONVERGED"), "{rows:?}");

        // A NaN stress change in both reports guards the stress row
        // and the overall claim, not the displacement row.
        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        for report in [
            &mut rep.displacement_convergence,
            &mut rep.stress_convergence,
        ] {
            report.stress_change_percent = f64::NAN;
        }
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[2].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(!rows[2].value.contains("NaN"), "{rows:?}");
        assert!(rows[1].value.starts_with("CONVERGED"), "{rows:?}");
        assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");

        // Non-finite or non-positive criteria, and a criterion that
        // differs from the recorded study tolerance.
        for criterion in [0.0, -1.0, f64::NAN, f64::INFINITY, 1.5] {
            let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
            rep.displacement_convergence.criterion_percent = criterion;
            if criterion.is_finite() && criterion > 0.0 && criterion != 1.5 {
                rep.config.displacement_tol_percent = criterion;
            }
            let rows = mesh_study_convergence_rows(Some(&rep));
            assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");
            assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");
            assert!(rows[2].value.starts_with("NOT CONVERGED"), "{rows:?}");
        }
    }

    #[test]
    fn mesh_study_convergence_levels_label_and_order_are_guarded() {
        // Below the two-level producer minimum, both quantities and
        // the overall claim are unavailable.
        for levels in [0, 1] {
            let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
            for report in [
                &mut rep.displacement_convergence,
                &mut rep.stress_convergence,
            ] {
                report.levels = levels;
                report.observed_order_displacement = None;
            }
            let rows = mesh_study_convergence_rows(Some(&rep));
            assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");
            assert!(rows[2].value.starts_with("UNAVAILABLE"), "{rows:?}");
            assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");
        }

        // Level count or finest label differing between the two
        // reports, or a blank finest label in both.
        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        rep.stress_convergence.levels = 4;
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(rows[2].value.starts_with("UNAVAILABLE"), "{rows:?}");

        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        rep.stress_convergence.finest_label = "finest".into();
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(rows[2].value.starts_with("UNAVAILABLE"), "{rows:?}");

        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        for report in [
            &mut rep.displacement_convergence,
            &mut rep.stress_convergence,
        ] {
            report.finest_label = "  ".into();
        }
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(rows[2].value.starts_with("UNAVAILABLE"), "{rows:?}");

        // Observed order: present only at three or more levels, and
        // then finite and positive; differing between reports is
        // likewise inconsistent. The stress row is unaffected.
        for order in [Some(f64::NAN), Some(f64::INFINITY), Some(0.0), Some(-1.0)] {
            let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
            for report in [
                &mut rep.displacement_convergence,
                &mut rep.stress_convergence,
            ] {
                report.observed_order_displacement = order;
            }
            let rows = mesh_study_convergence_rows(Some(&rep));
            assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");
            assert!(
                !rows[1].value.contains("NaN") && !rows[1].value.contains("inf"),
                "{rows:?}"
            );
            assert!(rows[2].value.starts_with("NOT CONVERGED"), "{rows:?}");
            assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");
        }

        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        for report in [
            &mut rep.displacement_convergence,
            &mut rep.stress_convergence,
        ] {
            report.levels = 2;
        }
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");

        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        rep.stress_convergence.observed_order_displacement = Some(1.5);
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(rows[2].value.starts_with("NOT CONVERGED"), "{rows:?}");
    }

    #[test]
    fn mesh_study_convergence_reports_must_agree_with_each_other() {
        // The displacement change recorded in the stress report
        // differs: the displacement figure is ambiguous.
        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        rep.stress_convergence.displacement_change_percent = 0.5;
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(rows[2].value.starts_with("NOT CONVERGED"), "{rows:?}");
        assert!(rows[0].value.starts_with("UNAVAILABLE"), "{rows:?}");

        // A coupled status that is not the AND of its report's
        // per-quantity statuses.
        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        rep.displacement_convergence.status = ConvergenceStatus::Converged;
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(rows[2].value.starts_with("NOT CONVERGED"), "{rows:?}");

        // Displacement judged NotConverged at the looser stress
        // criterion while Converged at its own tighter one cannot
        // follow from any settled/unsettled sequence.
        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        rep.stress_convergence.displacement_status = ConvergenceStatus::NotConverged;
        rep.stress_convergence.status = ConvergenceStatus::NotConverged;
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[1].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(rows[2].value.starts_with("NOT CONVERGED"), "{rows:?}");
    }

    #[test]
    fn mesh_study_convergence_blank_or_differing_notes_are_unavailable() {
        // Blank in both reports: note rows unavailable, verdicts
        // still render.
        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        for report in [
            &mut rep.displacement_convergence,
            &mut rep.stress_convergence,
        ] {
            report.note = " ".into();
        }
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert_eq!(rows.len(), 5, "{rows:?}");
        assert!(rows[3].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert_eq!(rows[3].tone, RowTone::Warning);
        assert!(rows[4].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(rows[0].value.starts_with("NOT CONVERGED"), "{rows:?}");
        assert!(rows[1].value.starts_with("CONVERGED"), "{rows:?}");

        // Differing notes: neither is shown as fact.
        let mut rep = mesh_study_report(ConvergenceStatus::NotConverged);
        rep.stress_convergence.note = "a different recorded note".into();
        let rows = mesh_study_convergence_rows(Some(&rep));
        assert!(rows[3].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(rows[4].value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(
            !rows.iter().any(|r| r.value.contains("different recorded")),
            "{rows:?}"
        );
        assert!(rows[1].value.starts_with("CONVERGED"), "{rows:?}");
    }

    fn failure_element(
        element_id: usize,
        utilisation: f64,
        governing_stress_pa: f64,
        safety_factor: Option<f64>,
        accepted: Option<bool>,
    ) -> blackbird_structures::FailureAssessment {
        blackbird_structures::FailureAssessment {
            element_id,
            criterion: blackbird_structures::FailureCriterion::VonMisesYield,
            utilisation,
            safety_factor,
            governing_stress_pa,
            // The producer always records the allowable(s) the
            // utilisation was divided by; von Mises records the one
            // yield allowable (250 MPa in these fixtures).
            allowables: vec![blackbird_structures::AllowableProvenance {
                material: "fixture".into(),
                source: "fixture".into(),
                property: "strength.yield_pa".into(),
                value_pa: 250.0e6,
                reference_temperature_k: None,
            }],
            accepted,
            display_band: None,
        }
    }

    fn failure_report(
        elements: Vec<blackbird_structures::FailureAssessment>,
        min_safety_factor: Option<f64>,
        required_safety_factor: Option<f64>,
        all_accepted: Option<bool>,
    ) -> FailureReport {
        FailureReport {
            criterion: blackbird_structures::FailureCriterion::VonMisesYield,
            elements,
            min_safety_factor,
            all_accepted,
            required_safety_factor,
        }
    }

    fn failure_row<'a>(rows: &'a [DisplayRow], label: &str) -> &'a DisplayRow {
        rows.iter()
            .find(|r| r.label == label)
            .unwrap_or_else(|| panic!("no {label} row in {rows:?}"))
    }

    #[test]
    fn failure_summary_none_is_single_unavailable_row() {
        let rows = failure_summary_rows(None);
        assert_eq!(rows.len(), 1, "{rows:?}");
        assert_eq!(rows[0].label, "Failure assessment");
        assert!(rows[0].value.contains("UNAVAILABLE"), "{rows:?}");
        assert!(rows[0].value.contains("nothing loaded"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Warning);
    }

    #[test]
    fn failure_summary_worst_pick_tie_counts_and_rejection() {
        // Hand-computed: elements 5 and 3 tie at utilisation 1.25, so
        // the worst pick is the smaller id 3 (312.5 MPa against the
        // 250 MPa yield allowable, SF 0.8); two
        // elements are at/over allowable and two are rejected against
        // the required 1.5.
        let rep = failure_report(
            vec![
                failure_element(9, 0.5, 125.0e6, Some(2.0), Some(true)),
                failure_element(5, 1.25, 312.5e6, Some(0.8), Some(false)),
                failure_element(3, 1.25, 312.5e6, Some(0.8), Some(false)),
            ],
            Some(0.8),
            Some(1.5),
            Some(false),
        );
        let rows = failure_summary_rows(Some(&rep));
        assert_eq!(failure_row(&rows, "Criterion").value, "von_mises_yield");
        assert_eq!(failure_row(&rows, "Elements assessed").value, "3 element(s)");
        let worst = failure_row(&rows, "Worst element");
        assert_eq!(
            worst.value,
            "element 3, utilisation 1.2500, governing stress 312.500 MPa \
             (3.125e8 Pa), safety factor 0.800"
        );
        assert_eq!(worst.tone, RowTone::Error);
        assert_eq!(failure_row(&rows, "Min safety factor").value, "0.800");
        assert_eq!(
            failure_row(&rows, "Required safety factor").value,
            "1.500"
        );
        let verdict = failure_row(&rows, "Acceptance verdict");
        assert_eq!(
            verdict.value,
            "NOT ACCEPTED — at least one assessed element is below the \
             required safety factor."
        );
        assert_eq!(verdict.tone, RowTone::Error);
        let over = failure_row(&rows, "At/over allowable");
        assert_eq!(over.value, "2 of 3 element(s) at utilisation >= 1.0000");
        assert_eq!(over.tone, RowTone::Error);
        let rejected = failure_row(&rows, "Rejected elements");
        assert_eq!(
            rejected.value,
            "2 of 3 element(s) not accepted against the required safety factor"
        );
        assert_eq!(rejected.tone, RowTone::Error);
        assert!(
            rows.iter().all(|r| r.label != "Non-finite values"),
            "{rows:?}"
        );
    }

    #[test]
    fn failure_summary_empty_elements_invents_no_worst() {
        let rep = failure_report(Vec::new(), None, None, None);
        let rows = failure_summary_rows(Some(&rep));
        assert_eq!(failure_row(&rows, "Elements assessed").value, "0 element(s)");
        let worst = failure_row(&rows, "Worst element");
        assert!(worst.value.contains("UNAVAILABLE"), "{rows:?}");
        assert!(worst.value.contains("none is invented"), "{rows:?}");
        assert_eq!(worst.tone, RowTone::Warning);
        assert!(
            rows.iter().all(|r| !r.value.contains("element 0,")),
            "no worst element may be invented: {rows:?}"
        );
        let over = failure_row(&rows, "At/over allowable");
        assert!(over.value.starts_with("0 of 0"), "{rows:?}");
        // No per-element verdicts exist, so no rejected count is shown.
        assert!(
            rows.iter().all(|r| r.label != "Rejected elements"),
            "{rows:?}"
        );
    }

    #[test]
    fn failure_summary_nonfinite_governing_at_zero_demand_is_recorded_not_invented() {
        // The one producer-possible non-finite governing stress: a
        // Mohr-Coulomb demand metric that overflowed to NaN records
        // zero utilisation (the producer takes its non-negative
        // part), no safety factor, and no verdict. It renders
        // unavailable, counted, never as NaN.
        let mut element = failure_element(2, 0.0, f64::NAN, None, None);
        element.criterion = blackbird_structures::FailureCriterion::MohrCoulomb;
        element.allowables = vec![
            blackbird_structures::AllowableProvenance {
                material: "fixture".into(),
                source: "fixture".into(),
                property: "strength.ultimate_pa".into(),
                value_pa: 400.0e6,
                reference_temperature_k: None,
            },
            blackbird_structures::AllowableProvenance {
                material: "fixture".into(),
                source: "fixture".into(),
                property: "strength.yield_pa".into(),
                value_pa: 250.0e6,
                reference_temperature_k: None,
            },
        ];
        let mut rep = failure_report(vec![element], None, None, None);
        rep.criterion = blackbird_structures::FailureCriterion::MohrCoulomb;
        let rows = failure_summary_rows(Some(&rep));
        assert_eq!(failure_row(&rows, "Criterion").value, "mohr_coulomb");
        let worst = failure_row(&rows, "Worst element");
        assert!(worst.value.starts_with("element 2,"), "{rows:?}");
        assert!(
            worst.value.contains("governing stress unavailable (non-finite"),
            "{rows:?}"
        );
        let non_finite = failure_row(&rows, "Non-finite values");
        assert!(non_finite.value.starts_with("1 element(s)"), "{rows:?}");
        assert_eq!(non_finite.tone, RowTone::Error);
        let joined = rows
            .iter()
            .map(|r| r.value.as_str())
            .collect::<Vec<_>>()
            .join("\n");
        assert!(!joined.contains("NaN"), "{joined}");
        assert!(!joined.contains("inf"), "{joined}");
    }

    #[test]
    fn failure_summary_inconsistent_nonfinite_record_renders_unavailable() {
        // A non-finite utilisation, a non-finite minimum, and a
        // non-finite required factor can never come from the
        // producer (it refuses all three); the affected rows render
        // UNAVAILABLE with a warning and no figure as fact, while
        // the criterion and element count still render.
        let rep = failure_report(
            vec![
                failure_element(1, f64::NAN, 100.0e6, None, None),
                failure_element(2, 0.95, f64::INFINITY, Some(1.053), None),
                failure_element(3, 0.9, 225.0e6, Some(1.111), None),
            ],
            Some(f64::NAN),
            Some(f64::INFINITY),
            None,
        );
        let rows = failure_summary_rows(Some(&rep));
        assert_eq!(failure_row(&rows, "Criterion").value, "von_mises_yield");
        assert_eq!(failure_row(&rows, "Elements assessed").value, "3 element(s)");
        for label in [
            "Worst element",
            "Min safety factor",
            "Required safety factor",
            "Acceptance verdict",
            "At/over allowable",
            "Non-finite values",
        ] {
            let row = failure_row(&rows, label);
            assert!(row.value.starts_with("UNAVAILABLE"), "{label}: {rows:?}");
            assert_eq!(row.tone, RowTone::Warning, "{label}: {rows:?}");
        }
        let joined = rows
            .iter()
            .map(|r| r.value.as_str())
            .collect::<Vec<_>>()
            .join("\n");
        assert!(!joined.contains("NaN"), "{joined}");
        assert!(!joined.contains("inf"), "{joined}");
        assert!(!joined.contains("0.9500"), "{joined}");
    }

    #[test]
    fn failure_summary_inconsistent_criterion_renders_unavailable() {
        // Composite-laminate is never a failure report, and an
        // element never carries a different criterion from its
        // report; either renders the criterion (and, for the
        // composite case, the worst element) UNAVAILABLE.
        let mut rep = failure_report(
            vec![failure_element(4, 0.5, 125.0e6, Some(2.0), Some(true))],
            Some(2.0),
            Some(1.5),
            Some(true),
        );
        rep.criterion = blackbird_structures::FailureCriterion::CompositeLaminate;
        rep.elements[0].criterion =
            blackbird_structures::FailureCriterion::CompositeLaminate;
        let rows = failure_summary_rows(Some(&rep));
        let criterion = failure_row(&rows, "Criterion");
        assert!(criterion.value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert_eq!(criterion.tone, RowTone::Warning);
        assert!(
            failure_row(&rows, "Worst element")
                .value
                .starts_with("UNAVAILABLE"),
            "{rows:?}"
        );
        assert!(
            !rows.iter().any(|r| r.value.contains("composite_laminate")),
            "{rows:?}"
        );

        let mut rep = failure_report(
            vec![failure_element(4, 0.5, 125.0e6, Some(2.0), Some(true))],
            Some(2.0),
            Some(1.5),
            Some(true),
        );
        rep.elements[0].criterion = blackbird_structures::FailureCriterion::MohrCoulomb;
        let rows = failure_summary_rows(Some(&rep));
        assert!(
            failure_row(&rows, "Criterion")
                .value
                .starts_with("UNAVAILABLE"),
            "{rows:?}"
        );
        // The utilisation-derived rows do not depend on the
        // criterion label and still render.
        assert_eq!(failure_row(&rows, "Min safety factor").value, "2.000");
    }

    #[test]
    fn failure_summary_negative_utilisation_renders_derived_rows_unavailable() {
        let rep = failure_report(
            vec![failure_element(4, -0.5, 125.0e6, Some(2.0), Some(true))],
            Some(2.0),
            Some(1.5),
            Some(true),
        );
        let rows = failure_summary_rows(Some(&rep));
        for label in [
            "Worst element",
            "Min safety factor",
            "Acceptance verdict",
            "At/over allowable",
            "Rejected elements",
        ] {
            let row = failure_row(&rows, label);
            assert!(row.value.starts_with("UNAVAILABLE"), "{label}: {rows:?}");
            assert_eq!(row.tone, RowTone::Warning, "{label}: {rows:?}");
        }
        // Unaffected rows still render; the negative figure never does.
        assert_eq!(failure_row(&rows, "Criterion").value, "von_mises_yield");
        assert_eq!(
            failure_row(&rows, "Required safety factor").value,
            "1.500"
        );
        assert!(
            !rows.iter().any(|r| r.value.contains("-0.5000")),
            "{rows:?}"
        );
    }

    #[test]
    fn failure_summary_safety_factor_must_be_reciprocal_of_utilisation() {
        // Wrong reciprocal on the worst element: worst row
        // UNAVAILABLE; the minimum, which still matches the
        // producer derivation from the utilisations, renders.
        let rep = failure_report(
            vec![failure_element(4, 0.5, 125.0e6, Some(3.0), Some(true))],
            Some(2.0),
            Some(1.5),
            Some(true),
        );
        let rows = failure_summary_rows(Some(&rep));
        let worst = failure_row(&rows, "Worst element");
        assert!(worst.value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert_eq!(worst.tone, RowTone::Warning);
        assert_eq!(failure_row(&rows, "Min safety factor").value, "2.000");

        // A safety factor at zero utilisation, and none at positive
        // utilisation (finite reciprocal), are likewise impossible.
        for element in [
            failure_element(4, 0.0, 0.0, Some(2.0), None),
            failure_element(4, 0.5, 125.0e6, None, Some(true)),
        ] {
            let rep = failure_report(vec![element], None, Some(1.5), None);
            let rows = failure_summary_rows(Some(&rep));
            assert!(
                failure_row(&rows, "Worst element")
                    .value
                    .starts_with("UNAVAILABLE"),
                "{rows:?}"
            );
        }
    }

    #[test]
    fn failure_summary_governing_stress_must_reconcile_with_allowables() {
        // 200 MPa against a 250 MPa yield allowable is utilisation
        // 0.8, not the recorded 0.5; and a von Mises element with
        // no recorded allowable cannot be reconciled at all.
        let rep = failure_report(
            vec![failure_element(4, 0.5, 200.0e6, Some(2.0), Some(true))],
            Some(2.0),
            Some(1.5),
            Some(true),
        );
        let rows = failure_summary_rows(Some(&rep));
        let worst = failure_row(&rows, "Worst element");
        assert!(worst.value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert_eq!(worst.tone, RowTone::Warning);
        assert!(
            !rows.iter().any(|r| r.value.contains("200.000 MPa")),
            "{rows:?}"
        );
        assert_eq!(failure_row(&rows, "Min safety factor").value, "2.000");

        let mut element = failure_element(4, 0.5, 125.0e6, Some(2.0), Some(true));
        element.allowables.clear();
        let rep = failure_report(vec![element], Some(2.0), Some(1.5), Some(true));
        let rows = failure_summary_rows(Some(&rep));
        assert!(
            failure_row(&rows, "Worst element")
                .value
                .starts_with("UNAVAILABLE"),
            "{rows:?}"
        );
    }

    #[test]
    fn failure_summary_max_principal_signed_governing_renders() {
        // Compression branch: governing -300 MPa against the 250 MPa
        // compressive allowable is utilisation 1.2, SF 1/1.2.
        let mut element = failure_element(7, 1.2, -300.0e6, Some(1.0 / 1.2), Some(false));
        element.criterion =
            blackbird_structures::FailureCriterion::MaxPrincipalStress;
        let mut rep = failure_report(vec![element], Some(1.0 / 1.2), Some(1.5), Some(false));
        rep.criterion = blackbird_structures::FailureCriterion::MaxPrincipalStress;
        let rows = failure_summary_rows(Some(&rep));
        assert_eq!(failure_row(&rows, "Criterion").value, "max_principal_stress");
        assert_eq!(
            failure_row(&rows, "Worst element").value,
            "element 7, utilisation 1.2000, governing stress -300.000 MPa \
             (-3.000e8 Pa), safety factor 0.833"
        );
    }

    #[test]
    fn failure_summary_min_safety_factor_must_be_element_minimum() {
        // Recorded minimum below every element factor.
        let rep = failure_report(
            vec![failure_element(4, 0.5, 125.0e6, Some(2.0), Some(true))],
            Some(1.0),
            Some(1.5),
            Some(true),
        );
        let rows = failure_summary_rows(Some(&rep));
        let min_sf = failure_row(&rows, "Min safety factor");
        assert!(min_sf.value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert_eq!(min_sf.tone, RowTone::Warning);
        // The verdict still follows from the element factors.
        assert!(
            failure_row(&rows, "Acceptance verdict")
                .value
                .starts_with("ACCEPTED"),
            "{rows:?}"
        );

        // A minimum where no element has a factor, and none where
        // one does, are both impossible.
        let rep = failure_report(
            vec![failure_element(4, 0.0, 0.0, None, None)],
            Some(2.0),
            None,
            None,
        );
        let rows = failure_summary_rows(Some(&rep));
        assert!(
            failure_row(&rows, "Min safety factor")
                .value
                .starts_with("UNAVAILABLE"),
            "{rows:?}"
        );
        let rep = failure_report(
            vec![failure_element(4, 0.5, 125.0e6, Some(2.0), None)],
            None,
            None,
            None,
        );
        let rows = failure_summary_rows(Some(&rep));
        assert!(
            failure_row(&rows, "Min safety factor")
                .value
                .starts_with("UNAVAILABLE"),
            "{rows:?}"
        );
    }

    #[test]
    fn failure_summary_required_safety_factor_must_be_finite_positive() {
        for required in [0.0, -1.5, f64::INFINITY, f64::NAN] {
            let rep = failure_report(
                vec![failure_element(4, 0.5, 125.0e6, Some(2.0), Some(true))],
                Some(2.0),
                Some(required),
                Some(true),
            );
            let rows = failure_summary_rows(Some(&rep));
            for label in [
                "Required safety factor",
                "Acceptance verdict",
                "Rejected elements",
            ] {
                let row = failure_row(&rows, label);
                assert!(
                    row.value.starts_with("UNAVAILABLE"),
                    "{required} {label}: {rows:?}"
                );
                assert_eq!(row.tone, RowTone::Warning, "{required} {label}");
            }
            assert!(
                !rows.iter().any(|r| r.value.contains("-1.500")),
                "{rows:?}"
            );
        }
    }

    #[test]
    fn failure_summary_verdict_must_follow_from_minimum_and_requirement() {
        // Claimed accepted below the requirement, claimed rejected
        // above it, a verdict with no requirement, and no verdict
        // where requirement and minimum both exist.
        for (required, all_accepted) in [
            (Some(2.5), Some(true)),
            (Some(1.5), Some(false)),
            (None, Some(true)),
            (Some(1.5), None),
        ] {
            let accepted = required.map(|req| 2.0 >= req);
            let rep = failure_report(
                vec![failure_element(4, 0.5, 125.0e6, Some(2.0), accepted)],
                Some(2.0),
                required,
                all_accepted,
            );
            let rows = failure_summary_rows(Some(&rep));
            let verdict = failure_row(&rows, "Acceptance verdict");
            assert!(
                verdict.value.starts_with("UNAVAILABLE"),
                "{required:?} {all_accepted:?}: {rows:?}"
            );
            assert_eq!(verdict.tone, RowTone::Warning);
            assert!(
                !rows.iter().any(|r| r.value.starts_with("ACCEPTED")),
                "{rows:?}"
            );
        }
    }

    #[test]
    fn failure_summary_element_verdicts_must_follow_from_requirement() {
        // Verdict contradicting its own safety factor.
        let rep = failure_report(
            vec![failure_element(4, 0.5, 125.0e6, Some(2.0), Some(false))],
            Some(2.0),
            Some(1.5),
            Some(true),
        );
        let rows = failure_summary_rows(Some(&rep));
        let rejected = failure_row(&rows, "Rejected elements");
        assert!(rejected.value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert_eq!(rejected.tone, RowTone::Warning);
        assert!(
            failure_row(&rows, "Acceptance verdict")
                .value
                .starts_with("ACCEPTED"),
            "{rows:?}"
        );

        // A verdict with no requirement, and a missing verdict
        // where the producer records one: the row is named
        // UNAVAILABLE in both cases, never silently omitted.
        let rep = failure_report(
            vec![failure_element(4, 0.5, 125.0e6, Some(2.0), Some(true))],
            Some(2.0),
            None,
            None,
        );
        let rows = failure_summary_rows(Some(&rep));
        assert!(
            failure_row(&rows, "Rejected elements")
                .value
                .starts_with("UNAVAILABLE"),
            "{rows:?}"
        );
        let rep = failure_report(
            vec![failure_element(4, 0.5, 125.0e6, Some(2.0), None)],
            Some(2.0),
            Some(1.5),
            Some(true),
        );
        let rows = failure_summary_rows(Some(&rep));
        assert!(
            failure_row(&rows, "Rejected elements")
                .value
                .starts_with("UNAVAILABLE"),
            "{rows:?}"
        );
    }

    #[test]
    fn failure_summary_infinite_safety_factor_overflow_is_not_inconsistent() {
        // Reciprocal of a subnormal-tiny utilisation overflows to
        // infinity in memory and records as JSON null (absent) on
        // disk; both forms are producer-possible and neither is
        // flagged, and infinity is never rendered as a number.
        let tiny = f64::from_bits(1);
        for (sf, min_sf) in [(Some(f64::INFINITY), Some(f64::INFINITY)), (None, None)] {
            let mut element = failure_element(4, tiny, tiny, sf, Some(true));
            element.allowables[0].value_pa = 1.0;
            let rep = failure_report(vec![element], min_sf, Some(1.5), Some(true));
            let rows = failure_summary_rows(Some(&rep));
            let worst = failure_row(&rows, "Worst element");
            assert!(worst.value.starts_with("element 4,"), "{rows:?}");
            assert!(
                failure_row(&rows, "Acceptance verdict")
                    .value
                    .starts_with("ACCEPTED"),
                "{rows:?}"
            );
            let joined = rows
                .iter()
                .map(|r| r.value.as_str())
                .collect::<Vec<_>>()
                .join("\n");
            assert!(!joined.contains("inf"), "{joined}");
        }
    }

    #[test]
    fn failure_summary_verdict_tones_and_missing_policy() {
        // Accepted: verdict Ok, rejected count present and zero.
        let rep = failure_report(
            vec![failure_element(4, 0.5, 125.0e6, Some(2.0), Some(true))],
            Some(2.0),
            Some(1.5),
            Some(true),
        );
        let rows = failure_summary_rows(Some(&rep));
        let verdict = failure_row(&rows, "Acceptance verdict");
        assert!(verdict.value.starts_with("ACCEPTED"), "{rows:?}");
        assert_eq!(verdict.tone, RowTone::Ok);
        let rejected = failure_row(&rows, "Rejected elements");
        assert!(rejected.value.starts_with("0 of 1"), "{rows:?}");
        assert_eq!(rejected.tone, RowTone::Ok);
        assert_eq!(failure_row(&rows, "At/over allowable").tone, RowTone::Ok);

        // No policy threshold: no verdict, no rejected count, and the
        // required factor says none was stated.
        let rep = failure_report(
            vec![failure_element(4, 0.5, 125.0e6, Some(2.0), None)],
            Some(2.0),
            None,
            None,
        );
        let rows = failure_summary_rows(Some(&rep));
        let verdict = failure_row(&rows, "Acceptance verdict");
        assert!(verdict.value.contains("no verdict"), "{rows:?}");
        assert!(
            verdict.value.contains("without a policy threshold"),
            "{rows:?}"
        );
        assert_eq!(verdict.tone, RowTone::Neutral);
        assert!(
            failure_row(&rows, "Required safety factor")
                .value
                .contains("no required safety factor"),
            "{rows:?}"
        );
        assert!(
            rows.iter().all(|r| r.label != "Rejected elements"),
            "{rows:?}"
        );
    }

    #[test]
    fn failure_summary_min_safety_factor_none_is_unavailable() {
        // Zero utilisation: no safety factor recorded anywhere, so the
        // minimum is unavailable — never fabricated — and with a
        // required factor stated but no finite minimum there is still
        // no overall verdict.
        let rep = failure_report(
            vec![failure_element(6, 0.0, 0.0, None, None)],
            None,
            Some(1.5),
            None,
        );
        let rows = failure_summary_rows(Some(&rep));
        let min_sf = failure_row(&rows, "Min safety factor");
        assert!(
            min_sf
                .value
                .contains("unavailable — no finite minimum / no stress demand"),
            "{rows:?}"
        );
        assert_eq!(min_sf.tone, RowTone::Neutral);
        let worst = failure_row(&rows, "Worst element");
        assert!(worst.value.starts_with("element 6,"), "{rows:?}");
        assert!(
            worst.value.contains("safety factor unavailable (none recorded"),
            "{rows:?}"
        );
        let verdict = failure_row(&rows, "Acceptance verdict");
        assert!(verdict.value.contains("no verdict recorded"), "{rows:?}");
        assert_eq!(verdict.tone, RowTone::Neutral);
    }

    // Producer-consistent binding under the tolerance policy
    // (area rel tol 0.05, centroid tol 0.001 m, ambiguity gap
    // 0.05): the confidence is the producer's exact
    // `clamp(1 - 0.5 * area_rel_error / 0.05 - 0.5 *
    // centroid_error_m / 0.001, 0, 1)`, so callers pick errors
    // and get the confidence the producer would record. The
    // margin 0.055 is at/above the 0.05 gap and at/below
    // 0.05 + 0.01, with 3 candidates considered.
    fn face_binding(
        kernel_face_id: usize,
        surface_group: &str,
        area_rel_error: f64,
        centroid_error_m: f64,
    ) -> FaceMeshBinding {
        let normalized = 0.5 * (area_rel_error / 0.05) + 0.5 * (centroid_error_m / 0.001);
        FaceMeshBinding {
            kernel_face_id,
            surface_group: surface_group.to_string(),
            node_count: 42,
            area_rel_error,
            centroid_error_m,
            confidence: (1.0 - normalized).clamp(0.0, 1.0),
            score_margin: Some(0.055),
            candidates_considered: 3,
            tolerance: Some(blackbird_structures::FaceAssociationTolerance {
                area_rel_tol: 0.05,
                centroid_tol_m: 0.001,
                ambiguity_score_gap: 0.05,
            }),
        }
    }

    #[test]
    fn face_binding_none_is_single_unavailable_row() {
        let rows = face_binding_rows(None);
        assert_eq!(rows.len(), 1, "{rows:?}");
        assert_eq!(rows[0].label, "Face bindings");
        assert!(rows[0].value.contains("UNAVAILABLE"), "{rows:?}");
        assert!(rows[0].value.contains("nothing loaded"), "{rows:?}");
        assert!(
            rows[0].value.contains("no CAD-face"),
            "no binding may be assumed: {rows:?}"
        );
        assert_eq!(rows[0].tone, RowTone::Warning);
    }

    #[test]
    fn face_binding_empty_is_explicit_unverified_row() {
        let rows = face_binding_rows(Some(&[]));
        assert_eq!(rows.len(), 1, "{rows:?}");
        assert_eq!(rows[0].label, "Face bindings");
        assert!(
            rows[0].value.contains("no face bindings recorded"),
            "{rows:?}"
        );
        assert!(rows[0].value.contains("unverified"), "{rows:?}");
        assert!(
            rows[0]
                .value
                .contains("does not by itself invalidate the solve"),
            "empty bindings must not be phrased as invalidating the solve: {rows:?}"
        );
        assert_eq!(rows[0].tone, RowTone::Warning);
    }

    #[test]
    fn face_binding_sorted_rows_and_min_confidence_summary() {
        // Hand-computed producer confidences under the helper
        // policy: face 7 errors 0.03 / 0.0006 m give
        // 1 - 0.5*0.6 - 0.5*0.6 = 0.400, face 3 errors
        // 0.005 / 0.0001 m give 1 - 0.5*0.1 - 0.5*0.1 = 0.900,
        // face 5 errors 0.0125 / 0.00025 m give 0.750. Input is
        // out of order; rows sort by kernel face id, and the
        // minimum confidence is face 7's 0.400, below the 0.500
        // display-only warning threshold.
        let bindings = vec![
            face_binding(7, "face_7", 0.03, 0.000_6),
            face_binding(3, "face_3", 0.005, 0.000_1),
            face_binding(5, "face_5", 0.0125, 0.000_25),
        ];
        let rows = face_binding_rows(Some(&bindings));
        assert_eq!(rows.len(), 4, "{rows:?}");
        assert_eq!(rows[0].label, "Face bindings");
        assert_eq!(
            rows[0].value,
            "3 binding(s); minimum confidence 0.400 on kernel face 7 — \
             below the 0.500 display-only warning threshold"
        );
        assert_eq!(rows[0].tone, RowTone::Warning);
        let labels: Vec<&str> = rows[1..].iter().map(|r| r.label.as_str()).collect();
        assert_eq!(
            labels,
            ["Face F3 → face_3", "Face F5 → face_5", "Face F7 → face_7"]
        );
        assert_eq!(
            rows[1].value,
            "42 nodes, area rel error 0.50%, centroid error 0.1000 mm \
             (1.000e-4 m), confidence 0.900, 3 candidate(s) considered, \
             score margin 0.055, tolerance area rel tol 5.00%, centroid \
             tol 1.0000 mm (1.000e-3 m), ambiguity score gap 0.050"
        );
        assert_eq!(rows[1].tone, RowTone::Neutral);
        assert_eq!(rows[3].tone, RowTone::Warning);

        // Minimum confidence at/above the display-only threshold:
        // neutral summary, no threshold suffix.
        let rows = face_binding_rows(Some(&bindings[1..2]));
        assert_eq!(
            rows[0].value,
            "1 binding(s); minimum confidence 0.900 on kernel face 3"
        );
        assert_eq!(rows[0].tone, RowTone::Neutral);
    }

    #[test]
    fn face_binding_nonfinite_fields_render_unavailable_never_nan_inf() {
        let mut binding = face_binding(3, "face_3", 0.0125, 0.000_25);
        binding.confidence = f64::NAN;
        binding.area_rel_error = f64::NAN;
        binding.centroid_error_m = f64::INFINITY;
        binding.score_margin = Some(f64::NEG_INFINITY);
        binding.tolerance = Some(blackbird_structures::FaceAssociationTolerance {
            area_rel_tol: f64::NAN,
            centroid_tol_m: f64::INFINITY,
            ambiguity_score_gap: f64::NAN,
        });
        let rows = face_binding_rows(Some(&[binding]));
        assert_eq!(rows.len(), 2, "{rows:?}");
        // The summary minimum and the binding row both render
        // UNAVAILABLE; no figure from the corrupt binding is
        // shown as fact.
        assert!(
            rows[0].value.starts_with("UNAVAILABLE — recorded face bindings"),
            "{rows:?}"
        );
        assert_eq!(rows[0].tone, RowTone::Warning);
        assert!(
            rows[1]
                .value
                .starts_with("UNAVAILABLE — recorded binding is inconsistent"),
            "{rows:?}"
        );
        assert_eq!(rows[1].tone, RowTone::Warning);
        let joined = rows
            .iter()
            .map(|r| r.value.as_str())
            .collect::<Vec<_>>()
            .join("\n");
        assert!(!joined.contains("NaN"), "{joined}");
        assert!(!joined.contains("inf"), "{joined}");
    }

    #[test]
    fn face_binding_duplicates_named_as_ambiguous_association() {
        // Kernel face 3 is bound twice and surface group face_a is
        // claimed by two faces; both duplicates are named.
        let bindings = vec![
            face_binding(5, "face_a", 0.0075, 0.000_15),
            face_binding(3, "face_b", 0.01, 0.000_2),
            face_binding(3, "face_a", 0.005, 0.000_1),
        ];
        let rows = face_binding_rows(Some(&bindings));
        assert_eq!(rows.len(), 5, "{rows:?}");
        assert_eq!(rows[1].label, "Duplicate bindings");
        assert_eq!(
            rows[1].value,
            "ambiguous association — duplicate kernel face id(s): 3; \
             duplicate surface group(s): face_a"
        );
        assert_eq!(rows[1].tone, RowTone::Warning);
        let labels: Vec<&str> = rows[2..].iter().map(|r| r.label.as_str()).collect();
        assert_eq!(
            labels,
            ["Face F3 → face_a", "Face F3 → face_b", "Face F5 → face_a"]
        );
        assert!(
            rows[2..].iter().all(|r| r.tone == RowTone::Warning),
            "every duplicate-involved binding row warns: {rows:?}"
        );
    }

    #[test]
    fn face_binding_legacy_none_margin_and_tolerance() {
        // Face 3 considered a single candidate, so its missing
        // margin may say so; face 5 considered four, so its missing
        // margin is only "none recorded". Neither carries a
        // tolerance record (legacy).
        let mut single = face_binding(3, "face_3", 0.005, 0.000_1);
        single.score_margin = None;
        single.candidates_considered = 1;
        single.tolerance = None;
        let mut legacy = face_binding(5, "face_5", 0.01, 0.000_2);
        legacy.score_margin = None;
        legacy.candidates_considered = 4;
        legacy.tolerance = None;
        let rows = face_binding_rows(Some(&[legacy, single]));
        assert_eq!(rows.len(), 3, "{rows:?}");
        assert_eq!(rows[1].label, "Face F3 → face_3");
        assert!(
            rows[1].value.contains(
                "1 candidate(s) considered, score margin unavailable \
                 (single candidate within tolerance), tolerance \
                 unavailable (legacy record)"
            ),
            "{rows:?}"
        );
        assert_eq!(rows[2].label, "Face F5 → face_5");
        assert!(
            rows[2].value.contains(
                "4 candidate(s) considered, score margin unavailable \
                 (none recorded), tolerance unavailable (legacy record)"
            ),
            "{rows:?}"
        );
        assert!(
            !rows[2].value.contains("single candidate"),
            "single-candidate reason must not be claimed for 4 candidates: {rows:?}"
        );
    }

    #[test]
    fn face_binding_inconsistent_binding_unavailable_sibling_still_renders() {
        // Face 5's confidence 0.990 does not follow from its
        // recorded errors (0.0125 / 0.00025 m under the helper
        // policy give 0.750), so its row and the summary minimum
        // render UNAVAILABLE, while face 3's sound row renders
        // exactly as before.
        let sound = face_binding(3, "face_3", 0.005, 0.000_1);
        let mut tampered = face_binding(5, "face_5", 0.0125, 0.000_25);
        tampered.confidence = 0.99;
        let rows = face_binding_rows(Some(&[tampered, sound]));
        assert_eq!(rows.len(), 3, "{rows:?}");
        assert!(
            rows[0].value.starts_with("UNAVAILABLE — recorded face bindings"),
            "{rows:?}"
        );
        assert_eq!(rows[0].tone, RowTone::Warning);
        assert_eq!(
            rows[1].value,
            "42 nodes, area rel error 0.50%, centroid error 0.1000 mm \
             (1.000e-4 m), confidence 0.900, 3 candidate(s) considered, \
             score margin 0.055, tolerance area rel tol 5.00%, centroid \
             tol 1.0000 mm (1.000e-3 m), ambiguity score gap 0.050"
        );
        assert_eq!(rows[1].tone, RowTone::Neutral);
        assert_eq!(rows[2].label, "Face F5 → face_5");
        assert!(
            rows[2]
                .value
                .starts_with("UNAVAILABLE — recorded binding is inconsistent"),
            "{rows:?}"
        );
        assert!(
            !rows[2].value.contains("0.990"),
            "tampered figure must not be shown as fact: {rows:?}"
        );
        assert_eq!(rows[2].tone, RowTone::Warning);
    }

    #[test]
    fn face_binding_producer_range_violations_render_unavailable() {
        // Each mutation breaks one producer invariant of an
        // otherwise sound binding; every one renders the summary
        // and the binding row UNAVAILABLE with a warning tone.
        type Mutation = Box<dyn Fn(&mut FaceMeshBinding)>;
        let mutations: Vec<(&str, Mutation)> = vec![
            ("zero node count", Box::new(|b| b.node_count = 0)),
            (
                "negative area error",
                Box::new(|b| b.area_rel_error = -0.01),
            ),
            (
                "negative-zero area error",
                Box::new(|b| b.area_rel_error = -0.0),
            ),
            (
                "area error at 1",
                Box::new(|b| b.area_rel_error = 1.0),
            ),
            (
                "area error above tolerance",
                Box::new(|b| {
                    b.area_rel_error = 0.06;
                    b.confidence = 0.275;
                }),
            ),
            (
                "negative centroid error",
                Box::new(|b| b.centroid_error_m = -0.000_1),
            ),
            (
                "centroid error above tolerance",
                Box::new(|b| {
                    b.centroid_error_m = 0.002;
                    b.confidence = -0.125;
                }),
            ),
            (
                "confidence above 1",
                Box::new(|b| b.confidence = 1.5),
            ),
            (
                "confidence below 0",
                Box::new(|b| b.confidence = -0.1),
            ),
            (
                "zero candidates",
                Box::new(|b| b.candidates_considered = 0),
            ),
            (
                "margin beside a single candidate",
                Box::new(|b| b.candidates_considered = 1),
            ),
            (
                "missing margin beside three candidates",
                Box::new(|b| b.score_margin = None),
            ),
            (
                "margin below ambiguity gap",
                Box::new(|b| b.score_margin = Some(0.04)),
            ),
            (
                "margin above area tolerance plus 0.01",
                Box::new(|b| b.score_margin = Some(0.125)),
            ),
            (
                "zero margin",
                Box::new(|b| b.score_margin = Some(0.0)),
            ),
            (
                "area tolerance zero",
                Box::new(|b| b.tolerance.as_mut().unwrap().area_rel_tol = 0.0),
            ),
            (
                "area tolerance above 1",
                Box::new(|b| b.tolerance.as_mut().unwrap().area_rel_tol = 1.5),
            ),
            (
                "centroid tolerance zero",
                Box::new(|b| b.tolerance.as_mut().unwrap().centroid_tol_m = 0.0),
            ),
            (
                "centroid tolerance negative",
                Box::new(|b| b.tolerance.as_mut().unwrap().centroid_tol_m = -0.001),
            ),
            (
                "ambiguity gap zero",
                Box::new(|b| b.tolerance.as_mut().unwrap().ambiguity_score_gap = 0.0),
            ),
            (
                "ambiguity gap above 1",
                Box::new(|b| b.tolerance.as_mut().unwrap().ambiguity_score_gap = 1.5),
            ),
        ];
        for (name, mutate) in mutations {
            let mut binding = face_binding(3, "face_3", 0.0125, 0.000_25);
            mutate(&mut binding);
            let rows = face_binding_rows(Some(&[binding]));
            assert_eq!(rows.len(), 2, "{name}: {rows:?}");
            assert!(
                rows[0].value.starts_with("UNAVAILABLE — recorded face bindings"),
                "{name}: {rows:?}"
            );
            assert_eq!(rows[0].tone, RowTone::Warning, "{name}");
            assert!(
                rows[1]
                    .value
                    .starts_with("UNAVAILABLE — recorded binding is inconsistent"),
                "{name}: {rows:?}"
            );
            assert_eq!(rows[1].tone, RowTone::Warning, "{name}");
        }
    }

    #[test]
    fn face_binding_legacy_universal_ranges_still_guarded() {
        // Without a tolerance the exact confidence cannot be
        // recomputed, but the universal ranges still apply: a
        // legacy-shaped record with a confidence above 1, an
        // impossible margin, or the serde-default candidate
        // count of 0 renders UNAVAILABLE, never as fact and
        // never as a single candidate.
        let mut over_confident = face_binding(3, "face_3", 0.005, 0.000_1);
        over_confident.tolerance = None;
        over_confident.confidence = 1.5;
        let mut impossible_margin = face_binding(3, "face_3", 0.005, 0.000_1);
        impossible_margin.tolerance = None;
        impossible_margin.score_margin = Some(2.0);
        let legacy_default = FaceMeshBinding {
            kernel_face_id: 3,
            surface_group: "face_3".to_string(),
            node_count: 42,
            area_rel_error: 0.0,
            centroid_error_m: 0.0,
            confidence: 0.0,
            score_margin: None,
            candidates_considered: 0,
            tolerance: None,
        };
        for binding in [over_confident, impossible_margin, legacy_default] {
            let rows = face_binding_rows(Some(&[binding]));
            assert_eq!(rows.len(), 2, "{rows:?}");
            assert!(
                rows[0].value.starts_with("UNAVAILABLE — recorded face bindings"),
                "{rows:?}"
            );
            assert!(
                rows[1]
                    .value
                    .starts_with("UNAVAILABLE — recorded binding is inconsistent"),
                "{rows:?}"
            );
            assert!(
                !rows[1].value.contains("single candidate"),
                "defaulted zero candidates is not a single candidate: {rows:?}"
            );
            assert_eq!(rows[1].tone, RowTone::Warning);
        }
    }

    #[test]
    fn face_binding_mixed_tolerance_policies_render_unavailable() {
        // One mapping records one policy on every binding: two
        // different policies, and a policy beside a legacy none,
        // both render every binding row and the summary
        // UNAVAILABLE, since no single binding can be singled
        // out as the grafted one.
        let sound = face_binding(3, "face_3", 0.005, 0.000_1);
        let mut other_policy = face_binding(5, "face_5", 0.0125, 0.000_25);
        other_policy.tolerance = Some(blackbird_structures::FaceAssociationTolerance {
            area_rel_tol: 0.1,
            centroid_tol_m: 0.002,
            ambiguity_score_gap: 0.05,
        });
        // Keep the second binding consistent under its own
        // policy: 1 - 0.5*(0.0125/0.1) - 0.5*(0.00025/0.002).
        other_policy.confidence = 0.875;
        let mut legacy = face_binding(5, "face_5", 0.01, 0.000_2);
        legacy.score_margin = None;
        legacy.candidates_considered = 4;
        legacy.tolerance = None;
        for bindings in [vec![sound.clone(), other_policy], vec![sound, legacy]] {
            let rows = face_binding_rows(Some(&bindings));
            assert_eq!(rows.len(), 3, "{rows:?}");
            assert!(
                rows[0].value.starts_with("UNAVAILABLE — recorded face bindings"),
                "{rows:?}"
            );
            assert_eq!(rows[0].tone, RowTone::Warning);
            for binding_row in &rows[1..] {
                assert!(
                    binding_row
                        .value
                        .starts_with("UNAVAILABLE — recorded bindings do not share"),
                    "{rows:?}"
                );
                assert_eq!(binding_row.tone, RowTone::Warning);
            }
        }
    }

    #[test]
    fn face_binding_at_tolerance_limit_and_single_candidate_render() {
        // Boundary-valid: errors exactly at the tolerance limit
        // give confidence exactly 0, and a margin exactly at the
        // ambiguity gap is accepted (only closer is refused).
        let mut at_limit = face_binding(3, "face_3", 0.05, 0.001);
        at_limit.score_margin = Some(0.05);
        at_limit.candidates_considered = 2;
        let rows = face_binding_rows(Some(&[at_limit]));
        assert_eq!(
            rows[0].value,
            "1 binding(s); minimum confidence 0.000 on kernel face 3 — \
             below the 0.500 display-only warning threshold"
        );
        assert_eq!(
            rows[1].value,
            "42 nodes, area rel error 5.00%, centroid error 1.0000 mm \
             (1.000e-3 m), confidence 0.000, 2 candidate(s) considered, \
             score margin 0.050, tolerance area rel tol 5.00%, centroid \
             tol 1.0000 mm (1.000e-3 m), ambiguity score gap 0.050"
        );
        assert_eq!(rows[1].tone, RowTone::Warning);

        // A current-producer single candidate: margin absent,
        // tolerance recorded, perfect match confidence 1.
        let mut single = face_binding(3, "face_3", 0.0, 0.0);
        single.score_margin = None;
        single.candidates_considered = 1;
        let rows = face_binding_rows(Some(&[single]));
        assert_eq!(
            rows[0].value,
            "1 binding(s); minimum confidence 1.000 on kernel face 3"
        );
        assert_eq!(rows[0].tone, RowTone::Neutral);
        assert!(
            rows[1].value.contains(
                "1 candidate(s) considered, score margin unavailable \
                 (single candidate within tolerance), tolerance area rel tol 5.00%"
            ),
            "{rows:?}"
        );
        assert_eq!(rows[1].tone, RowTone::Neutral);
    }

    fn run_receipt() -> StructReceipt {
        StructReceipt {
            run_id: "struct-0123456789ab".into(),
            scene_hash: "a".repeat(64),
            material_name: "Al 7075-T6".into(),
            material_hash: "b".repeat(64),
            input_hash: "c".repeat(64),
            solver: "linear_static".into(),
            solver_version: "0.1.0".into(),
            seed: 42,
            status: "completed".into(),
            results_hash: "d".repeat(64),
            max_displacement_m: 0.00125,
            max_abs_axial_stress_pa: 12.5e6,
            max_von_mises_pa: 25.0e6,
        }
    }

    fn run_results() -> StructResults {
        StructResults {
            max_displacement_m: 0.00125,
            max_abs_axial_stress_pa: 12.5e6,
            max_von_mises_pa: 25.0e6,
            min_safety_factor_yield: Some(2.0),
            reaction_sum_n: [0.0; 3],
            applied_load_sum_n: [0.0; 3],
            reaction_moment_sum_nm: [0.0; 3],
            applied_load_moment_sum_nm: [0.0; 3],
            nodal_displacements_m: Vec::new(),
            element_stresses: Vec::new(),
            load_path: blackbird_structures::recover::LoadPathSummary {
                top_element_ids: Vec::new(),
                peak_von_mises_pa: 25.0e6,
                summary: String::new(),
            },
        }
    }

    fn receipt_row<'a>(rows: &'a [DisplayRow], label: &str) -> &'a DisplayRow {
        rows.iter()
            .find(|r| r.label == label)
            .unwrap_or_else(|| panic!("no row labelled {label:?} in {rows:?}"))
    }

    #[test]
    fn run_receipt_none_is_single_unavailable_row() {
        for rows in [
            run_receipt_rows(None, None),
            run_receipt_rows(None, Some(&run_results())),
        ] {
            assert_eq!(rows.len(), 1, "{rows:?}");
            assert_eq!(rows[0].label, "Run receipt");
            assert!(rows[0].value.contains("UNAVAILABLE"), "{rows:?}");
            assert!(rows[0].value.contains("nothing loaded"), "{rows:?}");
            assert!(
                rows[0].value.contains("not assumed"),
                "no run identity may be assumed: {rows:?}"
            );
            assert_eq!(rows[0].tone, RowTone::Warning);
        }
    }

    #[test]
    fn run_receipt_full_match_rows_are_complete() {
        // Hand-computed: 0.00125 m = 1.2500 mm, 12.5e6 Pa = 12.500 MPa,
        // 25e6 Pa = 25.000 MPa; 64-char hashes display as 16 chars
        // plus an ellipsis, labelled truncated.
        let rows = run_receipt_rows(Some(&run_receipt()), Some(&run_results()));
        assert_eq!(receipt_row(&rows, "Run ID").value, "struct-0123456789ab");
        let status = receipt_row(&rows, "Status");
        assert!(status.value.starts_with("completed"), "{rows:?}");
        assert_eq!(status.tone, RowTone::Ok);
        assert_eq!(receipt_row(&rows, "Solver").value, "linear_static 0.1.0");
        assert_eq!(receipt_row(&rows, "Seed").value, "42");
        assert_eq!(receipt_row(&rows, "Material").value, "Al 7075-T6");
        assert_eq!(
            receipt_row(&rows, "Material hash").value,
            "bbbbbbbbbbbbbbbb… (truncated for display)"
        );
        assert_eq!(
            receipt_row(&rows, "Scene hash").value,
            "aaaaaaaaaaaaaaaa… (truncated for display)"
        );
        assert_eq!(
            receipt_row(&rows, "Input hash").value,
            "cccccccccccccccc… (truncated for display)"
        );
        assert_eq!(
            receipt_row(&rows, "Results hash").value,
            "dddddddddddddddd… (truncated for display)"
        );
        assert_eq!(
            receipt_row(&rows, "Receipt max displacement").value,
            "1.2500 mm (1.250e-3 m)"
        );
        assert_eq!(
            receipt_row(&rows, "Receipt max abs axial stress").value,
            "12.500 MPa (1.250e7 Pa)"
        );
        assert_eq!(
            receipt_row(&rows, "Receipt max von Mises").value,
            "25.000 MPa (2.500e7 Pa)"
        );
        let cross_check = receipt_row(&rows, "Receipt cross-check");
        assert_eq!(
            cross_check.value,
            "all three headline maxima match the loaded results exactly"
        );
        assert_eq!(cross_check.tone, RowTone::Ok);
        assert!(
            rows.iter().all(|r| r.tone != RowTone::Warning),
            "a complete matching receipt warns about nothing: {rows:?}"
        );
    }

    #[test]
    fn run_receipt_mismatch_per_field_names_both_values() {
        // Each field in turn disagrees with the results; exactly that
        // field gets a mismatch row naming both values, and no
        // all-match row is claimed.
        let mut results = run_results();
        results.max_displacement_m = 0.0025;
        let rows = run_receipt_rows(Some(&run_receipt()), Some(&results));
        let mismatch = receipt_row(&rows, "Receipt cross-check · max_displacement_m");
        assert_eq!(
            mismatch.value,
            "MISMATCH — receipt 1.2500 mm (1.250e-3 m) vs results \
             2.5000 mm (2.500e-3 m); producers copy this value exactly, so \
             the receipt and results do not belong to the same run (or one \
             was edited)"
        );
        assert_eq!(mismatch.tone, RowTone::Warning);
        assert!(
            rows.iter().all(|r| r.label != "Receipt cross-check"),
            "no all-match row beside a mismatch: {rows:?}"
        );

        let mut results = run_results();
        results.max_abs_axial_stress_pa = 10.0e6;
        let rows = run_receipt_rows(Some(&run_receipt()), Some(&results));
        let mismatch = receipt_row(&rows, "Receipt cross-check · max_abs_axial_stress_pa");
        assert!(
            mismatch
                .value
                .contains("receipt 12.500 MPa (1.250e7 Pa) vs results 10.000 MPa (1.000e7 Pa)"),
            "{rows:?}"
        );
        assert_eq!(mismatch.tone, RowTone::Warning);

        let mut results = run_results();
        results.max_von_mises_pa = 30.0e6;
        let rows = run_receipt_rows(Some(&run_receipt()), Some(&results));
        let mismatch = receipt_row(&rows, "Receipt cross-check · max_von_mises_pa");
        assert!(
            mismatch
                .value
                .contains("receipt 25.000 MPa (2.500e7 Pa) vs results 30.000 MPa (3.000e7 Pa)"),
            "{rows:?}"
        );
        assert_eq!(mismatch.tone, RowTone::Warning);
    }

    #[test]
    fn run_receipt_legacy_empty_material_and_input_binding_unverified() {
        let mut receipt = run_receipt();
        receipt.material_name = String::new();
        receipt.material_hash = String::new();
        receipt.input_hash = String::new();
        let rows = run_receipt_rows(Some(&receipt), Some(&run_results()));
        for label in ["Material", "Material hash", "Input hash"] {
            let row = receipt_row(&rows, label);
            assert!(row.value.contains("UNAVAILABLE"), "{label}: {rows:?}");
            assert!(row.value.contains("legacy receipt"), "{label}: {rows:?}");
            assert!(row.value.contains("unverified"), "{label}: {rows:?}");
            assert_eq!(row.tone, RowTone::Warning, "{label}: {rows:?}");
        }
        // The hashes a legacy receipt does carry still display.
        assert_eq!(
            receipt_row(&rows, "Scene hash").value,
            "aaaaaaaaaaaaaaaa… (truncated for display)"
        );
        assert_eq!(
            receipt_row(&rows, "Results hash").value,
            "dddddddddddddddd… (truncated for display)"
        );
    }

    #[test]
    fn run_receipt_nonfinite_maxima_render_unavailable_never_nan_inf() {
        let mut receipt = run_receipt();
        receipt.max_displacement_m = f64::NAN;
        receipt.max_abs_axial_stress_pa = f64::INFINITY;
        receipt.max_von_mises_pa = f64::NEG_INFINITY;
        let mut results = run_results();
        results.max_displacement_m = f64::NAN;
        results.max_abs_axial_stress_pa = f64::INFINITY;
        results.max_von_mises_pa = f64::NEG_INFINITY;
        let rows = run_receipt_rows(Some(&receipt), Some(&results));
        for label in [
            "Receipt max displacement",
            "Receipt max abs axial stress",
            "Receipt max von Mises",
        ] {
            let row = receipt_row(&rows, label);
            assert!(
                row.value
                    .contains("unavailable (non-finite value recorded)"),
                "{label}: {rows:?}"
            );
            assert_eq!(row.tone, RowTone::Warning, "{label}: {rows:?}");
        }
        // NaN never equals NaN, so the displacement cross-check
        // mismatches rather than claiming agreement.
        let mismatch = receipt_row(&rows, "Receipt cross-check · max_displacement_m");
        assert!(mismatch.value.contains("MISMATCH"), "{rows:?}");
        assert_eq!(mismatch.tone, RowTone::Warning);
        let joined = rows
            .iter()
            .map(|r| r.value.as_str())
            .collect::<Vec<_>>()
            .join("\n");
        assert!(!joined.contains("NaN"), "{joined}");
        assert!(!joined.contains("inf"), "{joined}");
    }

    #[test]
    fn run_receipt_negative_maxima_warn_invalid() {
        let mut receipt = run_receipt();
        receipt.max_displacement_m = -0.001;
        receipt.max_von_mises_pa = -5.0e6;
        let mut results = run_results();
        results.max_displacement_m = -0.001;
        results.max_von_mises_pa = -5.0e6;
        let rows = run_receipt_rows(Some(&receipt), Some(&results));
        for (label, expected) in [
            ("Receipt max displacement", "-1.0000 mm (-1.000e-3 m)"),
            ("Receipt max von Mises", "-5.000 MPa (-5.000e6 Pa)"),
        ] {
            let row = receipt_row(&rows, label);
            assert!(row.value.starts_with(expected), "{label}: {rows:?}");
            assert!(
                row.value.contains("INVALID: negative maximum"),
                "{label}: {rows:?}"
            );
            assert_eq!(row.tone, RowTone::Warning, "{label}: {rows:?}");
        }
        // Equal-but-negative still matches exactly; the invalidity is
        // carried by the maxima rows, not hidden by the cross-check.
        assert_eq!(receipt_row(&rows, "Receipt cross-check").tone, RowTone::Ok);
    }

    #[test]
    fn run_receipt_empty_solver_version_unavailable_not_invented() {
        let mut receipt = run_receipt();
        receipt.solver_version = String::new();
        let rows = run_receipt_rows(Some(&receipt), Some(&run_results()));
        let solver = receipt_row(&rows, "Solver");
        assert_eq!(
            solver.value,
            "linear_static, version UNAVAILABLE — not recorded; not invented"
        );
        assert_eq!(solver.tone, RowTone::Warning);
    }

    #[test]
    fn run_receipt_status_not_completed_and_cross_check_unavailable_without_results() {
        let mut receipt = run_receipt();
        receipt.status = "failed".into();
        let rows = run_receipt_rows(Some(&receipt), None);
        let status = receipt_row(&rows, "Status");
        assert!(
            status.value.starts_with("failed — not \"completed\""),
            "{rows:?}"
        );
        assert_eq!(status.tone, RowTone::Warning);
        let cross_check = receipt_row(&rows, "Receipt cross-check");
        assert!(cross_check.value.contains("UNAVAILABLE"), "{rows:?}");
        assert!(
            cross_check.value.contains("agreement is not assumed"),
            "{rows:?}"
        );
        assert_eq!(cross_check.tone, RowTone::Warning);
    }

    fn field_results() -> StructResults {
        use blackbird_structures::recover::ElementStressResult;
        // Producer-consistent rows: shear `|axial|` beside the axial
        // component gives von Mises `sqrt(axial^2 + 3*axial^2) =
        // 2*|axial|` (the `von_mises` argument), and the principal /
        // Tresca values are the producers' own `stress_invariants`
        // of the stored Voigt row, exactly as recover/thermal write
        // them.
        let stress = |element_id: usize, axial: f64, von_mises: f64| {
            let voigt_stress_pa = [axial, 0.0, 0.0, axial.abs(), 0.0, 0.0];
            let (_, principal_stresses_pa, tresca_pa) =
                blackbird_structures::element::stress_invariants(voigt_stress_pa);
            ElementStressResult {
                element_id,
                axial_strain: 0.0,
                axial_stress_pa: axial,
                von_mises_pa: von_mises,
                centre_von_mises_pa: Some(von_mises),
                principal_stresses_pa,
                tresca_pa,
                voigt_stress_pa,
            }
        };
        StructResults {
            nodal_displacements_m: vec![[0.00125, 0.0, 0.0], [0.0, 0.0005, 0.0]],
            element_stresses: vec![stress(7, -12.5e6, 25.0e6), stress(3, 5.0e6, 10.0e6)],
            reaction_sum_n: [0.0, 100.0, 0.0],
            applied_load_sum_n: [0.0, -100.0, 0.0],
            load_path: blackbird_structures::recover::LoadPathSummary {
                top_element_ids: vec![7, 3],
                peak_von_mises_pa: 25.0e6,
                summary: "peak von Mises 25.000 MPa; primary load path carried \
                          by elements [7, 3]"
                    .into(),
            },
            ..run_results()
        }
    }

    fn field_mesh(nodes: usize, elements: usize) -> StructMesh {
        use blackbird_structures::{ElementKind, ElementRecord};
        // The two-element fixture carries field_results' element
        // ids [7, 3] in order, as a producer-emitted result would;
        // other counts use plain sequential ids.
        let ids: Vec<usize> = if elements == 2 {
            vec![7, 3]
        } else {
            (0..elements).collect()
        };
        StructMesh {
            nodes: vec![[0.0; 3]; nodes],
            elements: ids
                .into_iter()
                .map(|id| ElementRecord {
                    id,
                    kind: ElementKind::Tet4,
                    nodes: vec![0, 1, 2, 3],
                    physical_tag: None,
                })
                .collect(),
            node_sets: Default::default(),
            element_sets: Default::default(),
        }
    }

    #[test]
    fn result_field_none_is_single_unavailable_row() {
        let rows = result_field_rows(None, Some(&field_mesh(2, 2)));
        assert_eq!(rows.len(), 1, "{rows:?}");
        assert_eq!(rows[0].label, "Result fields");
        assert!(rows[0].value.contains("UNAVAILABLE"), "{rows:?}");
        assert_eq!(rows[0].tone, RowTone::Warning);
    }

    #[test]
    fn result_field_full_match_rows_are_complete() {
        // Hand-computed: node entry 0 magnitude 0.00125 m = 1.2500 mm;
        // element 7 von Mises 25 MPa, |axial| 12.5 MPa.
        let rows = result_field_rows(Some(&field_results()), Some(&field_mesh(2, 2)));
        let sizes = receipt_row(&rows, "Field sizes");
        assert!(sizes.value.contains("sizes match"), "{rows:?}");
        assert_eq!(sizes.tone, RowTone::Ok);
        assert_eq!(receipt_row(&rows, "Field finiteness").tone, RowTone::Ok);
        assert_eq!(
            receipt_row(&rows, "Max displacement (field)").value,
            "1.2500 mm (1.250e-3 m) at node entry 0 — matches the stored \
             field exactly"
        );
        assert_eq!(
            receipt_row(&rows, "Max von Mises (field)").value,
            "25.000 MPa (2.500e7 Pa) at element 7 — matches the stored \
             field exactly"
        );
        assert_eq!(
            receipt_row(&rows, "Max abs axial stress (field)").value,
            "12.500 MPa (1.250e7 Pa) at element 7 — matches the stored \
             field exactly"
        );
        assert_eq!(
            receipt_row(&rows, "Min safety factor (yield)").value,
            "2.0000"
        );
        assert_eq!(
            receipt_row(&rows, "Reaction sum").value,
            "[0.000000e0, 1.000000e2, 0.000000e0] N"
        );
        assert_eq!(
            receipt_row(&rows, "Applied load sum").value,
            "[0.000000e0, -1.000000e2, 0.000000e0] N"
        );
        let load_path = receipt_row(&rows, "Load path");
        assert!(load_path.value.contains("top elements [7, 3]"), "{rows:?}");
        assert!(load_path.value.contains("matches"), "{rows:?}");
        assert!(
            rows.iter().all(|r| r.tone != RowTone::Warning),
            "complete matching fields warn about nothing: {rows:?}"
        );
    }

    #[test]
    fn result_field_mismatch_per_maximum_names_both_values() {
        let mut results = field_results();
        results.max_von_mises_pa = 30.0e6;
        let rows = result_field_rows(Some(&results), Some(&field_mesh(2, 2)));
        let von = receipt_row(&rows, "Max von Mises (field)");
        assert!(von.value.starts_with("MISMATCH"), "{rows:?}");
        assert!(von.value.contains("30.000 MPa"), "{rows:?}");
        assert!(von.value.contains("25.000 MPa"), "{rows:?}");
        assert_eq!(von.tone, RowTone::Warning);
        // The load-path peak no longer equals the stored maximum.
        assert!(
            receipt_row(&rows, "Load path")
                .value
                .starts_with("MISMATCH"),
            "{rows:?}"
        );
    }

    #[test]
    fn result_field_empty_fields_leave_maxima_unverified() {
        let rows = result_field_rows(Some(&run_results()), Some(&field_mesh(0, 0)));
        for label in [
            "Max displacement (field)",
            "Max von Mises (field)",
            "Max abs axial stress (field)",
        ] {
            let r = receipt_row(&rows, label);
            assert!(r.value.contains("UNAVAILABLE"), "{label}: {rows:?}");
            assert!(r.value.contains("unverified"), "{label}: {rows:?}");
            assert_eq!(r.tone, RowTone::Warning);
        }
        assert!(
            receipt_row(&rows, "Load path summary")
                .value
                .contains("UNAVAILABLE"),
            "{rows:?}"
        );
    }

    #[test]
    fn result_field_size_mismatch_and_missing_mesh_warn() {
        let rows = result_field_rows(Some(&field_results()), Some(&field_mesh(3, 2)));
        let sizes = receipt_row(&rows, "Field sizes");
        assert!(sizes.value.contains("MISMATCH"), "{rows:?}");
        assert!(sizes.value.contains("3 nodes"), "{rows:?}");
        assert_eq!(sizes.tone, RowTone::Warning);

        let rows = result_field_rows(Some(&field_results()), None);
        let sizes = receipt_row(&rows, "Field sizes");
        assert!(sizes.value.contains("UNAVAILABLE"), "{rows:?}");
        assert_eq!(sizes.tone, RowTone::Warning);
    }

    #[test]
    fn result_field_nonfinite_entries_counted_never_rendered() {
        let mut results = field_results();
        results.nodal_displacements_m[1][0] = f64::NAN;
        results.element_stresses[1].von_mises_pa = f64::INFINITY;
        results.reaction_sum_n[0] = f64::NAN;
        let rows = result_field_rows(Some(&results), Some(&field_mesh(2, 2)));
        let finiteness = receipt_row(&rows, "Field finiteness");
        assert!(finiteness.value.contains("INVALID"), "{rows:?}");
        assert!(
            finiteness.value.contains("1 non-finite displacement"),
            "{rows:?}"
        );
        assert!(finiteness.value.contains("1 non-finite stress"), "{rows:?}");
        assert!(
            rows.iter()
                .all(|r| !r.value.contains("NaN") && !r.value.contains("inf")),
            "non-finite values must never render: {rows:?}"
        );
        assert_eq!(receipt_row(&rows, "Reaction sum").tone, RowTone::Warning);
    }

    #[test]
    fn result_field_absent_or_invalid_safety_factor_not_assumed() {
        let mut results = field_results();
        results.min_safety_factor_yield = None;
        let rows = result_field_rows(Some(&results), Some(&field_mesh(2, 2)));
        let fos = receipt_row(&rows, "Min safety factor (yield)");
        assert!(fos.value.contains("UNAVAILABLE"), "{rows:?}");
        assert_eq!(fos.tone, RowTone::Warning);

        results.min_safety_factor_yield = Some(-1.0);
        let rows = result_field_rows(Some(&results), Some(&field_mesh(2, 2)));
        let fos = receipt_row(&rows, "Min safety factor (yield)");
        assert!(fos.value.contains("INVALID"), "{rows:?}");
        assert_eq!(fos.tone, RowTone::Warning);
    }

    #[test]
    fn result_field_load_path_ranking_mismatch_warns() {
        let mut results = field_results();
        results.load_path.top_element_ids = vec![3, 7];
        let rows = result_field_rows(Some(&results), Some(&field_mesh(2, 2)));
        let load_path = receipt_row(&rows, "Load path");
        assert!(load_path.value.starts_with("MISMATCH"), "{rows:?}");
        assert!(load_path.value.contains("[3, 7]"), "{rows:?}");
        assert!(load_path.value.contains("[7, 3]"), "{rows:?}");
        // A valid finite stored maximum still shows in the MISMATCH
        // row, in receipt format.
        assert!(
            load_path
                .value
                .contains("stored max von Mises 25.000 MPa (2.500e7 Pa)"),
            "{rows:?}"
        );
        assert_eq!(load_path.tone, RowTone::Warning);
    }

    #[test]
    fn result_field_safety_factor_refused_when_stored_peak_cannot_produce_it() {
        // Valid fixture (peak 25 MPa) renders verbatim, Neutral.
        let rows = result_field_rows(Some(&field_results()), Some(&field_mesh(2, 2)));
        let fos = receipt_row(&rows, "Min safety factor (yield)");
        assert_eq!(fos.value, "2.0000");
        assert_eq!(fos.tone, RowTone::Neutral);

        // Producers record no factor at zero peak stress (peak is the
        // larger of the two stored maxima), so a recorded factor
        // beside two zero maxima was edited or grafted: refuse it
        // without showing the number.
        let mut zero_peak = field_results();
        zero_peak.max_von_mises_pa = 0.0;
        zero_peak.max_abs_axial_stress_pa = 0.0;
        assert_eq!(zero_peak.min_safety_factor_yield, Some(2.0));
        let rows = result_field_rows(Some(&zero_peak), Some(&field_mesh(2, 2)));
        let fos = receipt_row(&rows, "Min safety factor (yield)");
        assert!(fos.value.contains("INVALID"), "{rows:?}");
        assert!(!fos.value.contains("2.0000"), "{rows:?}");
        assert_eq!(fos.tone, RowTone::Warning);

        // A non-finite stored maximum makes the factor's derivation
        // unverifiable from the stored maxima: refuse it likewise.
        let mut nonfinite_peak = field_results();
        nonfinite_peak.max_von_mises_pa = f64::NAN;
        assert_eq!(nonfinite_peak.min_safety_factor_yield, Some(2.0));
        let rows = result_field_rows(Some(&nonfinite_peak), Some(&field_mesh(2, 2)));
        let fos = receipt_row(&rows, "Min safety factor (yield)");
        assert!(
            fos.value.contains("INVALID") || fos.value.contains("UNAVAILABLE"),
            "{rows:?}"
        );
        assert!(!fos.value.contains("2.0000"), "{rows:?}");
        assert_eq!(fos.tone, RowTone::Warning);
    }

    #[test]
    fn result_field_load_path_mismatch_stored_max_not_rendered_as_fact() {
        // The recorded load-path peak (25 MPa) differs from a
        // non-finite stored maximum, so the MISMATCH branch is taken;
        // the stored figure must not render as NaN/inf MPa.
        for stored in [f64::NAN, f64::INFINITY] {
            let mut results = field_results();
            results.max_von_mises_pa = stored;
            let rows = result_field_rows(Some(&results), Some(&field_mesh(2, 2)));
            let load_path = receipt_row(&rows, "Load path");
            assert!(load_path.value.contains("MISMATCH"), "{rows:?}");
            assert!(!load_path.value.contains("NaN"), "{rows:?}");
            assert!(!load_path.value.contains("inf"), "{rows:?}");
            assert_eq!(load_path.tone, RowTone::Warning);
        }

        // A negative stored maximum is flagged INVALID in the
        // MISMATCH row, not stated as a plain negative MPa figure.
        let mut negative = field_results();
        negative.max_von_mises_pa = -5.0e6;
        let rows = result_field_rows(Some(&negative), Some(&field_mesh(2, 2)));
        let load_path = receipt_row(&rows, "Load path");
        assert!(load_path.value.contains("MISMATCH"), "{rows:?}");
        assert!(load_path.value.contains("INVALID"), "{rows:?}");
        assert_eq!(load_path.tone, RowTone::Warning);
    }

    #[test]
    fn result_field_load_path_summary_must_match_producer_derivation() {
        // Both producer spellings (structural recover, thermal) render
        // verbatim when they agree with the stored stresses: peak
        // 25 MPa, top elements [7, 3].
        let valid = result_field_rows(Some(&field_results()), Some(&field_mesh(2, 2)));
        let summary = receipt_row(&valid, "Load path summary");
        assert_eq!(
            summary.value,
            "peak von Mises 25.000 MPa; primary load path carried by elements [7, 3]"
        );
        assert_eq!(summary.tone, RowTone::Neutral);

        let mut thermal = field_results();
        thermal.load_path.summary =
            "thermal stress peak 25.000 MPa; highest-stressed elements [7, 3]".into();
        let rows = result_field_rows(Some(&thermal), Some(&field_mesh(2, 2)));
        let summary = receipt_row(&rows, "Load path summary");
        assert_eq!(
            summary.value,
            "thermal stress peak 25.000 MPa; highest-stressed elements [7, 3]"
        );
        assert_eq!(summary.tone, RowTone::Neutral);

        // An edited summary claiming a peak/element the stored stresses
        // do not contain must not render as fact, even though every
        // other recorded field still agrees.
        let mut edited = field_results();
        edited.load_path.summary =
            "peak von Mises 999.000 MPa; primary load path carried by elements [99]".into();
        let rows = result_field_rows(Some(&edited), Some(&field_mesh(2, 2)));
        let summary = receipt_row(&rows, "Load path summary");
        assert_eq!(
            summary.value,
            "UNAVAILABLE — recorded summary does not match the summary \
             producers derive from the stored element stresses, so it was \
             edited or grafted from another run; its figures are not shown \
             as fact."
        );
        assert_eq!(summary.tone, RowTone::Warning);
        // Sibling rows are untouched by the summary guard.
        assert_eq!(
            receipt_row(&rows, "Load path").value,
            receipt_row(&valid, "Load path").value
        );
        assert_eq!(
            receipt_row(&rows, "Max von Mises (field)").value,
            receipt_row(&valid, "Max von Mises (field)").value
        );

        // A summary that agrees with an edited load-path peak/top list
        // but not with the stored stresses is still refused: the check
        // derives from the stresses, not from the recorded load path.
        let mut grafted = field_results();
        grafted.load_path.top_element_ids = vec![99];
        grafted.load_path.peak_von_mises_pa = 999.0e6;
        grafted.load_path.summary =
            "peak von Mises 999.000 MPa; primary load path carried by elements [99]".into();
        let rows = result_field_rows(Some(&grafted), Some(&field_mesh(2, 2)));
        let summary = receipt_row(&rows, "Load path summary");
        assert!(summary.value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert_eq!(summary.tone, RowTone::Warning);

        // A summary claiming a peak with no stored elements behind
        // it is refused even though it agrees with the recorded
        // maximum: producers fold the peak from the stresses.
        let mut orphaned = field_results();
        orphaned.element_stresses.clear();
        orphaned.load_path.top_element_ids.clear();
        orphaned.load_path.summary =
            "peak von Mises 25.000 MPa; primary load path carried by elements []".into();
        let rows = result_field_rows(Some(&orphaned), Some(&field_mesh(2, 0)));
        let summary = receipt_row(&rows, "Load path summary");
        assert!(summary.value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert_eq!(summary.tone, RowTone::Warning);

        // A producer-format summary of a negative peak (a magnitude
        // cannot be negative) must not render verbatim either.
        let mut negative = field_results();
        negative.max_von_mises_pa = -5.0e6;
        negative.load_path.summary =
            "peak von Mises -5.000 MPa; primary load path carried by elements [7, 3]".into();
        let rows = result_field_rows(Some(&negative), Some(&field_mesh(2, 2)));
        let summary = receipt_row(&rows, "Load path summary");
        assert!(summary.value.starts_with("UNAVAILABLE"), "{rows:?}");
        assert!(!summary.value.contains("-5.000"), "{rows:?}");
        assert_eq!(summary.tone, RowTone::Warning);
    }

    #[test]
    fn result_field_element_stress_inconsistent_with_voigt_not_rendered_as_fact() {
        // Producers derive every element row from its Voigt stress
        // exactly (axial is voigt[0]; von Mises / principals / Tresca
        // are stress_invariants(voigt)), so a stored derived value
        // that disagrees was edited or grafted — even when the
        // headline maximum, load path and summary were edited to
        // agree with it.
        let baseline = result_field_rows(Some(&field_results()), Some(&field_mesh(2, 2)));
        assert!(
            baseline
                .iter()
                .all(|r| r.label != "Element stress consistency"),
            "consistent rows gain no consistency row: {baseline:?}"
        );

        let mut edited = field_results();
        edited.element_stresses[0].von_mises_pa = 999.0e6;
        edited.max_von_mises_pa = 999.0e6;
        edited.load_path.peak_von_mises_pa = 999.0e6;
        edited.load_path.summary =
            "peak von Mises 999.000 MPa; primary load path carried by elements [7, 3]".into();
        let rows = result_field_rows(Some(&edited), Some(&field_mesh(2, 2)));
        let consistency = receipt_row(&rows, "Element stress consistency");
        assert!(consistency.value.contains("INVALID"), "{rows:?}");
        assert!(consistency.value.contains("element 7"), "{rows:?}");
        assert!(consistency.value.contains("von_mises_pa"), "{rows:?}");
        assert_eq!(consistency.tone, RowTone::Warning);
        for label in ["Max von Mises (field)", "Load path"] {
            let r = receipt_row(&rows, label);
            assert!(r.value.contains("INVALID"), "{label}: {rows:?}");
            assert!(!r.value.contains("999"), "{label}: {rows:?}");
            assert_eq!(r.tone, RowTone::Warning, "{label}");
        }
        let summary = receipt_row(&rows, "Load path summary");
        assert!(summary.value.contains("UNAVAILABLE"), "{rows:?}");
        assert!(!summary.value.contains("999"), "{rows:?}");
        // The safety factor's peak derivation is unverifiable too.
        let fos = receipt_row(&rows, "Min safety factor (yield)");
        assert!(fos.value.contains("UNAVAILABLE"), "{rows:?}");
        assert!(!fos.value.contains("2.0000"), "{rows:?}");
        assert_eq!(fos.tone, RowTone::Warning);
        // Siblings that do not derive from the edited value are
        // byte-identical to the consistent baseline.
        for label in [
            "Field sizes",
            "Field finiteness",
            "Max displacement (field)",
            "Max abs axial stress (field)",
            "Reaction sum",
        ] {
            assert_eq!(
                receipt_row(&rows, label),
                receipt_row(&baseline, label),
                "{label}"
            );
        }

        // Tresca / principal edits render nowhere else, but must
        // still be named, with every sibling row byte-identical.
        let mut edited = field_results();
        edited.element_stresses[1].tresca_pa = 777.0e6;
        edited.element_stresses[1].principal_stresses_pa = [777.0e6, 0.0, 0.0];
        let rows = result_field_rows(Some(&edited), Some(&field_mesh(2, 2)));
        let consistency = receipt_row(&rows, "Element stress consistency");
        assert!(consistency.value.contains("INVALID"), "{rows:?}");
        assert!(consistency.value.contains("element 3"), "{rows:?}");
        assert!(consistency.value.contains("tresca_pa"), "{rows:?}");
        assert!(
            consistency.value.contains("principal_stresses_pa"),
            "{rows:?}"
        );
        assert!(!consistency.value.contains("777"), "{rows:?}");
        assert_eq!(consistency.tone, RowTone::Warning);
        let siblings: Vec<&DisplayRow> = rows
            .iter()
            .filter(|r| r.label != "Element stress consistency")
            .collect();
        assert_eq!(siblings, baseline.iter().collect::<Vec<_>>());

        // Axial stress edited away from voigt[0], headline maximum
        // edited to agree: the axial maximum is withheld, the von
        // Mises sibling is byte-identical.
        let mut edited = field_results();
        edited.element_stresses[0].axial_stress_pa = -999.0e6;
        edited.max_abs_axial_stress_pa = 999.0e6;
        let rows = result_field_rows(Some(&edited), Some(&field_mesh(2, 2)));
        let consistency = receipt_row(&rows, "Element stress consistency");
        assert!(consistency.value.contains("axial_stress_pa"), "{rows:?}");
        let axial = receipt_row(&rows, "Max abs axial stress (field)");
        assert!(axial.value.contains("INVALID"), "{rows:?}");
        assert!(!axial.value.contains("999"), "{rows:?}");
        assert_eq!(axial.tone, RowTone::Warning);
        assert_eq!(
            receipt_row(&rows, "Max von Mises (field)"),
            receipt_row(&baseline, "Max von Mises (field)")
        );
        assert_eq!(
            receipt_row(&rows, "Load path"),
            receipt_row(&baseline, "Load path")
        );
    }

    #[test]
    fn result_field_element_identity_must_match_mesh_in_order() {
        // Producers emit one stress row per mesh element, in mesh
        // order, carrying that element's id — the workflow loader
        // refuses a saved result whose stress ids differ from the
        // embedded mesh ids in order. A same-length field whose ids
        // are duplicated, foreign or reordered therefore does not
        // belong to this mesh, however internally consistent its
        // maxima, load path and summary are: none of them may render
        // as this mesh's fact.
        let baseline = result_field_rows(Some(&field_results()), Some(&field_mesh(2, 2)));
        assert!(
            baseline.iter().all(|r| r.label != "Element identity"),
            "matching identity gains no identity row: {baseline:?}"
        );

        // Duplicated id, with load path and summary edited to agree
        // with the duplicate.
        let mut duplicated = field_results();
        duplicated.element_stresses[1].element_id = 7;
        duplicated.load_path.top_element_ids = vec![7, 7];
        duplicated.load_path.summary =
            "peak von Mises 25.000 MPa; primary load path carried by elements [7, 7]".into();
        // Foreign id: the mesh element the second row claims is not
        // in the mesh at all.
        let mut foreign_mesh = field_mesh(2, 2);
        foreign_mesh.elements[1].id = 99;
        // Reordered rows: same ids, same values, wrong order.
        let mut reordered = field_results();
        reordered.element_stresses.swap(0, 1);

        for (results, mesh) in [
            (duplicated, field_mesh(2, 2)),
            (field_results(), foreign_mesh),
            (reordered, field_mesh(2, 2)),
        ] {
            let rows = result_field_rows(Some(&results), Some(&mesh));
            let sizes = receipt_row(&rows, "Field sizes");
            assert_eq!(sizes.tone, RowTone::Warning, "{rows:?}");
            let identity = receipt_row(&rows, "Element identity");
            assert!(identity.value.contains("INVALID"), "{rows:?}");
            assert_eq!(identity.tone, RowTone::Warning);
            for label in ["Max von Mises (field)", "Max abs axial stress (field)"] {
                let r = receipt_row(&rows, label);
                assert!(r.value.contains("INVALID"), "{label}: {rows:?}");
                assert!(!r.value.contains("25.000"), "{label}: {rows:?}");
                assert!(!r.value.contains("12.500"), "{label}: {rows:?}");
                assert_eq!(r.tone, RowTone::Warning, "{label}");
            }
            let load_path = receipt_row(&rows, "Load path");
            assert!(load_path.value.contains("INVALID"), "{rows:?}");
            assert_eq!(load_path.tone, RowTone::Warning);
            let summary = receipt_row(&rows, "Load path summary");
            assert!(summary.value.contains("UNAVAILABLE"), "{rows:?}");
            assert!(!summary.value.contains("25.000"), "{rows:?}");
            assert_eq!(summary.tone, RowTone::Warning);
            // The safety factor derives from the same peak stress.
            let fos = receipt_row(&rows, "Min safety factor (yield)");
            assert!(fos.value.contains("UNAVAILABLE"), "{rows:?}");
            assert!(!fos.value.contains("2.0000"), "{rows:?}");
            assert_eq!(fos.tone, RowTone::Warning);
            // Rows that do not depend on element identity are
            // byte-identical to the matching baseline.
            for label in [
                "Field finiteness",
                "Max displacement (field)",
                "Reaction sum",
                "Applied load sum",
            ] {
                assert_eq!(
                    receipt_row(&rows, label),
                    receipt_row(&baseline, label),
                    "{label}"
                );
            }
        }
    }

    #[test]
    fn result_field_unbalanced_resultants_not_rendered_as_fact() {
        // Producers gate every persisted result on
        // `EquilibriumReport::passed`: reaction resultants cancel
        // the applied resultants within the scale-aware tolerance
        // (`validate_struct_results`, and the workflow loader
        // refuses a stored report that did not pass). Finite sums
        // that do not cancel were therefore edited or grafted from
        // another run, however consistent the rest of the record
        // is, and must not render as a balanced result.
        let baseline = result_field_rows(Some(&field_results()), Some(&field_mesh(2, 2)));
        for label in [
            "Reaction sum",
            "Applied load sum",
            "Reaction moment sum",
            "Applied load moment sum",
        ] {
            assert_eq!(receipt_row(&baseline, label).tone, RowTone::Neutral);
        }

        // Force pair unbalanced (reaction 90 N against -100 N
        // applied), moment pair still balanced: only the force
        // rows are refused.
        let mut force = field_results();
        force.reaction_sum_n = [0.0, 90.0, 0.0];
        let rows = result_field_rows(Some(&force), Some(&field_mesh(2, 2)));
        for label in ["Reaction sum", "Applied load sum"] {
            let r = receipt_row(&rows, label);
            assert!(r.value.contains("INVALID"), "{label}: {rows:?}");
            assert!(r.value.contains("do not cancel"), "{label}: {rows:?}");
            assert_eq!(r.tone, RowTone::Warning, "{label}");
        }
        for label in ["Reaction moment sum", "Applied load moment sum"] {
            assert_eq!(
                receipt_row(&rows, label),
                receipt_row(&baseline, label),
                "{label} stays byte-identical when only forces are off"
            );
        }
        // Rows that do not depend on the resultants are unchanged.
        assert_eq!(
            receipt_row(&rows, "Max von Mises (field)"),
            receipt_row(&baseline, "Max von Mises (field)")
        );

        // Moment pair unbalanced, force pair balanced: only the
        // moment rows are refused.
        let mut moment = field_results();
        moment.reaction_moment_sum_nm = [0.0, 0.0, 50.0];
        let rows = result_field_rows(Some(&moment), Some(&field_mesh(2, 2)));
        for label in ["Reaction moment sum", "Applied load moment sum"] {
            let r = receipt_row(&rows, label);
            assert!(r.value.contains("INVALID"), "{label}: {rows:?}");
            assert!(r.value.contains("do not cancel"), "{label}: {rows:?}");
            assert_eq!(r.tone, RowTone::Warning, "{label}");
        }
        for label in ["Reaction sum", "Applied load sum"] {
            assert_eq!(
                receipt_row(&rows, label),
                receipt_row(&baseline, label),
                "{label} stays byte-identical when only moments are off"
            );
        }

        // A residual inside the tolerance still renders verbatim:
        // 100 N applied, reaction off by 5e-5 N is a normalised
        // residual of 5e-7, within the 1e-6 gate.
        let mut within = field_results();
        within.reaction_sum_n = [0.0, 100.0 - 5.0e-5, 0.0];
        let rows = result_field_rows(Some(&within), Some(&field_mesh(2, 2)));
        let reaction = receipt_row(&rows, "Reaction sum");
        assert!(!reaction.value.contains("INVALID"), "{rows:?}");
        assert_eq!(reaction.tone, RowTone::Neutral);
    }
}
