// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Stress-singularity labelling (plan 12H §10.5).
//!
//! Two pure, total labellers over numbers a solver run already produced;
//! neither runs a mesh, invents a value, or calls anything "converged":
//!
//! - [`summarize_element_stress`] separates the **global maximum** elemental
//!   von Mises stress from the **maximum away from caller-supplied singular
//!   regions** (sharp corners, point loads, fixed edges, …), and reports
//!   each singular region's own maximum. The caller names the singular
//!   elements; this module does not guess where singularities are. When no
//!   singular regions are supplied, the away-from-singular maximum is
//!   `None` (unavailable) — reporting the global maximum under that label
//!   would be inventing the very distinction §10.5 asks for.
//! - [`assess_peak_stress_growth`] classifies a peak-stress sequence across
//!   mesh-refinement levels (reusing [`ConvergenceSample`], the same level
//!   record `convergence.rs` assesses) as
//!   [`PeakStressGrowth::GrowingWithoutBoundSuspected`],
//!   [`PeakStressGrowth::Settling`], or
//!   [`PeakStressGrowth::InsufficientData`], by the documented rule below.
//!   A sharp-corner peak that keeps growing under refinement is flagged as
//!   suspected-unbounded instead of being reported as a converged value.
//!
//! Averaging: inputs are **elemental** von Mises values in exactly the
//! `postprocess::PostprocessView::element_von_mises_pa` shape
//! (`(element_id, value_pa)` pairs), and every result carries
//! `averaging: AveragingPolicy::Elemental`. No nodal averaging,
//! interpolation, or extrapolation is performed or invented here, so
//! nothing is averaged across material discontinuities.
//!
//! - [`stress_at_distance`] reports the maximum elemental von Mises stress
//!   among elements whose centroid lies at or beyond a caller-supplied
//!   distance from a caller-supplied singular point — the standard
//!   "stress at a defined distance from the singularity" reading, taken
//!   over whole elements rather than interpolated to the distance surface.
//! - [`probe_element_stress`] is the point probe: the elemental value of
//!   the element whose centroid is nearest the query point, with the
//!   centroid distance reported so the reading's spatial offset is never
//!   hidden. It is a nearest-element reading, not an interpolated stress
//!   at the point.
//! - [`stress_at_distance_from_regions`] is the region form of the
//!   distance reading: the maximum elemental von Mises stress among
//!   elements outside every caller-supplied singular region whose
//!   centroid is at or beyond a caller-supplied distance from the
//!   nearest singular-region element centroid. Region members are
//!   excluded at every distance, including zero.
//!
//! Centroids are node-average centroids (arithmetic mean of the element's
//! node coordinates; the exact geometric centroid for Tri3/Tet4).
//! Distances are Euclidean distances from those centroids, in metres.
//!
//! Growth rule (heuristic, stated so it can be argued with): let the last
//! three levels have peaks `p1 < p2 < p3` (strictly increasing) on strictly
//! increasing element counts, with relative increments
//! `g1 = (p2 - p1) / p1` and `g2 = (p3 - p2) / p2`. The peak is
//! `GrowingWithoutBoundSuspected` when `g2 > PEAK_GROWTH_MIN_RELATIVE_INCREASE`
//! (the last refinement still raised the peak materially) **and**
//! `g2 >= PEAK_GROWTH_DECAY_RATIO * g1` (the increments are not decaying
//! geometrically, as they do for a peak approaching a finite limit — at a
//! true singularity the peak grows like a power of `1/h`, so increments
//! persist). Otherwise, with at least three refining levels and a monotonic
//! or falling peak, it is `Settling`. `Settling` means only "no growth
//! evidence in this sequence"; it is **not** a convergence claim, and for a
//! known sharp corner the away-from-singular maximum is the reportable
//! number regardless. Fewer than three levels, non-refining element
//! counts, or a non-monotonic (oscillatory/reversing) peak sequence is
//! `InsufficientData` with the reason named. The rule uses peak values
//! only; unequal refinement ratios between levels weaken the inference and
//! are not corrected for.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::convergence::ConvergenceSample;
use crate::mesh::StructMesh;
use crate::postprocess::AveragingPolicy;

/// Minimum relative peak increase on the last refinement step for the
/// growth classification to consider the peak still materially rising
/// (1%). Below this, growth is indistinguishable from settling noise for
/// labelling purposes.
pub const PEAK_GROWTH_MIN_RELATIVE_INCREASE: f64 = 0.01;
/// Increments of a peak approaching a finite limit decay step over step;
/// if the last relative increment is at least this fraction (one half) of
/// the previous one, the increments are not decaying geometrically.
pub const PEAK_GROWTH_DECAY_RATIO: f64 = 0.5;

/// Refusals from the singularity labellers; every message names the field,
/// element, region, or level at fault.
#[derive(Debug, Error, Clone, PartialEq)]
pub enum StressSingularityError {
    #[error("field '{field}': {reason}")]
    InvalidInput { field: &'static str, reason: String },
}

fn invalid(field: &'static str, reason: String) -> StressSingularityError {
    StressSingularityError::InvalidInput { field, reason }
}

/// A caller-named set of elements where stress is expected to be singular
/// or near-singular (e.g. `"sharp corner"`, `"point load"`,
/// `"fixed edge"`). The label is the caller's; the element ids must exist
/// in the mesh and must not repeat within the region. The same element may
/// appear in several regions (a fixed sharp corner is both).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct SingularRegion {
    pub label: String,
    pub element_ids: Vec<usize>,
}

/// One labelled elemental stress peak. Ties resolve to the smallest
/// element id, so the label is deterministic.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct LabelledStressPeak {
    pub element_id: usize,
    pub von_mises_pa: f64,
    /// Singular regions containing this element; empty when it is in none
    /// of the caller-supplied regions.
    #[serde(default)]
    pub singular_region_labels: Vec<String>,
}

/// One singular region's own maximum, reported separately so a singular
/// peak is visible as such instead of hiding inside the global maximum.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct SingularRegionPeak {
    pub label: String,
    pub element_count: usize,
    pub max: LabelledStressPeak,
}

/// §10.5 labelled summary of one elemental von Mises field. See module
/// docs for the averaging statement; `averaging` is always
/// [`AveragingPolicy::Elemental`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct StressSingularitySummary {
    /// Always `"elemental_von_mises_pa"`: the quantity these peaks label.
    pub quantity: String,
    pub averaging: AveragingPolicy,
    pub averaging_note: String,
    pub element_count: usize,
    /// Distinct elements covered by at least one singular region.
    pub singular_element_count: usize,
    /// Maximum over all elements, wherever it sits.
    pub global_max: LabelledStressPeak,
    /// Maximum over elements in no singular region. `None` when no
    /// singular regions were supplied (unavailable, not guessed) or when
    /// every element is in a singular region.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_away_from_singular: Option<LabelledStressPeak>,
    #[serde(default)]
    pub singular_regions: Vec<SingularRegionPeak>,
    pub note: String,
}

/// Exact binding of an elemental von Mises field to a mesh, shared by
/// every labeller in this module: element ids unique on both sides, every
/// mesh element carrying exactly one finite, non-negative value.
/// Mismatched lengths and unknown/missing/duplicate ids are refused by
/// name instead of silently dropping or mis-binding a peak. Returns the
/// values keyed by element id (id-ordered, so ties resolve to the
/// smallest element id everywhere).
fn validated_element_values(
    mesh: &StructMesh,
    element_von_mises_pa: &[(usize, f64)],
) -> Result<BTreeMap<usize, f64>, StressSingularityError> {
    if mesh.elements.is_empty() {
        return Err(invalid(
            "mesh.elements",
            "mesh has 0 elements; there is no stress field to label".to_string(),
        ));
    }
    let mut mesh_ids = BTreeSet::new();
    for element in &mesh.elements {
        if !mesh_ids.insert(element.id) {
            return Err(invalid(
                "mesh.elements",
                format!("duplicate mesh element id {}", element.id),
            ));
        }
    }
    if element_von_mises_pa.len() != mesh.elements.len() {
        return Err(invalid(
            "element_von_mises_pa",
            format!(
                "got {} values for {} mesh elements; lengths must match exactly",
                element_von_mises_pa.len(),
                mesh.elements.len()
            ),
        ));
    }
    let mut values: BTreeMap<usize, f64> = BTreeMap::new();
    for &(element_id, value) in element_von_mises_pa {
        if !value.is_finite() || value < 0.0 {
            return Err(invalid(
                "element_von_mises_pa",
                format!(
                    "element {element_id} von Mises value must be finite and non-negative, got {value}"
                ),
            ));
        }
        if values.insert(element_id, value).is_some() {
            return Err(invalid(
                "element_von_mises_pa",
                format!("duplicate value for element id {element_id}"),
            ));
        }
        if !mesh_ids.contains(&element_id) {
            return Err(invalid(
                "element_von_mises_pa",
                format!("value for unknown element id {element_id} has no mesh element"),
            ));
        }
    }
    for &element_id in &mesh_ids {
        if !values.contains_key(&element_id) {
            return Err(invalid(
                "element_von_mises_pa",
                format!("missing value for mesh element id {element_id}"),
            ));
        }
    }

    Ok(values)
}

/// Exact singular-region binding shared by the region labellers: labels
/// non-empty, every region naming at least one element, no repeat within
/// a region, and every named id present in the mesh. Returns element id
/// -> labels of regions containing it (caller order); an element may sit
/// in several regions. An empty region list is valid here (the summary
/// reports the away maximum as unavailable); callers that cannot proceed
/// without regions refuse that case themselves, by name.
fn validated_region_labels(
    singular_regions: &[SingularRegion],
    mesh_ids: &BTreeSet<usize>,
) -> Result<BTreeMap<usize, Vec<String>>, StressSingularityError> {
    let mut region_labels_by_element: BTreeMap<usize, Vec<String>> = BTreeMap::new();
    for region in singular_regions {
        if region.label.trim().is_empty() {
            return Err(invalid(
                "singular_regions",
                "a singular region has an empty label".to_string(),
            ));
        }
        if region.element_ids.is_empty() {
            return Err(invalid(
                "singular_regions",
                format!("singular region '{}' names no elements", region.label),
            ));
        }
        let mut seen = BTreeSet::new();
        for &element_id in &region.element_ids {
            if !seen.insert(element_id) {
                return Err(invalid(
                    "singular_regions",
                    format!(
                        "singular region '{}' repeats element id {element_id}",
                        region.label
                    ),
                ));
            }
            if !mesh_ids.contains(&element_id) {
                return Err(invalid(
                    "singular_regions",
                    format!(
                        "singular region '{}' names unknown element id {element_id}",
                        region.label
                    ),
                ));
            }
            region_labels_by_element
                .entry(element_id)
                .or_default()
                .push(region.label.clone());
        }
    }
    Ok(region_labels_by_element)
}

/// Labels the global and away-from-singular maxima of an elemental von
/// Mises field.
///
/// Binding is exact, mirroring `postprocess::build_postprocess_view`:
/// element ids must be unique on both sides, every mesh element must have
/// exactly one value, and values must be finite and non-negative —
/// mismatched lengths, unknown/missing/duplicate ids, and non-finite
/// values are refused by name instead of silently dropping or mis-binding
/// a peak. Singular-region ids must exist in the mesh.
pub fn summarize_element_stress(
    mesh: &StructMesh,
    element_von_mises_pa: &[(usize, f64)],
    singular_regions: &[SingularRegion],
) -> Result<StressSingularitySummary, StressSingularityError> {
    let values = validated_element_values(mesh, element_von_mises_pa)?;
    let mesh_ids: BTreeSet<usize> = values.keys().copied().collect();
    let region_labels_by_element = validated_region_labels(singular_regions, &mesh_ids)?;

    // `values` is id-ordered; strictly-greater comparison keeps the
    // smallest id on ties.
    let peak_over = |ids: &dyn Fn(usize) -> bool| -> Option<LabelledStressPeak> {
        let mut best: Option<(usize, f64)> = None;
        for (&element_id, &value) in &values {
            if !ids(element_id) {
                continue;
            }
            if best.is_none_or(|(_, best_value)| value > best_value) {
                best = Some((element_id, value));
            }
        }
        best.map(|(element_id, von_mises_pa)| LabelledStressPeak {
            element_id,
            von_mises_pa,
            singular_region_labels: region_labels_by_element
                .get(&element_id)
                .cloned()
                .unwrap_or_default(),
        })
    };

    let global_max = peak_over(&|_| true).expect("non-empty validated field has a maximum");
    let singular_element_count = region_labels_by_element.len();
    let (max_away_from_singular, note) = if singular_regions.is_empty() {
        (
            None,
            "no singular regions supplied: the away-from-singular maximum is unavailable \
             and the global maximum may sit at a singularity (sharp corner, point load, \
             fixed edge); it must not be reported as a converged stress"
                .to_string(),
        )
    } else {
        match peak_over(&|element_id| !region_labels_by_element.contains_key(&element_id)) {
            Some(away) => (
                Some(away),
                "global maximum and maximum away from the caller-supplied singular \
                 regions are labelled separately; a peak inside a singular region may \
                 grow without bound under refinement and must not be reported as converged"
                    .to_string(),
            ),
            None => (
                None,
                "every element is inside a caller-supplied singular region: no \
                 away-from-singular maximum exists for this mesh"
                    .to_string(),
            ),
        }
    };
    let singular_region_peaks = singular_regions
        .iter()
        .map(|region| {
            let members: BTreeSet<usize> = region.element_ids.iter().copied().collect();
            SingularRegionPeak {
                label: region.label.clone(),
                element_count: region.element_ids.len(),
                max: peak_over(&|element_id| members.contains(&element_id))
                    .expect("validated non-empty region has a maximum"),
            }
        })
        .collect();

    Ok(StressSingularitySummary {
        quantity: "elemental_von_mises_pa".to_string(),
        averaging: AveragingPolicy::Elemental,
        averaging_note: "elemental values only; no nodal averaging or extrapolation is \
                         performed here, so nothing is averaged across material \
                         discontinuities"
            .to_string(),
        element_count: mesh.elements.len(),
        singular_element_count,
        global_max,
        max_away_from_singular,
        singular_regions: singular_region_peaks,
        note,
    })
}

/// Classification of a peak-stress sequence across refinement levels.
/// Serialises kebab-case; none of the labels claims convergence.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum PeakStressGrowth {
    /// Peak still rising materially with non-decaying increments: the
    /// behaviour expected at a singularity. Do not report as converged.
    GrowingWithoutBoundSuspected,
    /// No growth evidence in this sequence. Not a convergence claim.
    Settling,
    /// The sequence cannot support either label; see the reason.
    InsufficientData,
}

/// Result of [`assess_peak_stress_growth`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PeakStressGrowthAssessment {
    pub classification: PeakStressGrowth,
    pub levels: usize,
    /// Signed relative peak change per refinement step, percent:
    /// `(next - previous) / previous * 100`, in level order.
    #[serde(default)]
    pub relative_changes_percent: Vec<f64>,
    /// Why this label, naming the numbers/rule that produced it.
    pub reason: String,
    pub note: String,
}

const GROWTH_NOTE: &str = "peak-stress growth labelling only: 'settling' is not a \
                           convergence claim, and a sharp-corner peak must not be \
                           reported as converged merely because a mesh study completed";

/// Classifies peak von Mises stress across coarse-to-fine refinement
/// levels by the rule in the module docs. Only `label`, `element_count`,
/// and `max_von_mises_pa` of each [`ConvergenceSample`] are read;
/// displacement convergence stays `convergence::assess_convergence`'s job.
///
/// Non-finite or non-positive peaks and empty labels are refused by level
/// and field name. Fewer than three levels, non-refining element counts,
/// and non-monotonic peaks classify as
/// [`PeakStressGrowth::InsufficientData`] rather than erroring: the data
/// is usable, it just cannot support a growth label.
pub fn assess_peak_stress_growth(
    samples: &[ConvergenceSample],
) -> Result<PeakStressGrowthAssessment, StressSingularityError> {
    for (index, sample) in samples.iter().enumerate() {
        if sample.label.trim().is_empty() {
            return Err(invalid(
                "samples",
                format!("level {index} has an empty label"),
            ));
        }
        if !sample.max_von_mises_pa.is_finite() || sample.max_von_mises_pa <= 0.0 {
            return Err(invalid(
                "max_von_mises_pa",
                format!(
                    "level {index} ('{}') has max_von_mises_pa = {}; must be finite and positive",
                    sample.label, sample.max_von_mises_pa
                ),
            ));
        }
        if sample.element_count == 0 {
            return Err(invalid(
                "element_count",
                format!(
                    "level {index} ('{}') has element_count = 0; must be positive",
                    sample.label
                ),
            ));
        }
    }
    let relative_changes_percent: Vec<f64> = samples
        .windows(2)
        .map(|pair| {
            (pair[1].max_von_mises_pa - pair[0].max_von_mises_pa) / pair[0].max_von_mises_pa * 100.0
        })
        .collect();
    let assessment = |classification, reason: String| PeakStressGrowthAssessment {
        classification,
        levels: samples.len(),
        relative_changes_percent: relative_changes_percent.clone(),
        reason,
        note: GROWTH_NOTE.to_string(),
    };

    if samples.len() < 3 {
        return Ok(assessment(
            PeakStressGrowth::InsufficientData,
            format!(
                "growth classification needs at least three refinement levels, got {}",
                samples.len()
            ),
        ));
    }
    let n = samples.len();
    let (coarse, mid, fine) = (&samples[n - 3], &samples[n - 2], &samples[n - 1]);
    if mid.element_count <= coarse.element_count || fine.element_count <= mid.element_count {
        return Ok(assessment(
            PeakStressGrowth::InsufficientData,
            format!(
                "last three levels do not strictly refine in element count ({} -> {} -> {}); \
                 peak growth under refinement cannot be judged",
                coarse.element_count, mid.element_count, fine.element_count
            ),
        ));
    }
    let (p1, p2, p3) = (
        coarse.max_von_mises_pa,
        mid.max_von_mises_pa,
        fine.max_von_mises_pa,
    );
    let g1 = (p2 - p1) / p1;
    let g2 = (p3 - p2) / p2;
    if p2 > p1 && p3 > p2 {
        if g2 > PEAK_GROWTH_MIN_RELATIVE_INCREASE && g2 >= PEAK_GROWTH_DECAY_RATIO * g1 {
            return Ok(assessment(
                PeakStressGrowth::GrowingWithoutBoundSuspected,
                format!(
                    "peak stress rises on both of the last refinements ({p1:.6e} -> {p2:.6e} \
                     -> {p3:.6e} Pa) with non-decaying relative increments \
                     ({:.2}% then {:.2}%); this is the behaviour expected at a stress \
                     singularity, so the peak is suspected to grow without bound under \
                     further refinement",
                    g1 * 100.0,
                    g2 * 100.0
                ),
            ));
        }
        return Ok(assessment(
            PeakStressGrowth::Settling,
            format!(
                "peak stress rises on both of the last refinements but the relative \
                 increments decay or are immaterial ({:.2}% then {:.2}%); no \
                 unbounded-growth evidence in this sequence",
                g1 * 100.0,
                g2 * 100.0
            ),
        ));
    }
    if p3 <= p2 && p2 <= p1 {
        return Ok(assessment(
            PeakStressGrowth::Settling,
            format!(
                "peak stress does not rise under refinement ({p1:.6e} -> {p2:.6e} -> \
                 {p3:.6e} Pa); no unbounded-growth evidence in this sequence"
            ),
        ));
    }
    Ok(assessment(
        PeakStressGrowth::InsufficientData,
        format!(
            "peak stress sequence is non-monotonic ({p1:.6e} -> {p2:.6e} -> {p3:.6e} Pa); \
             oscillatory or reversing peaks support neither a growth nor a settling label"
        ),
    ))
}

/// Node-average centroid of every mesh element, keyed by element id.
/// Refuses by name an element with no nodes, a node index outside the
/// mesh, or a non-finite node coordinate: a centroid computed from any of
/// those would silently misplace the element.
fn element_centroids_m(
    mesh: &StructMesh,
) -> Result<BTreeMap<usize, [f64; 3]>, StressSingularityError> {
    let mut centroids = BTreeMap::new();
    for element in &mesh.elements {
        if element.nodes.is_empty() {
            return Err(invalid(
                "mesh.elements",
                format!("element {} has no nodes; it has no centroid", element.id),
            ));
        }
        let mut sum = [0.0; 3];
        for &node in &element.nodes {
            let coords = mesh.nodes.get(node).ok_or_else(|| {
                invalid(
                    "mesh.elements",
                    format!(
                        "element {} references node index {node}, but the mesh has {} nodes",
                        element.id,
                        mesh.nodes.len()
                    ),
                )
            })?;
            if coords.iter().any(|c| !c.is_finite()) {
                return Err(invalid(
                    "mesh.nodes",
                    format!(
                        "node {node} (element {}) has a non-finite coordinate {coords:?}",
                        element.id
                    ),
                ));
            }
            for axis in 0..3 {
                sum[axis] += coords[axis];
            }
        }
        let n = element.nodes.len() as f64;
        centroids.insert(element.id, [sum[0] / n, sum[1] / n, sum[2] / n]);
    }
    Ok(centroids)
}

fn distance_m(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

fn require_finite_point(
    field: &'static str,
    point_m: [f64; 3],
) -> Result<(), StressSingularityError> {
    if point_m.iter().any(|c| !c.is_finite()) {
        return Err(invalid(
            field,
            format!("point must be finite in every coordinate, got {point_m:?}"),
        ));
    }
    Ok(())
}

const CENTROID_NOTE: &str = "elemental von Mises value of a whole element, located by its \
                             node-average centroid; no nodal averaging or interpolation \
                             is performed, so nothing is averaged across material \
                             discontinuities";

/// §10.5 stress-at-distance reading: the maximum elemental von Mises
/// stress among elements whose centroid is at or beyond
/// `min_distance_m` from the singular point. See
/// [`stress_at_distance`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct StressAtDistance {
    /// Always `"elemental_von_mises_pa"`: the quantity this reading labels.
    pub quantity: String,
    pub averaging: AveragingPolicy,
    pub averaging_note: String,
    /// Caller-supplied singular point the distance is measured from.
    pub singular_point_m: [f64; 3],
    /// Caller-supplied minimum centroid distance, metres.
    pub min_distance_m: f64,
    pub element_count: usize,
    /// Elements whose centroid distance is `>= min_distance_m`.
    pub eligible_element_count: usize,
    /// Element carrying the reported maximum (smallest id on ties).
    pub element_id: usize,
    /// Node-average centroid of that element, metres.
    pub centroid_m: [f64; 3],
    /// Centroid distance from the singular point, metres; always
    /// `>= min_distance_m`.
    pub distance_m: f64,
    pub von_mises_pa: f64,
    pub note: String,
}

/// Maximum elemental von Mises stress at or beyond a defined distance
/// from a singular point (§10.5).
///
/// The caller names the singular point (sharp corner, point load, fixed
/// edge, …) and the distance; this function does not guess either. An
/// element is eligible when its node-average centroid distance from the
/// point is `>= min_distance_m` (the boundary is included), and the
/// reported value is that whole element's elemental stress — it is not
/// interpolated onto the distance surface, and elements straddling the
/// distance are judged by centroid alone. That centroid rule is stated
/// in the result's `note` so the reading is never mistaken for a
/// surface-interpolated stress.
///
/// Binding is exact, as in [`summarize_element_stress`]. Refused by name:
/// a non-finite singular point, a negative or non-finite
/// `min_distance_m`, an empty element set, and — distinctly — no element
/// at or beyond the distance (the refusal names the farthest centroid
/// distance, so the caller can see by how much the distance overshoots
/// the mesh).
pub fn stress_at_distance(
    mesh: &StructMesh,
    element_von_mises_pa: &[(usize, f64)],
    singular_point_m: [f64; 3],
    min_distance_m: f64,
) -> Result<StressAtDistance, StressSingularityError> {
    require_finite_point("singular_point_m", singular_point_m)?;
    if !min_distance_m.is_finite() || min_distance_m < 0.0 {
        return Err(invalid(
            "min_distance_m",
            format!("distance must be finite and non-negative, got {min_distance_m}"),
        ));
    }
    let values = validated_element_values(mesh, element_von_mises_pa)?;
    let centroids = element_centroids_m(mesh)?;

    let mut eligible_element_count = 0usize;
    let mut farthest_m = 0.0f64;
    // Id-ordered iteration; strictly-greater keeps the smallest id on ties.
    let mut best: Option<(usize, [f64; 3], f64, f64)> = None;
    for (&element_id, &value) in &values {
        let centroid = centroids[&element_id];
        let distance = distance_m(centroid, singular_point_m);
        farthest_m = farthest_m.max(distance);
        if distance < min_distance_m {
            continue;
        }
        eligible_element_count += 1;
        if best.is_none_or(|(_, _, _, best_value)| value > best_value) {
            best = Some((element_id, centroid, distance, value));
        }
    }
    let Some((element_id, centroid_m, distance, von_mises_pa)) = best else {
        return Err(invalid(
            "min_distance_m",
            format!(
                "no element centroid lies at or beyond {min_distance_m} m from the \
                 singular point {singular_point_m:?}; the farthest centroid is \
                 {farthest_m} m away, so there is no stress-at-distance reading \
                 for this mesh at that distance"
            ),
        ));
    };
    Ok(StressAtDistance {
        quantity: "elemental_von_mises_pa".to_string(),
        averaging: AveragingPolicy::Elemental,
        averaging_note: CENTROID_NOTE.to_string(),
        singular_point_m,
        min_distance_m,
        element_count: values.len(),
        eligible_element_count,
        element_id,
        centroid_m,
        distance_m: distance,
        von_mises_pa,
        note: "maximum elemental stress among elements whose centroid is at or beyond \
               the caller-supplied distance from the singular point; elements are \
               judged by centroid alone and the value is not interpolated onto the \
               distance surface, so a singular peak inside the distance is excluded \
               but the reading remains mesh-dependent"
            .to_string(),
    })
}

/// §10.5 point stress probe reading: the elemental von Mises stress of
/// the element whose centroid is nearest the query point. See
/// [`probe_element_stress`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct StressProbe {
    /// Always `"elemental_von_mises_pa"`: the quantity this reading labels.
    pub quantity: String,
    pub averaging: AveragingPolicy,
    pub averaging_note: String,
    /// Caller-supplied query point.
    pub query_point_m: [f64; 3],
    /// Nearest element by centroid (smallest id on ties).
    pub element_id: usize,
    /// Node-average centroid of that element, metres.
    pub centroid_m: [f64; 3],
    /// Distance from the query point to that centroid, metres: the
    /// spatial offset of the reading from the point asked about.
    pub distance_m: f64,
    pub von_mises_pa: f64,
    pub note: String,
}

/// Point stress probe (§10.5): the elemental von Mises stress of the
/// element whose node-average centroid is nearest `query_point_m`.
///
/// This is a nearest-element reading, honestly labelled: the value is
/// the whole element's elemental stress, not a stress interpolated to
/// the query point, and `distance_m` reports how far the element's
/// centroid sits from the point so a coarse-mesh offset is visible
/// rather than hidden. No nodal averaging is invented.
///
/// Binding is exact, as in [`summarize_element_stress`]. Refused by
/// name: a non-finite query point and an empty element set (plus the
/// shared binding and centroid refusals).
pub fn probe_element_stress(
    mesh: &StructMesh,
    element_von_mises_pa: &[(usize, f64)],
    query_point_m: [f64; 3],
) -> Result<StressProbe, StressSingularityError> {
    require_finite_point("query_point_m", query_point_m)?;
    let values = validated_element_values(mesh, element_von_mises_pa)?;
    let centroids = element_centroids_m(mesh)?;

    // Id-ordered iteration; strictly-smaller keeps the smallest id on ties.
    let mut best: Option<(usize, [f64; 3], f64, f64)> = None;
    for (&element_id, &value) in &values {
        let centroid = centroids[&element_id];
        let distance = distance_m(centroid, query_point_m);
        if best.is_none_or(|(_, _, best_distance, _)| distance < best_distance) {
            best = Some((element_id, centroid, distance, value));
        }
    }
    let (element_id, centroid_m, distance, von_mises_pa) =
        best.expect("non-empty validated field has a nearest element");
    Ok(StressProbe {
        quantity: "elemental_von_mises_pa".to_string(),
        averaging: AveragingPolicy::Elemental,
        averaging_note: CENTROID_NOTE.to_string(),
        query_point_m,
        element_id,
        centroid_m,
        distance_m: distance,
        von_mises_pa,
        note: "nearest-element probe: the elemental stress of the element whose \
               centroid is closest to the query point, at the reported centroid \
               distance; not interpolated to the point and not nodally averaged"
            .to_string(),
    })
}

/// §10.5 stress-at-distance-from-regions reading: the maximum elemental
/// von Mises stress among elements outside every singular region whose
/// centroid is at or beyond `min_distance_m` from the nearest
/// singular-region element centroid. See
/// [`stress_at_distance_from_regions`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct StressAtDistanceFromRegions {
    /// Always `"elemental_von_mises_pa"`: the quantity this reading labels.
    pub quantity: String,
    pub averaging: AveragingPolicy,
    pub averaging_note: String,
    /// Caller-supplied singular region labels, in caller order.
    pub singular_region_labels: Vec<String>,
    /// Distinct elements covered by at least one singular region.
    pub singular_element_count: usize,
    /// Caller-supplied minimum centroid distance from the nearest
    /// singular-region element centroid, metres.
    pub min_distance_m: f64,
    pub element_count: usize,
    /// Non-singular elements whose nearest-singular-centroid distance is
    /// `>= min_distance_m`.
    pub eligible_element_count: usize,
    /// Element carrying the reported maximum (smallest id on ties).
    pub element_id: usize,
    /// Node-average centroid of that element, metres.
    pub centroid_m: [f64; 3],
    /// Singular-region element whose centroid is nearest the reported
    /// element (smallest id on ties).
    pub nearest_singular_element_id: usize,
    /// Centroid distance to that nearest singular element, metres;
    /// always `>= min_distance_m`.
    pub distance_m: f64,
    pub von_mises_pa: f64,
    pub note: String,
}

/// Maximum elemental von Mises stress at or beyond a defined distance
/// from caller-supplied singular regions (§10.5).
///
/// The region form of [`stress_at_distance`], for singularities that are
/// a set of elements (a fixed edge, a sharp-corner patch) rather than one
/// point. An element is eligible when it belongs to no singular region
/// **and** its node-average centroid is at least `min_distance_m` from
/// the centroid of every singular-region element (the boundary is
/// included). Region members are excluded at every distance, including
/// zero — unlike the point form, where zero distance admits the singular
/// element itself, here the caller has named the singular elements and
/// they never carry the away-from-singular reading. The reported value
/// is the whole eligible element's elemental stress, judged by centroid
/// alone and not interpolated onto the distance surface; the distance is
/// centroid-to-centroid, so an element physically touching a singular
/// element can still be eligible when their centroids are far enough
/// apart. That rule is stated in the result's `note`.
///
/// Binding is exact, as in [`summarize_element_stress`]. Refused by
/// name: a negative or non-finite `min_distance_m`, no singular regions
/// supplied (there is nothing to measure distance from — use
/// [`stress_at_distance`] for a singular point), the shared region and
/// value binding refusals, every element inside a singular region, and
/// no non-singular element at or beyond the distance (the refusal names
/// the farthest non-singular centroid distance from the regions).
pub fn stress_at_distance_from_regions(
    mesh: &StructMesh,
    element_von_mises_pa: &[(usize, f64)],
    singular_regions: &[SingularRegion],
    min_distance_m: f64,
) -> Result<StressAtDistanceFromRegions, StressSingularityError> {
    if !min_distance_m.is_finite() || min_distance_m < 0.0 {
        return Err(invalid(
            "min_distance_m",
            format!("distance must be finite and non-negative, got {min_distance_m}"),
        ));
    }
    if singular_regions.is_empty() {
        return Err(invalid(
            "singular_regions",
            "no singular regions supplied: there is no singular element to measure \
             distance from, so the away-from-singular reading is unavailable rather \
             than guessed; use stress_at_distance for a singular point"
                .to_string(),
        ));
    }
    let values = validated_element_values(mesh, element_von_mises_pa)?;
    let mesh_ids: BTreeSet<usize> = values.keys().copied().collect();
    let region_labels_by_element = validated_region_labels(singular_regions, &mesh_ids)?;
    let centroids = element_centroids_m(mesh)?;
    // Id-ordered singular centroids; strictly-smaller nearest comparison
    // keeps the smallest singular id on ties.
    let singular_centroids: Vec<(usize, [f64; 3])> = region_labels_by_element
        .keys()
        .map(|&element_id| (element_id, centroids[&element_id]))
        .collect();

    let mut eligible_element_count = 0usize;
    let mut non_singular_count = 0usize;
    let mut farthest_m = 0.0f64;
    // Id-ordered iteration; strictly-greater keeps the smallest id on ties.
    let mut best: Option<(usize, [f64; 3], usize, f64, f64)> = None;
    for (&element_id, &value) in &values {
        if region_labels_by_element.contains_key(&element_id) {
            continue;
        }
        non_singular_count += 1;
        let centroid = centroids[&element_id];
        let mut nearest: Option<(usize, f64)> = None;
        for &(singular_id, singular_centroid) in &singular_centroids {
            let distance = distance_m(centroid, singular_centroid);
            if nearest.is_none_or(|(_, best_distance)| distance < best_distance) {
                nearest = Some((singular_id, distance));
            }
        }
        let (nearest_singular_element_id, distance) =
            nearest.expect("non-empty validated regions have a nearest singular element");
        farthest_m = farthest_m.max(distance);
        if distance < min_distance_m {
            continue;
        }
        eligible_element_count += 1;
        if best.is_none_or(|(_, _, _, _, best_value)| value > best_value) {
            best = Some((
                element_id,
                centroid,
                nearest_singular_element_id,
                distance,
                value,
            ));
        }
    }
    if non_singular_count == 0 {
        return Err(invalid(
            "singular_regions",
            "every element is inside a caller-supplied singular region: no \
             away-from-singular stress-at-distance reading exists for this mesh"
                .to_string(),
        ));
    }
    let Some((element_id, centroid_m, nearest_singular_element_id, distance, von_mises_pa)) = best
    else {
        return Err(invalid(
            "min_distance_m",
            format!(
                "no non-singular element centroid lies at or beyond {min_distance_m} m \
                 from the nearest singular-region element centroid; the farthest \
                 non-singular centroid is {farthest_m} m away, so there is no \
                 stress-at-distance reading for this mesh at that distance"
            ),
        ));
    };
    Ok(StressAtDistanceFromRegions {
        quantity: "elemental_von_mises_pa".to_string(),
        averaging: AveragingPolicy::Elemental,
        averaging_note: CENTROID_NOTE.to_string(),
        singular_region_labels: singular_regions
            .iter()
            .map(|region| region.label.clone())
            .collect(),
        singular_element_count: region_labels_by_element.len(),
        min_distance_m,
        element_count: values.len(),
        eligible_element_count,
        element_id,
        centroid_m,
        nearest_singular_element_id,
        distance_m: distance,
        von_mises_pa,
        note: "maximum elemental stress among elements outside every singular region \
               whose centroid is at or beyond the caller-supplied distance from the \
               nearest singular-region element centroid; region members are excluded \
               at every distance, elements are judged by centroid alone, and the value \
               is not interpolated onto the distance surface, so the reading remains \
               mesh-dependent"
            .to_string(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::{ElementKind, ElementRecord};
    use std::collections::HashMap;

    fn mesh_with_elements(count: usize) -> StructMesh {
        StructMesh {
            nodes: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            elements: (0..count)
                .map(|id| ElementRecord {
                    id,
                    kind: ElementKind::Tri3,
                    nodes: vec![0, 1, 2],
                    physical_tag: None,
                })
                .collect(),
            node_sets: HashMap::new(),
            element_sets: HashMap::new(),
        }
    }

    fn sample(label: &str, element_count: usize, peak_pa: f64) -> ConvergenceSample {
        ConvergenceSample {
            label: label.to_string(),
            element_count,
            node_count: element_count / 2 + 1,
            max_displacement_m: 1.0e-3,
            max_von_mises_pa: peak_pa,
            study_hash: None,
            peak_centroid_m: None,
            characteristic_size_m: None,
        }
    }

    #[test]
    fn summary_separates_global_from_away_from_singular() {
        let mesh = mesh_with_elements(5);
        // Global peak (900) sits in the sharp-corner element 4; the
        // away-from-singular peak is element 2 at 300.
        let values = vec![(0, 100.0), (1, 200.0), (2, 300.0), (3, 250.0), (4, 900.0)];
        let regions = vec![SingularRegion {
            label: "sharp corner".to_string(),
            element_ids: vec![4],
        }];
        let summary = summarize_element_stress(&mesh, &values, &regions).unwrap();
        assert_eq!(summary.quantity, "elemental_von_mises_pa");
        assert_eq!(summary.averaging, AveragingPolicy::Elemental);
        assert!(summary.averaging_note.contains("no nodal averaging"));
        assert_eq!(summary.global_max.element_id, 4);
        assert_eq!(summary.global_max.von_mises_pa, 900.0);
        assert_eq!(
            summary.global_max.singular_region_labels,
            vec!["sharp corner".to_string()]
        );
        let away = summary.max_away_from_singular.unwrap();
        assert_eq!(away.element_id, 2);
        assert_eq!(away.von_mises_pa, 300.0);
        assert!(away.singular_region_labels.is_empty());
        assert_eq!(summary.singular_element_count, 1);
        assert_eq!(summary.singular_regions.len(), 1);
        assert_eq!(summary.singular_regions[0].max.element_id, 4);
        assert_eq!(summary.singular_regions[0].element_count, 1);
    }

    #[test]
    fn summary_without_singular_regions_leaves_away_unavailable() {
        let mesh = mesh_with_elements(3);
        let values = vec![(0, 100.0), (1, 500.0), (2, 200.0)];
        let summary = summarize_element_stress(&mesh, &values, &[]).unwrap();
        assert_eq!(summary.global_max.element_id, 1);
        // Not guessed: no regions supplied, so no away-from-singular label.
        assert_eq!(summary.max_away_from_singular, None);
        assert!(summary.note.contains("unavailable"), "{}", summary.note);
        assert_eq!(summary.singular_element_count, 0);
    }

    #[test]
    fn summary_all_elements_singular_has_no_away_maximum() {
        let mesh = mesh_with_elements(2);
        let values = vec![(0, 100.0), (1, 200.0)];
        let regions = vec![
            SingularRegion {
                label: "fixed edge".to_string(),
                element_ids: vec![0, 1],
            },
            SingularRegion {
                label: "point load".to_string(),
                element_ids: vec![1],
            },
        ];
        let summary = summarize_element_stress(&mesh, &values, &regions).unwrap();
        assert_eq!(summary.max_away_from_singular, None);
        assert_eq!(summary.singular_element_count, 2);
        // Element 1 is in both regions and says so.
        assert_eq!(
            summary.global_max.singular_region_labels,
            vec!["fixed edge".to_string(), "point load".to_string()]
        );
        assert_eq!(summary.singular_regions.len(), 2);
    }

    #[test]
    fn summary_refuses_nonfinite_mismatched_and_unknown_inputs_by_name() {
        let mesh = mesh_with_elements(3);
        // Non-finite value.
        let err =
            summarize_element_stress(&mesh, &[(0, 100.0), (1, f64::INFINITY), (2, 200.0)], &[])
                .unwrap_err();
        assert!(err.to_string().contains("element 1"), "{err}");
        // Negative value.
        let err =
            summarize_element_stress(&mesh, &[(0, 100.0), (1, -5.0), (2, 200.0)], &[]).unwrap_err();
        assert!(err.to_string().contains("element 1"), "{err}");
        // Mismatched length.
        let err = summarize_element_stress(&mesh, &[(0, 100.0), (1, 200.0)], &[]).unwrap_err();
        assert!(err.to_string().contains("2 values for 3"), "{err}");
        // Unknown element id (right length, wrong ids).
        let err = summarize_element_stress(&mesh, &[(0, 100.0), (1, 200.0), (9, 300.0)], &[])
            .unwrap_err();
        assert!(err.to_string().contains("unknown element id 9"), "{err}");
        // Duplicate value id.
        let err = summarize_element_stress(&mesh, &[(0, 100.0), (1, 200.0), (1, 300.0)], &[])
            .unwrap_err();
        assert!(err.to_string().contains("duplicate"), "{err}");
        // Singular region naming an unknown element.
        let regions = vec![SingularRegion {
            label: "sharp corner".to_string(),
            element_ids: vec![7],
        }];
        let err = summarize_element_stress(&mesh, &[(0, 100.0), (1, 200.0), (2, 300.0)], &regions)
            .unwrap_err();
        assert!(err.to_string().contains("sharp corner"), "{err}");
        assert!(err.to_string().contains("element id 7"), "{err}");
    }

    #[test]
    fn growth_flags_persistently_rising_peak() {
        // Increments 30% then ~27%: not decaying -> suspected unbounded.
        let samples = vec![
            sample("coarse", 1_000, 100.0e6),
            sample("medium", 8_000, 130.0e6),
            sample("fine", 64_000, 165.0e6),
        ];
        let assessment = assess_peak_stress_growth(&samples).unwrap();
        assert_eq!(
            assessment.classification,
            PeakStressGrowth::GrowingWithoutBoundSuspected
        );
        assert_eq!(assessment.levels, 3);
        assert_eq!(assessment.relative_changes_percent.len(), 2);
        assert!(
            assessment.reason.contains("singularity"),
            "{}",
            assessment.reason
        );
        assert!(assessment.note.contains("not a"), "{}", assessment.note);
        // Serialised label is the explicit kebab-case name.
        let json = serde_json::to_string(&assessment).unwrap();
        assert!(
            json.contains(r#""classification":"growing-without-bound-suspected""#),
            "{json}"
        );
    }

    #[test]
    fn growth_settling_series_is_not_flagged() {
        // Increments 10% then ~4.5%: decaying -> settling, not flagged.
        let samples = vec![
            sample("coarse", 1_000, 100.0e6),
            sample("medium", 8_000, 110.0e6),
            sample("fine", 64_000, 115.0e6),
        ];
        let assessment = assess_peak_stress_growth(&samples).unwrap();
        assert_eq!(assessment.classification, PeakStressGrowth::Settling);
        // Falling peak also settles (no growth evidence), never "converged".
        let falling = vec![
            sample("coarse", 1_000, 120.0e6),
            sample("medium", 8_000, 110.0e6),
            sample("fine", 64_000, 105.0e6),
        ];
        let assessment = assess_peak_stress_growth(&falling).unwrap();
        assert_eq!(assessment.classification, PeakStressGrowth::Settling);
        assert!(
            !assessment.reason.contains("converged"),
            "{}",
            assessment.reason
        );
    }

    #[test]
    fn growth_insufficient_data_cases() {
        // Fewer than three levels.
        let two = vec![
            sample("coarse", 1_000, 100.0e6),
            sample("fine", 8_000, 200.0e6),
        ];
        let assessment = assess_peak_stress_growth(&two).unwrap();
        assert_eq!(
            assessment.classification,
            PeakStressGrowth::InsufficientData
        );
        assert!(assessment.reason.contains("three"), "{}", assessment.reason);
        // Non-refining element counts.
        let flat = vec![
            sample("a", 8_000, 100.0e6),
            sample("b", 8_000, 130.0e6),
            sample("c", 8_000, 165.0e6),
        ];
        let assessment = assess_peak_stress_growth(&flat).unwrap();
        assert_eq!(
            assessment.classification,
            PeakStressGrowth::InsufficientData
        );
        // Oscillatory peak.
        let oscillatory = vec![
            sample("coarse", 1_000, 100.0e6),
            sample("medium", 8_000, 130.0e6),
            sample("fine", 64_000, 110.0e6),
        ];
        let assessment = assess_peak_stress_growth(&oscillatory).unwrap();
        assert_eq!(
            assessment.classification,
            PeakStressGrowth::InsufficientData
        );
        assert!(
            assessment.reason.contains("non-monotonic"),
            "{}",
            assessment.reason
        );
    }

    #[test]
    fn growth_refuses_nonfinite_peak_by_name() {
        let samples = vec![
            sample("coarse", 1_000, 100.0e6),
            sample("medium", 8_000, f64::NAN),
            sample("fine", 64_000, 165.0e6),
        ];
        let err = assess_peak_stress_growth(&samples).unwrap_err();
        assert!(err.to_string().contains("max_von_mises_pa"), "{err}");
        assert!(err.to_string().contains("medium"), "{err}");
    }

    /// Five Tri3 elements whose node-average centroids sit exactly at
    /// `(i, 0, 0)` for `i = 0..5` (nodes `(i-1,-1,0)`, `(i+2,-1,0)`,
    /// `(i-1,2,0)`), with a singular peak of 900 Pa at the origin decaying
    /// along +x: 900, 500, 300, 200, 100.
    fn centroid_row_mesh() -> (StructMesh, Vec<(usize, f64)>) {
        let mut nodes = Vec::new();
        let mut elements = Vec::new();
        for i in 0..5usize {
            let cx = i as f64;
            let base = nodes.len();
            nodes.push([cx - 1.0, -1.0, 0.0]);
            nodes.push([cx + 2.0, -1.0, 0.0]);
            nodes.push([cx - 1.0, 2.0, 0.0]);
            elements.push(ElementRecord {
                id: i,
                kind: ElementKind::Tri3,
                nodes: vec![base, base + 1, base + 2],
                physical_tag: None,
            });
        }
        let mesh = StructMesh {
            nodes,
            elements,
            node_sets: HashMap::new(),
            element_sets: HashMap::new(),
        };
        let values = vec![(0, 900.0), (1, 500.0), (2, 300.0), (3, 200.0), (4, 100.0)];
        (mesh, values)
    }

    #[test]
    fn stress_at_distance_excludes_the_singular_peak() {
        let (mesh, values) = centroid_row_mesh();
        // Distance 2 m from the origin: centroids at 2, 3, 4 m are
        // eligible; the 900 Pa singular peak and the 500 Pa element are
        // inside the distance and excluded. The winner sits exactly on
        // the boundary (distance == threshold is included).
        let reading = stress_at_distance(&mesh, &values, [0.0, 0.0, 0.0], 2.0).unwrap();
        assert_eq!(reading.quantity, "elemental_von_mises_pa");
        assert_eq!(reading.averaging, AveragingPolicy::Elemental);
        assert!(reading.averaging_note.contains("no nodal averaging"));
        assert_eq!(reading.element_id, 2);
        assert_eq!(reading.von_mises_pa, 300.0);
        assert_eq!(reading.centroid_m, [2.0, 0.0, 0.0]);
        assert_eq!(reading.distance_m, 2.0);
        assert_eq!(reading.eligible_element_count, 3);
        assert_eq!(reading.element_count, 5);
        assert!(
            reading.note.contains("not interpolated"),
            "{}",
            reading.note
        );
        // Zero distance admits every element, so the singular peak itself
        // is the reading — the caller asked for no exclusion.
        let reading = stress_at_distance(&mesh, &values, [0.0, 0.0, 0.0], 0.0).unwrap();
        assert_eq!(reading.element_id, 0);
        assert_eq!(reading.von_mises_pa, 900.0);
        assert_eq!(reading.distance_m, 0.0);
        assert_eq!(reading.eligible_element_count, 5);
    }

    #[test]
    fn stress_at_distance_measures_euclidean_centroid_distance() {
        let (mesh, values) = centroid_row_mesh();
        // Singular point (0,3,4): centroid distances are 5 (element 0,
        // 3-4-5 triangle), sqrt(26) ~= 5.10, sqrt(29) ~= 5.39,
        // sqrt(34) ~= 5.83, sqrt(41) ~= 6.40. At 5.3 m only elements
        // 2, 3, 4 are eligible, so the maximum is element 2 at 300 Pa,
        // distance sqrt(29).
        let reading = stress_at_distance(&mesh, &values, [0.0, 3.0, 4.0], 5.3).unwrap();
        assert_eq!(reading.element_id, 2);
        assert_eq!(reading.von_mises_pa, 300.0);
        assert_eq!(reading.eligible_element_count, 3);
        assert!((reading.distance_m - 29.0f64.sqrt()).abs() < 1e-12);
    }

    #[test]
    fn stress_at_distance_refusals_are_named() {
        let (mesh, values) = centroid_row_mesh();
        // Negative and non-finite distances.
        let err = stress_at_distance(&mesh, &values, [0.0, 0.0, 0.0], -1.0).unwrap_err();
        assert!(err.to_string().contains("min_distance_m"), "{err}");
        let err = stress_at_distance(&mesh, &values, [0.0, 0.0, 0.0], f64::NAN).unwrap_err();
        assert!(err.to_string().contains("min_distance_m"), "{err}");
        // Non-finite singular point.
        let err = stress_at_distance(&mesh, &values, [0.0, f64::INFINITY, 0.0], 1.0).unwrap_err();
        assert!(err.to_string().contains("singular_point_m"), "{err}");
        // Beyond the whole mesh: farthest centroid is 4 m from the origin.
        let err = stress_at_distance(&mesh, &values, [0.0, 0.0, 0.0], 4.5).unwrap_err();
        assert!(err.to_string().contains("min_distance_m"), "{err}");
        assert!(err.to_string().contains("farthest centroid is 4"), "{err}");
        // Empty element set.
        let empty = mesh_with_elements(0);
        let err = stress_at_distance(&empty, &[], [0.0, 0.0, 0.0], 1.0).unwrap_err();
        assert!(err.to_string().contains("0 elements"), "{err}");
        // Non-finite stress value keeps the shared binding refusal.
        let bad = vec![
            (0, 900.0),
            (1, f64::NAN),
            (2, 300.0),
            (3, 200.0),
            (4, 100.0),
        ];
        let err = stress_at_distance(&mesh, &bad, [0.0, 0.0, 0.0], 1.0).unwrap_err();
        assert!(err.to_string().contains("element 1"), "{err}");
    }

    #[test]
    fn probe_picks_nearest_centroid_and_reports_distance() {
        let (mesh, values) = centroid_row_mesh();
        // Query 2.25 m along the row: nearest centroid is element 2 at
        // exactly 0.25 m, carrying 300 Pa.
        let probe = probe_element_stress(&mesh, &values, [2.25, 0.0, 0.0]).unwrap();
        assert_eq!(probe.quantity, "elemental_von_mises_pa");
        assert_eq!(probe.averaging, AveragingPolicy::Elemental);
        assert_eq!(probe.element_id, 2);
        assert_eq!(probe.von_mises_pa, 300.0);
        assert_eq!(probe.centroid_m, [2.0, 0.0, 0.0]);
        assert_eq!(probe.distance_m, 0.25);
        assert!(probe.note.contains("not interpolated"), "{}", probe.note);
        // Off-axis query (0,3,4): element 0's centroid is 5 m away
        // (3-4-5 triangle) and every other centroid is farther.
        let probe = probe_element_stress(&mesh, &values, [0.0, 3.0, 4.0]).unwrap();
        assert_eq!(probe.element_id, 0);
        assert_eq!(probe.von_mises_pa, 900.0);
        assert_eq!(probe.distance_m, 5.0);
        // Exact tie at 2.5 m between elements 2 and 3 resolves to the
        // smallest element id, deterministically.
        let probe = probe_element_stress(&mesh, &values, [2.5, 0.0, 0.0]).unwrap();
        assert_eq!(probe.element_id, 2);
        assert_eq!(probe.distance_m, 0.5);
    }

    #[test]
    fn probe_refusals_are_named() {
        let (mesh, values) = centroid_row_mesh();
        let err = probe_element_stress(&mesh, &values, [f64::NAN, 0.0, 0.0]).unwrap_err();
        assert!(err.to_string().contains("query_point_m"), "{err}");
        let empty = mesh_with_elements(0);
        let err = probe_element_stress(&empty, &[], [0.0, 0.0, 0.0]).unwrap_err();
        assert!(err.to_string().contains("0 elements"), "{err}");
        // An element referencing a node outside the mesh has no centroid
        // and is refused by element and node index, not silently placed.
        let mut broken = centroid_row_mesh().0;
        broken.elements[3].nodes = vec![0, 1, 999];
        let err = probe_element_stress(&broken, &values, [0.0, 0.0, 0.0]).unwrap_err();
        assert!(err.to_string().contains("element 3"), "{err}");
        assert!(err.to_string().contains("node index 999"), "{err}");
    }

    #[test]
    fn stress_at_distance_from_regions_excludes_region_and_near_field() {
        let (mesh, values) = centroid_row_mesh();
        // Singular region = elements 0 and 1 (centroids 0 and 1 m, peaks
        // 900/500 Pa). Non-singular centroids 2, 3, 4 m sit 1, 2, 3 m
        // from the nearest singular centroid (element 1). At 2 m only
        // elements 3 and 4 are eligible (element 3 exactly on the
        // boundary), so the reading is element 3 at 200 Pa — not the
        // 300 Pa element 2, which is inside the distance.
        let regions = vec![SingularRegion {
            label: "fixed edge".to_string(),
            element_ids: vec![0, 1],
        }];
        let reading = stress_at_distance_from_regions(&mesh, &values, &regions, 2.0).unwrap();
        assert_eq!(reading.quantity, "elemental_von_mises_pa");
        assert_eq!(reading.averaging, AveragingPolicy::Elemental);
        assert_eq!(
            reading.singular_region_labels,
            vec!["fixed edge".to_string()]
        );
        assert_eq!(reading.singular_element_count, 2);
        assert_eq!(reading.element_id, 3);
        assert_eq!(reading.von_mises_pa, 200.0);
        assert_eq!(reading.centroid_m, [3.0, 0.0, 0.0]);
        assert_eq!(reading.nearest_singular_element_id, 1);
        assert_eq!(reading.distance_m, 2.0);
        assert_eq!(reading.eligible_element_count, 2);
        assert_eq!(reading.element_count, 5);
        assert!(
            reading.note.contains("not interpolated"),
            "{}",
            reading.note
        );
        // Zero distance still excludes region members (unlike the point
        // form): every non-singular element is eligible and element 2
        // at 300 Pa carries the reading, 1 m from element 1.
        let reading = stress_at_distance_from_regions(&mesh, &values, &regions, 0.0).unwrap();
        assert_eq!(reading.element_id, 2);
        assert_eq!(reading.von_mises_pa, 300.0);
        assert_eq!(reading.nearest_singular_element_id, 1);
        assert_eq!(reading.distance_m, 1.0);
        assert_eq!(reading.eligible_element_count, 3);
    }

    #[test]
    fn stress_at_distance_from_regions_measures_to_nearest_of_several_regions() {
        let (mesh, values) = centroid_row_mesh();
        // Singular regions at both ends (elements 0 and 4, the latter
        // also repeated in a second region: overlap is allowed and
        // counted once). Non-singular centroids 1 and 3 m are 1 m from
        // their nearest singular centroid; element 2 is 2 m from both
        // singular elements, so at 2 m it alone is eligible and the
        // nearest-singular tie resolves to the smallest id.
        let regions = vec![
            SingularRegion {
                label: "sharp corner".to_string(),
                element_ids: vec![0],
            },
            SingularRegion {
                label: "point load".to_string(),
                element_ids: vec![4],
            },
            SingularRegion {
                label: "fixed edge".to_string(),
                element_ids: vec![4],
            },
        ];
        let reading = stress_at_distance_from_regions(&mesh, &values, &regions, 2.0).unwrap();
        assert_eq!(reading.singular_element_count, 2);
        assert_eq!(reading.singular_region_labels.len(), 3);
        assert_eq!(reading.element_id, 2);
        assert_eq!(reading.von_mises_pa, 300.0);
        assert_eq!(reading.nearest_singular_element_id, 0);
        assert_eq!(reading.distance_m, 2.0);
        assert_eq!(reading.eligible_element_count, 1);
    }

    #[test]
    fn stress_at_distance_from_regions_refusals_are_named() {
        let (mesh, values) = centroid_row_mesh();
        let regions = vec![SingularRegion {
            label: "sharp corner".to_string(),
            element_ids: vec![0],
        }];
        // Negative and non-finite distances.
        let err = stress_at_distance_from_regions(&mesh, &values, &regions, -1.0).unwrap_err();
        assert!(err.to_string().contains("min_distance_m"), "{err}");
        let err = stress_at_distance_from_regions(&mesh, &values, &regions, f64::NAN).unwrap_err();
        assert!(err.to_string().contains("min_distance_m"), "{err}");
        // No regions: nothing to measure from, refused not guessed.
        let err = stress_at_distance_from_regions(&mesh, &values, &[], 1.0).unwrap_err();
        assert!(err.to_string().contains("singular_regions"), "{err}");
        assert!(err.to_string().contains("no singular regions"), "{err}");
        // Unknown and repeated region ids keep the shared binding refusal.
        let unknown = vec![SingularRegion {
            label: "sharp corner".to_string(),
            element_ids: vec![99],
        }];
        let err = stress_at_distance_from_regions(&mesh, &values, &unknown, 1.0).unwrap_err();
        assert!(err.to_string().contains("unknown element id 99"), "{err}");
        let repeated = vec![SingularRegion {
            label: "sharp corner".to_string(),
            element_ids: vec![0, 0],
        }];
        let err = stress_at_distance_from_regions(&mesh, &values, &repeated, 1.0).unwrap_err();
        assert!(err.to_string().contains("repeats element id 0"), "{err}");
        // Beyond every non-singular centroid: farthest is element 4,
        // 4 m from singular element 0.
        let err = stress_at_distance_from_regions(&mesh, &values, &regions, 4.5).unwrap_err();
        assert!(err.to_string().contains("min_distance_m"), "{err}");
        assert!(
            err.to_string()
                .contains("farthest non-singular centroid is 4"),
            "{err}"
        );
        // Every element singular: distinct refusal, not a distance one.
        let all = vec![SingularRegion {
            label: "everything".to_string(),
            element_ids: vec![0, 1, 2, 3, 4],
        }];
        let err = stress_at_distance_from_regions(&mesh, &values, &all, 0.0).unwrap_err();
        assert!(err.to_string().contains("every element"), "{err}");
        // Empty element set keeps the shared binding refusal.
        let empty = mesh_with_elements(0);
        let err = stress_at_distance_from_regions(&empty, &[], &regions, 1.0).unwrap_err();
        assert!(err.to_string().contains("0 elements"), "{err}");
    }
}
