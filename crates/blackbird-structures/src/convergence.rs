// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Mesh convergence assessment for structural results.
//!
//! Compares reported peak displacement and peak von Mises stress across at
//! least two mesh refinement levels and reports:
//! - the relative change between the two finest levels (percent),
//! - the observed order of accuracy for a monotonic three-or-more-level
//!   sequence (element-count refinement `h ∝ N^(-1/3)`, solving for the
//!   order from both actual refinement ratios, not assuming equal steps),
//! - a [`ConvergenceStatus`] against a caller criterion: one per quantity
//!   (`displacement_status`, `stress_status`, each judging only its own
//!   change and settledness) plus an overall `status` that is the worse of
//!   the two. Two levels can earn at most `Indicative`, never `Converged`:
//!   a single change figure cannot show a sequence settling, and two copies
//!   of one mesh (equal element counts) are refused outright.
//!
//! This module assesses numbers a solver run produced; it does not run meshes
//! or invent missing levels. A stress peak at a singularity may not converge
//! even while displacement does; the per-quantity statuses keep that visible
//! instead of failing the displacement label for a stress jump, and the
//! report says so in its `note`.

use serde::{Deserialize, Serialize};
use thiserror::Error;

/// One mesh refinement level's reported result.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ConvergenceSample {
    pub label: String,
    pub element_count: usize,
    pub node_count: usize,
    /// Peak displacement magnitude (m). Must be finite and positive.
    pub max_displacement_m: f64,
    /// Peak von Mises stress (Pa). Must be finite and positive.
    pub max_von_mises_pa: f64,
    /// Identity of the study this level belongs to (geometry + material +
    /// boundary conditions + load, hashed by the producer). Levels carrying
    /// different hashes are refused: peaks from different problems do not
    /// form a refinement sequence. `None` on legacy/synthetic samples that
    /// never recorded an identity; a mix of recorded and unrecorded levels
    /// caps the verdict at `Indicative`, since sameness is then unproven.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub study_hash: Option<String>,
    /// Centroid (m) of the element carrying `max_von_mises_pa` on this
    /// level's mesh, when recorded. A peak that migrates further than one
    /// characteristic element size between the two finest levels is not
    /// the same quantity settling, so the stress verdict is capped at
    /// `Indicative` and the move is named in the note.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub peak_centroid_m: Option<[f64; 3]>,
    /// Measured characteristic element size `h` (m) of this level's mesh,
    /// when recorded; the scale for the peak-migration check above.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub characteristic_size_m: Option<f64>,
}

/// Convergence verdict against the caller's criterion.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum ConvergenceStatus {
    Converged,
    /// Inside the criterion, but the evidence cannot carry a convergence
    /// claim: only two levels, an unproven study identity, or a peak that
    /// moved between features. Reported, never upgraded silently.
    Indicative,
    NotConverged,
}

impl ConvergenceStatus {
    /// The worse of two verdicts: `NotConverged` beats `Indicative` beats
    /// `Converged`. Overall statuses are this combination of the
    /// per-quantity statuses.
    pub fn worst(self, other: ConvergenceStatus) -> ConvergenceStatus {
        let rank = |s: ConvergenceStatus| match s {
            ConvergenceStatus::Converged => 0,
            ConvergenceStatus::Indicative => 1,
            ConvergenceStatus::NotConverged => 2,
        };
        if rank(self) >= rank(other) {
            self
        } else {
            other
        }
    }
}

/// Result of [`assess_convergence`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ConvergenceReport {
    pub criterion_percent: f64,
    pub levels: usize,
    pub finest_label: String,
    pub displacement_change_percent: f64,
    pub stress_change_percent: f64,
    /// Observed order from the last three levels; `None` when fewer than
    /// three levels exist or the sequence is not monotonic.
    pub observed_order_displacement: Option<f64>,
    pub observed_order_stress: Option<f64>,
    /// Displacement alone against `criterion_percent`: its own change at or
    /// below the criterion and (for three or more levels) its own sequence
    /// not unsettled. A stress jump does not fail this label.
    pub displacement_status: ConvergenceStatus,
    /// Peak von Mises stress alone against `criterion_percent`, on the same
    /// per-quantity terms as `displacement_status`.
    pub stress_status: ConvergenceStatus,
    /// Overall verdict: the worse of the two per-quantity statuses at
    /// this report's single criterion, so `Converged` only when both are.
    pub status: ConvergenceStatus,
    pub note: String,
}

/// Refusals from [`assess_convergence`]; every message names the level/field.
#[derive(Debug, Error, Clone, PartialEq)]
pub enum ConvergenceError {
    #[error("convergence assessment needs at least two mesh levels, got {0}")]
    TooFewLevels(usize),
    #[error("convergence criterion must be finite and positive, got {0}")]
    BadCriterion(f64),
    #[error("level {index} has an empty label")]
    EmptyLabel { index: usize },
    #[error("level {index} ('{label}') has {field} = {value}; must be finite and positive")]
    BadValue {
        index: usize,
        label: String,
        field: &'static str,
        value: f64,
    },
    #[error(
        "level {index} ('{label}') has {field} = {value}, not refining on the previous \
         level's {previous}; levels must be ordered from coarsest to finest and the \
         element count must strictly increase (two copies of one mesh are not a \
         refinement sequence)"
    )]
    NotRefining {
        index: usize,
        label: String,
        field: &'static str,
        value: usize,
        previous: usize,
    },
    #[error(
        "level {index} ('{label}') carries study_hash '{found}', but earlier levels \
         carry '{expected}'; levels from different geometry/material/boundary \
         conditions do not form one refinement sequence"
    )]
    MismatchedStudy {
        index: usize,
        label: String,
        expected: String,
        found: String,
    },
}

fn validate_samples(samples: &[ConvergenceSample]) -> Result<(), ConvergenceError> {
    if samples.len() < 2 {
        return Err(ConvergenceError::TooFewLevels(samples.len()));
    }
    for (index, sample) in samples.iter().enumerate() {
        let label = sample.label.trim();
        if label.is_empty() {
            return Err(ConvergenceError::EmptyLabel { index });
        }
        for (field, value) in [
            ("max_displacement_m", sample.max_displacement_m),
            ("max_von_mises_pa", sample.max_von_mises_pa),
        ] {
            if !value.is_finite() || value <= 0.0 {
                return Err(ConvergenceError::BadValue {
                    index,
                    label: sample.label.clone(),
                    field,
                    value,
                });
            }
        }
        if sample.element_count == 0 {
            return Err(ConvergenceError::BadValue {
                index,
                label: sample.label.clone(),
                field: "element_count",
                value: 0.0,
            });
        }
        if sample.node_count == 0 {
            return Err(ConvergenceError::BadValue {
                index,
                label: sample.label.clone(),
                field: "node_count",
                value: 0.0,
            });
        }
        if let Some(h) = sample.characteristic_size_m {
            if !h.is_finite() || h <= 0.0 {
                return Err(ConvergenceError::BadValue {
                    index,
                    label: sample.label.clone(),
                    field: "characteristic_size_m",
                    value: h,
                });
            }
        }
        if let Some(centroid) = &sample.peak_centroid_m {
            if !centroid.iter().all(|c| c.is_finite()) {
                return Err(ConvergenceError::BadValue {
                    index,
                    label: sample.label.clone(),
                    field: "peak_centroid_m",
                    value: centroid.iter().copied().find(|c| !c.is_finite()).unwrap_or(f64::NAN),
                });
            }
        }
        if let Some(hash) = &sample.study_hash {
            if hash.trim().is_empty() {
                return Err(ConvergenceError::EmptyLabel { index });
            }
        }
        if index > 0 {
            let previous = &samples[index - 1];
            if sample.element_count <= previous.element_count {
                return Err(ConvergenceError::NotRefining {
                    index,
                    label: sample.label.clone(),
                    field: "element_count",
                    value: sample.element_count,
                    previous: previous.element_count,
                });
            }
            if sample.node_count < previous.node_count {
                return Err(ConvergenceError::NotRefining {
                    index,
                    label: sample.label.clone(),
                    field: "node_count",
                    value: sample.node_count,
                    previous: previous.node_count,
                });
            }
        }
    }
    // One study identity across every level that records one.
    let mut expected: Option<&str> = None;
    for (index, sample) in samples.iter().enumerate() {
        if let Some(hash) = sample.study_hash.as_deref() {
            match expected {
                None => expected = Some(hash),
                Some(e) if e != hash => {
                    return Err(ConvergenceError::MismatchedStudy {
                        index,
                        label: sample.label.clone(),
                        expected: e.to_string(),
                        found: hash.to_string(),
                    });
                }
                Some(_) => {}
            }
        }
    }
    Ok(())
}

/// Observed order of accuracy from the last three levels, or `None` when the
/// last three deltas do not have the same sign or the mesh did not refine in
/// element count. Both actual refinement ratios are used: with
/// `f_i = F + C h_i^p` and `h ∝ N^(-1/3)`, the delta ratio is
/// `|d0/d1| = (r1^p - 1) / (1 - r2^-p)` for `r1 = h_coarse/h_mid` and
/// `r2 = h_mid/h_fine`, which is monotone in `p` and solved by bisection.
/// Assuming `r1 == r2` (the old formula) misreports the order badly when
/// the steps differ (4x then 1.5x in count read p=13.8 for an exact p=2).
fn observed_order(levels: &[(usize, f64)]) -> Option<f64> {
    if levels.len() < 3 {
        return None;
    }
    let n = levels.len();
    let (coarse_n, coarse_v) = levels[n - 3];
    let (mid_n, mid_v) = levels[n - 2];
    let (fine_n, fine_v) = levels[n - 1];
    if !(coarse_n < mid_n && mid_n < fine_n) {
        return None;
    }
    let r1 = (mid_n as f64 / coarse_n as f64).powf(1.0 / 3.0);
    let r2 = (fine_n as f64 / mid_n as f64).powf(1.0 / 3.0);
    observed_order_from_ratios(mid_v - coarse_v, fine_v - mid_v, r1, r2)
}

/// Solve `|d0/d1| = (r1^p - 1) / (1 - r2^-p)` for `p > 0`, where `d0`/`d1`
/// are successive value deltas and `r1`/`r2 > 1` the successive refinement
/// ratios `h_coarse/h_mid` and `h_mid/h_fine`. `None` when the deltas
/// reverse sign, vanish, or their ratio is at/below the `p -> 0` limit
/// `ln r1 / ln r2` (no positive order explains the sequence).
pub(crate) fn observed_order_from_ratios(d0: f64, d1: f64, r1: f64, r2: f64) -> Option<f64> {
    if d0 == 0.0 || d1 == 0.0 || d0.signum() != d1.signum() {
        return None;
    }
    if !(r1.is_finite() && r2.is_finite() && r1 > 1.0 && r2 > 1.0) {
        return None;
    }
    let ratio = (d0 / d1).abs();
    if !ratio.is_finite() || ratio <= r1.ln() / r2.ln() {
        return None;
    }
    let model = |p: f64| (r1.powf(p) - 1.0) / (1.0 - r2.powf(-p));
    let mut lo = 0.0_f64;
    let mut hi = 1.0_f64;
    while model(hi) < ratio {
        hi *= 2.0;
        if hi > 128.0 {
            return None;
        }
    }
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if model(mid) < ratio {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let p = 0.5 * (lo + hi);
    if p.is_finite() && p > 0.0 {
        Some(p)
    } else {
        None
    }
}

/// Assesses a coarse-to-fine sequence of mesh levels.
///
/// Relative change is `|finest - previous| / finest * 100` for each peak
/// value. Each per-quantity status (`displacement_status`, `stress_status`)
/// is `Converged` only when that quantity's own change is at or below
/// `criterion_percent`, its own last change does not grow or reverse sign
/// against the previous one, and at least three levels evidence the
/// sequence; inside the criterion on two levels is `Indicative`. A peak
/// that migrated more than one characteristic element size, or a study
/// identity recorded on only some levels, likewise caps the affected
/// verdict at `Indicative`. The overall `status` is the worse of the two.
pub fn assess_convergence(
    samples: &[ConvergenceSample],
    criterion_percent: f64,
) -> Result<ConvergenceReport, ConvergenceError> {
    if !criterion_percent.is_finite() || criterion_percent <= 0.0 {
        return Err(ConvergenceError::BadCriterion(criterion_percent));
    }
    validate_samples(samples)?;
    let n = samples.len();
    let previous = &samples[n - 2];
    let finest = &samples[n - 1];

    // Values are validated positive, so the finest value is a safe divisor.
    let relative_change = |coarse: f64, fine: f64| (fine - coarse).abs() / fine * 100.0;
    let displacement_change_percent =
        relative_change(previous.max_displacement_m, finest.max_displacement_m);
    let stress_change_percent = relative_change(previous.max_von_mises_pa, finest.max_von_mises_pa);

    let mut notes: Vec<String> = Vec::new();
    let mut displacement_unsettled = false;
    let mut stress_unsettled = false;

    if n >= 3 {
        let d0 = previous.max_displacement_m - samples[n - 3].max_displacement_m;
        let d1 = finest.max_displacement_m - previous.max_displacement_m;
        let s0 = previous.max_von_mises_pa - samples[n - 3].max_von_mises_pa;
        let s1 = finest.max_von_mises_pa - previous.max_von_mises_pa;
        displacement_unsettled =
            d0 != 0.0 && d1 != 0.0 && (d0.signum() != d1.signum() || d1.abs() > d0.abs());
        stress_unsettled =
            s0 != 0.0 && s1 != 0.0 && (s0.signum() != s1.signum() || s1.abs() > s0.abs());
        if displacement_unsettled {
            notes.push(
                "displacement changes grow or reverse sign between the last levels; refining further is not shown to converge"
                    .into(),
            );
        }
        if stress_unsettled {
            notes.push(
                "stress changes grow or reverse sign between the last levels; refining further is not shown to converge"
                    .into(),
            );
        }
    } else {
        notes.push(
            "two-level check only: at most Indicative, observed order and a Converged \
             verdict need at least three levels"
                .into(),
        );
    }
    // Identity recorded on some but not all levels: sameness of the
    // problem across levels is unproven, so no Converged claim.
    let identity_partial = samples.iter().any(|s| s.study_hash.is_some())
        && samples.iter().any(|s| s.study_hash.is_none());
    if identity_partial {
        notes.push(
            "study_hash recorded on only some levels; that every level solved the same \
             geometry/material/boundary conditions is unproven, verdict capped at Indicative"
                .into(),
        );
    }
    // Peak migration between the two finest levels, when both the peak
    // location and a characteristic size were recorded.
    let mut peak_moved = false;
    if let (Some(prev_c), Some(fine_c)) = (previous.peak_centroid_m, finest.peak_centroid_m) {
        let dist = (0..3)
            .map(|k| (fine_c[k] - prev_c[k]).powi(2))
            .sum::<f64>()
            .sqrt();
        match finest.characteristic_size_m.or(previous.characteristic_size_m) {
            Some(h) if dist > h => {
                peak_moved = true;
                notes.push(format!(
                    "peak stress moved {dist:.4} m between the two finest levels, more \
                     than one characteristic element size ({h:.4} m); the peak may sit on \
                     a different feature, stress verdict capped at Indicative"
                ));
            }
            Some(_) => {}
            None => {
                if dist > 0.0 {
                    notes.push(format!(
                        "peak stress centroid moved {dist:.4} m between the two finest \
                         levels, but no characteristic_size_m was recorded to judge the \
                         move against the element size"
                    ));
                }
            }
        }
    }
    // A finest step below 2x in element count is a weak refinement step;
    // visible in the note rather than a hard gate, because measured
    // locally-refined studies legitimately step by less in count while
    // stepping ~1.3x in h (see the filleted Tet10 series in the tests).
    let finest_count_ratio = finest.element_count as f64 / previous.element_count as f64;
    if finest_count_ratio < 2.0 {
        notes.push(format!(
            "finest refinement step is only {finest_count_ratio:.2}x in element count \
             (<2x); treat the change figure as a weak refinement test unless the \
             characteristic size stepped by ~1.3x or more"
        ));
    }
    notes.push(
        "stress peaks at singularities or concentrations may not converge even when displacement does; check both"
            .into(),
    );

    let displacement_levels: Vec<(usize, f64)> = samples
        .iter()
        .map(|s| (s.element_count, s.max_displacement_m))
        .collect();
    let stress_levels: Vec<(usize, f64)> = samples
        .iter()
        .map(|s| (s.element_count, s.max_von_mises_pa))
        .collect();

    let judged = |change_percent: f64, unsettled: bool, capped: bool| {
        if change_percent <= criterion_percent && !unsettled {
            if n >= 3 && !capped {
                ConvergenceStatus::Converged
            } else {
                ConvergenceStatus::Indicative
            }
        } else {
            ConvergenceStatus::NotConverged
        }
    };
    let displacement_status = judged(
        displacement_change_percent,
        displacement_unsettled,
        identity_partial,
    );
    let stress_status = judged(
        stress_change_percent,
        stress_unsettled,
        identity_partial || peak_moved,
    );

    Ok(ConvergenceReport {
        criterion_percent,
        levels: n,
        finest_label: finest.label.clone(),
        displacement_change_percent,
        stress_change_percent,
        observed_order_displacement: observed_order(&displacement_levels),
        observed_order_stress: observed_order(&stress_levels),
        displacement_status,
        stress_status,
        status: displacement_status.worst(stress_status),
        note: notes.join("; "),
    })
}

/// Renders a deterministic Markdown convergence summary with per-quantity
/// verdicts, observed orders, and simple ASCII progress bars. Never alters
/// the report's measured verdict.
pub fn format_convergence_markdown(case_name: &str, report: &ConvergenceReport) -> String {
    let status_label = |s: ConvergenceStatus| match s {
        ConvergenceStatus::Converged => "Converged",
        ConvergenceStatus::Indicative => "Indicative",
        ConvergenceStatus::NotConverged => "NotConverged",
    };
    let bar = |pct: f64, tol: f64| -> String {
        let ratio = if tol > 0.0 {
            (pct / tol).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let filled = (ratio * 10.0).round() as usize;
        format!("[{}{}]", "#".repeat(filled), "-".repeat(10 - filled))
    };
    let ord = |o: Option<f64>| match o {
        Some(p) => format!("{p:.2}"),
        None => "n/a".to_string(),
    };
    format!(
        "### Mesh Convergence Report — `{case_name}`\n\n\
         - **Levels:** {} (finest: `{}`)\n\
         - **Criterion:** {:.3}%\n\
         - **Overall status:** **{}**\n\n\
         | Quantity | Finest Δ (%) | Criterion bar | Observed order | Status |\n\
         |---|---:|---|---:|---|\n\
         | Displacement | {:.3}% | `{}` | {} | {} |\n\
         | Peak stress | {:.3}% | `{}` | {} | {} |\n\n\
         Note: {}\n",
        report.levels,
        report.finest_label,
        report.criterion_percent,
        status_label(report.status),
        report.displacement_change_percent,
        bar(report.displacement_change_percent, report.criterion_percent),
        ord(report.observed_order_displacement),
        status_label(report.displacement_status),
        report.stress_change_percent,
        bar(report.stress_change_percent, report.criterion_percent),
        ord(report.observed_order_stress),
        status_label(report.stress_status),
        report.note,
    )
}

/// Renders a minimal, self-contained SVG convergence chart plotting
/// displacement and peak-stress percent change against the acceptance criterion.
pub fn format_convergence_svg(case_name: &str, report: &ConvergenceReport) -> String {
    let max_val = report
        .displacement_change_percent
        .max(report.stress_change_percent)
        .max(report.criterion_percent)
        .max(1.0);
    let w = 420.0_f64;
    let bar_max = 260.0_f64;
    let scale = bar_max / max_val;
    let u_w = (report.displacement_change_percent * scale).clamp(0.0, bar_max);
    let s_w = (report.stress_change_percent * scale).clamp(0.0, bar_max);
    let crit_x = 130.0 + (report.criterion_percent * scale).clamp(0.0, bar_max);
    let status_colour = |s: ConvergenceStatus| match s {
        ConvergenceStatus::Converged => "#2ea44f",
        ConvergenceStatus::Indicative => "#d29922",
        ConvergenceStatus::NotConverged => "#cf222e",
    };
    let u_col = status_colour(report.displacement_status);
    let s_col = status_colour(report.stress_status);
    format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{w}\" height=\"120\" viewBox=\"0 0 {w} 120\">\
         <rect width=\"{w}\" height=\"120\" fill=\"#0d1117\"/>\
         <text x=\"12\" y=\"22\" fill=\"#e6edf3\" font-family=\"monospace\" font-size=\"12\">{case_name} (tol {tol:.2}%)</text>\
         <text x=\"12\" y=\"52\" fill=\"#c9d1d9\" font-family=\"monospace\" font-size=\"11\">Displacement</text>\
         <rect x=\"130\" y=\"40\" width=\"{u_w:.1}\" height=\"16\" fill=\"{u_col}\"/>\
         <text x=\"130\" y=\"84\" fill=\"#c9d1d9\" font-family=\"monospace\" font-size=\"11\"></text>\
         <text x=\"12\" y=\"86\" fill=\"#c9d1d9\" font-family=\"monospace\" font-size=\"11\">Peak stress</text>\
         <rect x=\"130\" y=\"74\" width=\"{s_w:.1}\" height=\"16\" fill=\"{s_col}\"/>\
         <line x1=\"{crit_x:.1}\" y1=\"34\" x2=\"{crit_x:.1}\" y2=\"100\" stroke=\"#f0883e\" stroke-width=\"2\" stroke-dasharray=\"4,2\"/>\
         </svg>",
        tol = report.criterion_percent
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(label: &str, elements: usize, disp: f64, stress: f64) -> ConvergenceSample {
        ConvergenceSample {
            label: label.into(),
            element_count: elements,
            node_count: elements / 5 + 1,
            max_displacement_m: disp,
            max_von_mises_pa: stress,
            study_hash: None,
            peak_centroid_m: None,
            characteristic_size_m: None,
        }
    }

    #[test]
    fn second_order_refinement_reports_order_two_and_converges() {
        // h = N^(-1/3), value = exact * (1 - h^2) with exact = 100: N = 1000,
        // 8000, 64000 gives h = 0.1, 0.05, 0.025 and values 99, 99.75, 99.9375.
        let levels = vec![
            sample("coarse", 1_000, 99.0, 198.0),
            sample("medium", 8_000, 99.75, 199.5),
            sample("fine", 64_000, 99.9375, 199.875),
        ];
        let report = assess_convergence(&levels, 0.5).unwrap();
        assert_eq!(report.levels, 3);
        assert_eq!(report.finest_label, "fine");
        assert_eq!(report.status, ConvergenceStatus::Converged);
        let disp_order = report.observed_order_displacement.unwrap();
        assert!((disp_order - 2.0).abs() < 1e-9, "{disp_order}");
        let stress_order = report.observed_order_stress.unwrap();
        assert!((stress_order - 2.0).abs() < 1e-9, "{stress_order}");
        // |99.9375 - 99.75| / 99.9375 * 100
        assert!((report.displacement_change_percent - 18.75 / 99.9375).abs() < 1e-9);
        assert!(report.note.contains("singularities"));
    }

    #[test]
    fn two_level_check_reports_change_and_no_order() {
        let levels = vec![
            sample("coarse", 1_000, 90.0, 180.0),
            sample("fine", 8_000, 100.0, 200.0),
        ];
        let report = assess_convergence(&levels, 12.0).unwrap();
        // Inside the criterion, but two levels cannot earn Converged.
        assert_eq!(report.status, ConvergenceStatus::Indicative);
        assert_eq!(report.displacement_status, ConvergenceStatus::Indicative);
        assert_eq!(report.stress_status, ConvergenceStatus::Indicative);
        assert!(report.observed_order_displacement.is_none());
        assert!(report.observed_order_stress.is_none());
        assert!(report.note.contains("two-level check only"));
        let tight = assess_convergence(&levels, 5.0).unwrap();
        assert_eq!(tight.status, ConvergenceStatus::NotConverged);
    }

    #[test]
    fn diverging_or_unsettled_sequences_are_not_converged() {
        let growing = vec![
            sample("a", 1_000, 99.5, 100.0),
            sample("b", 8_000, 99.0, 100.0),
            sample("c", 64_000, 98.2, 100.0),
        ];
        let report = assess_convergence(&growing, 50.0).unwrap();
        assert_eq!(report.status, ConvergenceStatus::NotConverged);
        assert!(
            report.note.contains("not shown to converge"),
            "{}",
            report.note
        );
        assert!(report.observed_order_displacement.is_none());

        let reversing = vec![
            sample("a", 1_000, 90.0, 100.0),
            sample("b", 8_000, 99.0, 100.0),
            sample("c", 64_000, 98.999, 100.0),
        ];
        let report = assess_convergence(&reversing, 50.0).unwrap();
        assert_eq!(report.status, ConvergenceStatus::NotConverged);
    }

    #[test]
    fn per_quantity_statuses_are_decoupled() {
        // (a) Displacement change inside the criterion, stress change over
        // it: the displacement label must not fail for the stress jump
        // (the recorded 4-level study: 1.69% displacement vs a 2% tolerance
        // read NotConverged purely because stress jumped 8.55%).
        let stress_jumps = vec![
            sample("coarse", 1_000, 99.0, 100.0),
            sample("medium", 8_000, 99.75, 109.0),
            sample("fine", 64_000, 99.9375, 118.0),
        ];
        let report = assess_convergence(&stress_jumps, 2.0).unwrap();
        assert!(report.displacement_change_percent <= 2.0);
        assert!(report.stress_change_percent > 2.0);
        assert_eq!(report.displacement_status, ConvergenceStatus::Converged);
        assert_eq!(report.stress_status, ConvergenceStatus::NotConverged);
        assert_eq!(report.status, ConvergenceStatus::NotConverged);

        // (b) Mirror case: stress settled inside the criterion,
        // displacement change over it.
        let displacement_jumps = vec![
            sample("coarse", 1_000, 100.0, 198.0),
            sample("medium", 8_000, 109.0, 199.5),
            sample("fine", 64_000, 118.0, 199.875),
        ];
        let report = assess_convergence(&displacement_jumps, 2.0).unwrap();
        assert!(report.displacement_change_percent > 2.0);
        assert!(report.stress_change_percent <= 2.0);
        assert_eq!(report.displacement_status, ConvergenceStatus::NotConverged);
        assert_eq!(report.stress_status, ConvergenceStatus::Converged);
        assert_eq!(report.status, ConvergenceStatus::NotConverged);
    }

    #[test]
    fn unsettled_stress_does_not_fail_settled_displacement() {
        // Both finest-pair changes are inside the criterion, but the stress
        // sequence reverses sign while displacement shrinks monotonically:
        // only the stress label fails, and the note names stress alone.
        let levels = vec![
            sample("coarse", 1_000, 99.0, 100.0),
            sample("medium", 8_000, 99.75, 101.0),
            sample("fine", 64_000, 99.9375, 100.9),
        ];
        let report = assess_convergence(&levels, 1.0).unwrap();
        assert!(report.displacement_change_percent <= 1.0);
        assert!(report.stress_change_percent <= 1.0);
        assert_eq!(report.displacement_status, ConvergenceStatus::Converged);
        assert_eq!(report.stress_status, ConvergenceStatus::NotConverged);
        assert_eq!(report.status, ConvergenceStatus::NotConverged);
        assert!(
            report.note.contains("stress changes grow or reverse sign"),
            "{}",
            report.note
        );
        assert!(
            report.note.contains("not shown to converge"),
            "{}",
            report.note
        );
        assert!(
            !report
                .note
                .contains("displacement changes grow or reverse sign"),
            "{}",
            report.note
        );
    }

    #[test]
    fn measured_tet10_series_keeps_peak_stress_not_converged_beside_converged_displacement() {
        // Measured Tet10 + CalculiX 2.24 C3D10 series, 80x40x10 mm cantilever
        // (evidence-2026-12-30/tet10_convergence.log, 2027-01-01 re-run):
        // h = 20 / 14 / 10 mm. Displacement settles at 0.349 % while the
        // clamped-edge peak von Mises jumps 6.159 %; the labels must not be
        // coupled, and the overall verdict must stay NotConverged.
        let unfilleted = vec![
            sample("h=20mm", 104, 1.964107e-5, 2.2998e7),
            sample("h=14mm", 212, 1.979057e-5, 2.4596e7),
            sample("h=10mm", 346, 1.985990e-5, 2.6211e7),
        ];
        let at_two = assess_convergence(&unfilleted, 2.0).unwrap();
        // The log prints 0.349 % / 6.159 % from full-precision peaks; the
        // rounded values above give 0.3491 % / 6.1615 % on the same formula.
        assert!((at_two.displacement_change_percent - 0.3491).abs() < 0.001);
        assert!((at_two.stress_change_percent - 6.1615).abs() < 0.001);
        assert_eq!(at_two.displacement_status, ConvergenceStatus::Converged);
        assert_eq!(at_two.stress_status, ConvergenceStatus::NotConverged);
        assert_eq!(at_two.status, ConvergenceStatus::NotConverged);
        assert!(at_two.note.contains("singularities"), "{}", at_two.note);

        let at_five = assess_convergence(&unfilleted, 5.0).unwrap();
        assert_eq!(at_five.displacement_status, ConvergenceStatus::Converged);
        assert_eq!(at_five.stress_status, ConvergenceStatus::NotConverged);
        assert_eq!(at_five.status, ConvergenceStatus::NotConverged);

        // Filleted bracket (R = 3 mm, evidence-2026-12-30/tet10_filleted_convergence.log):
        // h = 16 / 12 / 9 mm. Peak stress change drops to 2.236 %, inside the
        // 5 % stress tolerance, so both quantities converge there but the
        // stress label still fails a 2 % tolerance.
        let filleted = vec![
            sample("h=16mm", 272, 2.383894e-5, 3.3028e7),
            sample("h=12mm", 491, 2.396595e-5, 3.4014e7),
            sample("h=9mm", 730, 2.400541e-5, 3.4792e7),
        ];
        let five = assess_convergence(&filleted, 5.0).unwrap();
        assert!((five.displacement_change_percent - 0.1644).abs() < 0.001);
        assert!((five.stress_change_percent - 2.2361).abs() < 0.001);
        assert_eq!(five.displacement_status, ConvergenceStatus::Converged);
        assert_eq!(five.stress_status, ConvergenceStatus::Converged);
        assert_eq!(five.status, ConvergenceStatus::Converged);

        let two = assess_convergence(&filleted, 2.0).unwrap();
        assert_eq!(two.displacement_status, ConvergenceStatus::Converged);
        assert_eq!(two.stress_status, ConvergenceStatus::NotConverged);
        assert_eq!(two.status, ConvergenceStatus::NotConverged);
    }

    #[test]
    fn invalid_inputs_are_refused_naming_level_and_field() {
        let good = sample("ok", 1_000, 1.0, 1.0);
        assert_eq!(
            assess_convergence(std::slice::from_ref(&good), 1.0).unwrap_err(),
            ConvergenceError::TooFewLevels(1)
        );
        let two = vec![good.clone(), sample("fine", 2_000, 0.9, 0.9)];
        assert_eq!(
            assess_convergence(&two, 0.0).unwrap_err(),
            ConvergenceError::BadCriterion(0.0)
        );
        assert!(matches!(
            assess_convergence(&two, f64::NAN).unwrap_err(),
            ConvergenceError::BadCriterion(v) if v.is_nan()
        ));

        let bad_label = vec![sample("", 1_000, 1.0, 1.0), sample("fine", 2_000, 0.9, 0.9)];
        assert_eq!(
            assess_convergence(&bad_label, 1.0).unwrap_err(),
            ConvergenceError::EmptyLabel { index: 0 }
        );

        let bad_disp = vec![
            sample("coarse", 1_000, 1.0, 1.0),
            sample("fine", 2_000, -0.5, 0.9),
        ];
        match assess_convergence(&bad_disp, 1.0).unwrap_err() {
            ConvergenceError::BadValue {
                index,
                label,
                field,
                value,
            } => {
                assert_eq!(index, 1);
                assert_eq!(label, "fine");
                assert_eq!(field, "max_displacement_m");
                assert_eq!(value, -0.5);
            }
            other => panic!("expected BadValue, got {other:?}"),
        }

        let coarsened = vec![
            sample("coarse", 8_000, 1.0, 1.0),
            sample("fine", 1_000, 0.9, 0.9),
        ];
        match assess_convergence(&coarsened, 1.0).unwrap_err() {
            ConvergenceError::NotRefining {
                index,
                field,
                value,
                previous,
                ..
            } => {
                assert_eq!(index, 1);
                assert_eq!(field, "element_count");
                assert_eq!(value, 1_000);
                assert_eq!(previous, 8_000);
            }
            other => panic!("expected NotRefining, got {other:?}"),
        }
    }

    #[test]
    fn report_serializes_with_schema_tag_and_known_fields() {
        let levels = vec![
            sample("coarse", 1_000, 99.0, 198.0),
            sample("fine", 8_000, 99.75, 199.5),
        ];
        let report = assess_convergence(&levels, 1.0).unwrap();
        let json = serde_json::to_string(&report).unwrap();
        let value: serde_json::Value = serde_json::from_str(&json).unwrap();
        assert_eq!(value["status"], "indicative");
        assert_eq!(value["displacement_status"], "indicative");
        assert_eq!(value["stress_status"], "indicative");
        assert!(value["observed_order_displacement"].is_null());
        let back: ConvergenceReport = serde_json::from_str(&json).unwrap();
        assert_eq!(back, report);
    }

    #[test]
    fn convergence_markdown_report_contains_verdicts_and_ascii_bars() {
        let levels = vec![
            sample("coarse", 1_000, 99.0, 180.0),
            sample("mid", 4_000, 99.6, 192.0),
            sample("fine", 16_000, 99.8, 210.0),
        ];
        let report = assess_convergence(&levels, 2.0).unwrap();
        let md = format_convergence_markdown("test_case", &report);
        assert!(md.contains("test_case"));
        assert!(md.contains("Converged"));
        assert!(md.contains("NotConverged"));
        assert!(md.contains("Displacement"));
        assert!(md.contains("Peak stress"));
        let svg = format_convergence_svg("test_case", &report);
        assert!(svg.starts_with("<svg ") && svg.ends_with("</svg>"));
        assert!(svg.contains("#2ea44f") && svg.contains("#cf222e"));
    }

    #[test]
    fn identical_mesh_pair_is_refused_not_converged() {
        // Two copies of the same mesh: 0.00% change must not earn a verdict.
        let levels = vec![
            sample("coarse", 1_000, 99.0, 198.0),
            sample("fine", 1_000, 99.0, 198.0),
        ];
        assert!(assess_convergence(&levels, 5.0).is_err());
    }

    #[test]
    fn unequal_refinement_ratios_recover_known_order() {
        // h = N^(-1/3), value = 100 - 100*h^2 (exact order p=2):
        // N=1000/4000/6000 gives unequal steps 4x then 1.5x in count.
        let value = |n: f64| 100.0 - 100.0 * n.powf(-2.0 / 3.0);
        let levels = vec![
            sample("coarse", 1_000, value(1_000.0), 2.0 * value(1_000.0)),
            sample("medium", 4_000, value(4_000.0), 2.0 * value(4_000.0)),
            sample("fine", 6_000, value(6_000.0), 2.0 * value(6_000.0)),
        ];
        let report = assess_convergence(&levels, 5.0).unwrap();
        let p = report.observed_order_displacement.unwrap();
        assert!((p - 2.0).abs() < 0.05, "observed order {p}, expected 2");
    }

    #[test]
    fn mixed_study_hashes_are_refused_and_partial_identity_caps_verdict() {
        let mut levels = vec![
            sample("coarse", 1_000, 99.0, 198.0),
            sample("medium", 8_000, 99.75, 199.5),
            sample("fine", 64_000, 99.9375, 199.875),
        ];
        for level in &mut levels {
            level.study_hash = Some("study-a".into());
        }
        assert_eq!(
            assess_convergence(&levels, 0.5).unwrap().status,
            ConvergenceStatus::Converged
        );
        levels[2].study_hash = Some("study-b".into());
        assert!(matches!(
            assess_convergence(&levels, 0.5).unwrap_err(),
            ConvergenceError::MismatchedStudy { index: 2, .. }
        ));
        levels[2].study_hash = None;
        let report = assess_convergence(&levels, 0.5).unwrap();
        assert_eq!(report.status, ConvergenceStatus::Indicative);
        assert!(report.note.contains("study_hash"), "{}", report.note);
    }

    #[test]
    fn peak_migrating_beyond_one_element_size_caps_stress_at_indicative() {
        let mut levels = vec![
            sample("coarse", 1_000, 99.0, 198.0),
            sample("medium", 8_000, 99.75, 199.5),
            sample("fine", 64_000, 99.9375, 199.875),
        ];
        levels[1].peak_centroid_m = Some([0.0, 0.0, 0.0]);
        levels[1].characteristic_size_m = Some(0.01);
        levels[2].peak_centroid_m = Some([0.05, 0.0, 0.0]);
        levels[2].characteristic_size_m = Some(0.005);
        let report = assess_convergence(&levels, 0.5).unwrap();
        assert_eq!(report.displacement_status, ConvergenceStatus::Converged);
        assert_eq!(report.stress_status, ConvergenceStatus::Indicative);
        assert_eq!(report.status, ConvergenceStatus::Indicative);
        assert!(report.note.contains("peak stress moved"), "{}", report.note);
        // Same levels with the peak staying put converge.
        levels[2].peak_centroid_m = Some([0.001, 0.0, 0.0]);
        assert_eq!(
            assess_convergence(&levels, 0.5).unwrap().status,
            ConvergenceStatus::Converged
        );
    }
}
