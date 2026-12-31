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
//!   sequence (using element-count refinement `r = (N_fine / N_coarse)^(1/3)`),
//! - a [`ConvergenceStatus`] against a caller criterion: one per quantity
//!   (`displacement_status`, `stress_status`, each judging only its own
//!   change and settledness) plus an overall `status` that requires both.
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
}

/// Convergence verdict against the caller's criterion.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum ConvergenceStatus {
    Converged,
    NotConverged,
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
    /// Overall verdict: `Converged` only when both per-quantity statuses
    /// are `Converged` at this report's single criterion.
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
        "level {index} ('{label}') has {field} = {value}, below the previous level's {previous}; \
         levels must be ordered from coarsest to finest"
    )]
    NotRefining {
        index: usize,
        label: String,
        field: &'static str,
        value: usize,
        previous: usize,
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
        if index > 0 {
            let previous = &samples[index - 1];
            if sample.element_count < previous.element_count {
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
    Ok(())
}

/// Observed order of accuracy from the last three levels, or `None` when the
/// last three deltas do not have the same sign or the mesh did not refine in
/// element count.
fn observed_order(levels: &[(usize, f64)]) -> Option<f64> {
    if levels.len() < 3 {
        return None;
    }
    let n = levels.len();
    let (_coarse_n, coarse_v) = levels[n - 3];
    let (mid_n, mid_v) = levels[n - 2];
    let (fine_n, fine_v) = levels[n - 1];
    let d0 = mid_v - coarse_v;
    let d1 = fine_v - mid_v;
    if d0 == 0.0 || d1 == 0.0 || d0.signum() != d1.signum() {
        return None;
    }
    if fine_n <= mid_n {
        return None;
    }
    let r = (fine_n as f64 / mid_n as f64).powf(1.0 / 3.0);
    if r.is_nan() || r <= 1.0 {
        return None;
    }
    let p = (d0.abs() / d1.abs()).ln() / r.ln();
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
/// `criterion_percent` and (for three or more levels) its own last change
/// does not grow or reverse sign against the previous one. The overall
/// `status` is `Converged` only when both per-quantity statuses are.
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
        notes.push("two-level check only: observed order needs at least three levels".into());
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

    let displacement_status =
        if displacement_change_percent <= criterion_percent && !displacement_unsettled {
            ConvergenceStatus::Converged
        } else {
            ConvergenceStatus::NotConverged
        };
    let stress_status = if stress_change_percent <= criterion_percent && !stress_unsettled {
        ConvergenceStatus::Converged
    } else {
        ConvergenceStatus::NotConverged
    };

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
        status: if displacement_status == ConvergenceStatus::Converged
            && stress_status == ConvergenceStatus::Converged
        {
            ConvergenceStatus::Converged
        } else {
            ConvergenceStatus::NotConverged
        },
        note: notes.join("; "),
    })
}

/// Renders a deterministic Markdown convergence summary with per-quantity
/// verdicts, observed orders, and simple ASCII progress bars. Never alters
/// the report's measured verdict.
pub fn format_convergence_markdown(case_name: &str, report: &ConvergenceReport) -> String {
    let status_label = |s: ConvergenceStatus| match s {
        ConvergenceStatus::Converged => "Converged",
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
    let u_col = if report.displacement_status == ConvergenceStatus::Converged {
        "#2ea44f"
    } else {
        "#cf222e"
    };
    let s_col = if report.stress_status == ConvergenceStatus::Converged {
        "#2ea44f"
    } else {
        "#cf222e"
    };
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
        assert_eq!(report.status, ConvergenceStatus::Converged);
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
        assert_eq!(value["status"], "converged");
        assert_eq!(value["displacement_status"], "converged");
        assert_eq!(value["stress_status"], "converged");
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
}
