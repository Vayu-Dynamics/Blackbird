// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Common benchmark report structure (Phase 3, §6.6).
//!
//! Every solver benchmark should be able to emit one JSON object with the
//! same fields so a report can be compared and archived. The structure is
//! honesty-first: an unmeasured quantity (memory, source revision, hardware
//! label) is `None` and serializes as `null`, never as a fabricated zero;
//! an acceptance status defaults to `not_run`, and only an explicit
//! measurement sets `passed`/`failed`. This module changes no existing gate
//! verdict.

use serde::{Deserialize, Serialize};

use crate::verify::CaseVerificationResult;

/// What kind of evidence a benchmark carries. The levels are deliberately
/// distinct: an internal consistency check is never experimental validation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum VerificationLevel {
    /// Unit test of a component.
    UnitTest,
    /// Numerical consistency (mesh refinement / conservation checks).
    NumericalConsistency,
    /// Grid-convergence study.
    GridConvergence,
    /// Comparison against an analytic solution or published numerical table.
    AnalyticalValidation,
    /// Comparison against experimental measurements.
    ExperimentalValidation,
}

/// Acceptance outcome of a benchmark.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AcceptanceStatus {
    Passed,
    Failed,
    NotRun,
}

/// One benchmark record (Phase 3 §6.6).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BenchmarkReport {
    /// Stable benchmark identifier, e.g. `"poiseuille_cpu"`.
    pub benchmark_id: String,
    /// Solver or subsystem under test.
    pub solver: String,
    /// Crate version of the solver (`CARGO_PKG_VERSION` by default).
    pub solver_version: String,
    /// Source revision (git commit), or `None` when not recorded.
    pub source_revision: Option<String>,
    /// Hardware description, or `None` when not recorded.
    pub hardware: Option<String>,
    /// Mesh dimensions, e.g. `"64x32x1"`, or `None` when not applicable.
    pub mesh_dimensions: Option<String>,
    /// Physical conditions (Re, Mach, alpha, ...).
    pub physical_conditions: String,
    /// Numerical settings (iterations, dt, CFL, ...).
    pub numerical_settings: String,
    /// Reference data source (paper, analytic profile, stored table).
    pub reference_data: String,
    /// Measured quantities as a JSON value (no fabricated placeholders).
    pub measured_results: serde_json::Value,
    /// Relative error against the reference, if one was computed.
    pub relative_error: Option<f64>,
    /// Convergence information (residual history summary, drift, ...).
    pub convergence: String,
    /// Wall-clock execution time in milliseconds.
    pub execution_time_ms: f64,
    /// Measured memory consumption in MB. `None` when not measured; never
    /// estimated and reported as measured.
    pub memory_consumption_mb: Option<f64>,
    /// Acceptance outcome.
    pub acceptance: AcceptanceStatus,
    /// Level of evidence.
    pub verification_level: VerificationLevel,
}

impl BenchmarkReport {
    /// Start a report for `benchmark_id` / `solver`. Every optional field is
    /// `None`, acceptance is `NotRun`, and the evidence level is `UnitTest`
    /// until the caller states otherwise.
    pub fn new(benchmark_id: impl Into<String>, solver: impl Into<String>) -> Self {
        Self {
            benchmark_id: benchmark_id.into(),
            solver: solver.into(),
            solver_version: env!("CARGO_PKG_VERSION").to_string(),
            source_revision: None,
            hardware: None,
            mesh_dimensions: None,
            physical_conditions: String::new(),
            numerical_settings: String::new(),
            reference_data: String::new(),
            measured_results: serde_json::Value::Null,
            relative_error: None,
            convergence: String::new(),
            execution_time_ms: 0.0,
            memory_consumption_mb: None,
            acceptance: AcceptanceStatus::NotRun,
            verification_level: VerificationLevel::UnitTest,
        }
    }

    /// Record the measured values and execution time.
    pub fn with_measured(
        mut self,
        measured_results: serde_json::Value,
        execution_time_ms: f64,
    ) -> Self {
        self.measured_results = measured_results;
        self.execution_time_ms = execution_time_ms;
        self
    }

    /// Adapt a canonical `CaseVerificationResult` into a report skeleton.
    /// The gate's own pass/fail verdict is preserved exactly; no relative
    /// error is invented (the case carries a tolerance, not a reference
    /// value), so `relative_error` stays `None`.
    pub fn from_case_verification(
        solver: impl Into<String>,
        benchmark_id: impl Into<String>,
        case: &CaseVerificationResult,
        verification_level: VerificationLevel,
    ) -> Self {
        let mut r = Self::new(benchmark_id, solver);
        r.verification_level = verification_level;
        r.reference_data = case.name.clone();
        r.measured_results = serde_json::json!({
            "metric": case.metric_name,
            "measured_value": case.measured_value,
            "tolerance": case.tolerance,
            "details": case.details,
        });
        r.acceptance = if case.passed {
            AcceptanceStatus::Passed
        } else {
            AcceptanceStatus::Failed
        };
        r
    }

    /// True only when the benchmark actually ran and met its criterion.
    pub fn is_green(&self) -> bool {
        self.acceptance == AcceptanceStatus::Passed
    }
}

/// Returns honesty-first [`BenchmarkReport`] skeletons for the 7 core
/// roadmap benchmarks (`AcceptanceStatus::NotRun` until measured by a run).
pub fn roadmap_benchmark_skeletons() -> Vec<BenchmarkReport> {
    let entries: [(&str, &str, &str, VerificationLevel); 7] = [
        (
            "cantilever_beam",
            "blackbird-structures",
            "Euler-Bernoulli beam theory: delta = P*L^3 / (3*E*I), sigma_max = M*c / I",
            VerificationLevel::AnalyticalValidation,
        ),
        (
            "tension_bar",
            "blackbird-structures",
            "Uniaxial bar theory: sigma = F / A, delta = F*L / (E*A), R + F = 0",
            VerificationLevel::AnalyticalValidation,
        ),
        (
            "plate_with_hole",
            "blackbird-structures",
            "Kirsch infinite-plate solution: SCF K_t = 3.0 (finite-width corrected)",
            VerificationLevel::AnalyticalValidation,
        ),
        (
            "lid_driven_cavity",
            "blackbird-solvers",
            "Ghia, Ghia & Shin (1982) Re=100 centerline u(y), v(x) RMS < 0.02",
            VerificationLevel::AnalyticalValidation,
        ),
        (
            "poiseuille_flow",
            "blackbird-solvers",
            "Analytic parabolic profile u(y) = -(dp/dx)/(2*mu) * y*(H-y), L2 < 1e-4",
            VerificationLevel::AnalyticalValidation,
        ),
        (
            "naca_airfoil",
            "blackbird-solvers",
            "XFoil stored ref polar (NACA 0012 / 2412, Re=1e6, Cl <= 3%, Cd <= 10%)",
            VerificationLevel::AnalyticalValidation,
        ),
        (
            "flat_plate",
            "blackbird-solvers",
            "Blasius similarity solution Cf = 0.664 / sqrt(Re_x), rel err <= 3%",
            VerificationLevel::AnalyticalValidation,
        ),
    ];
    entries
        .into_iter()
        .map(|(id, solver, reference, level)| {
            let mut r = BenchmarkReport::new(id, solver);
            r.reference_data = reference.to_string();
            r.verification_level = level;
            r
        })
        .collect()
}

/// Runs the canonical CFD analytical benchmarks (`poiseuille_flow`,
/// `flat_plate`, `lid_driven_cavity`) and populates the corresponding
/// [`roadmap_benchmark_skeletons`] entries with real measured verdicts.
/// Unrun benchmarks stay explicitly [`AcceptanceStatus::NotRun`].
pub fn run_roadmap_canonical_suite() -> Vec<BenchmarkReport> {
    let mut suite = roadmap_benchmark_skeletons();
    let canonical = crate::verify::run_canonical_verification();
    for case in &canonical.cases {
        let target_id = if case.name.contains("Poiseuille") {
            Some("poiseuille_flow")
        } else if case.name.contains("Blasius") {
            Some("flat_plate")
        } else if case.name.contains("Cavity") {
            Some("lid_driven_cavity")
        } else {
            None
        };
        if let Some(id) = target_id {
            if let Some(slot) = suite.iter_mut().find(|r| r.benchmark_id == id) {
                *slot = BenchmarkReport::from_case_verification(
                    "blackbird-solvers",
                    id,
                    case,
                    VerificationLevel::AnalyticalValidation,
                );
            }
        }
    }
    suite
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unmeasured_fields_stay_null_and_not_run_is_not_green() {
        let report = BenchmarkReport::new("poiseuille_cpu", "lbm");
        let json = serde_json::to_value(&report).expect("serialize");
        assert!(json["memory_consumption_mb"].is_null());
        assert!(json["source_revision"].is_null());
        assert!(json["hardware"].is_null());
        assert_eq!(json["acceptance"], serde_json::json!("not_run"));
        assert!(!report.is_green());
    }

    #[test]
    fn report_round_trips_through_json() {
        let mut report = BenchmarkReport::new("wing_vlm", "vlm")
            .with_measured(serde_json::json!({"cl": 0.3769}), 12.5);
        report.source_revision = Some("abc1234".to_string());
        report.hardware = Some("Dell G15 / i5-13450HX".to_string());
        report.mesh_dimensions = Some("15x3".to_string());
        report.relative_error = Some(0.004);
        report.acceptance = AcceptanceStatus::Passed;
        report.verification_level = VerificationLevel::AnalyticalValidation;
        let json = serde_json::to_string(&report).expect("serialize");
        let back: BenchmarkReport = serde_json::from_str(&json).expect("deserialize");
        assert_eq!(back, report);
        assert!(back.is_green());
    }

    #[test]
    fn case_verification_adapter_preserves_the_gate_verdict() {
        let pass = CaseVerificationResult {
            name: "Poiseuille".to_string(),
            passed: true,
            metric_name: "l2_rel_error".to_string(),
            measured_value: 1e-6,
            tolerance: 1e-4,
            details: "analytic parabola".to_string(),
        };
        let r = BenchmarkReport::from_case_verification(
            "lbm",
            "poiseuille_cpu",
            &pass,
            VerificationLevel::AnalyticalValidation,
        );
        assert_eq!(r.acceptance, AcceptanceStatus::Passed);
        assert!(r.relative_error.is_none());
        assert!(r.memory_consumption_mb.is_none());

        let fail = CaseVerificationResult {
            passed: false,
            ..pass
        };
        let r = BenchmarkReport::from_case_verification(
            "lbm",
            "poiseuille_cpu",
            &fail,
            VerificationLevel::AnalyticalValidation,
        );
        assert_eq!(r.acceptance, AcceptanceStatus::Failed);
        assert!(!r.is_green());
    }

    #[test]
    fn roadmap_benchmark_skeletons_cover_all_seven_cases_honestly() {
        let suite = roadmap_benchmark_skeletons();
        assert_eq!(suite.len(), 7);
        let ids: Vec<&str> = suite.iter().map(|b| b.benchmark_id.as_str()).collect();
        for required in [
            "cantilever_beam",
            "tension_bar",
            "plate_with_hole",
            "lid_driven_cavity",
            "poiseuille_flow",
            "naca_airfoil",
            "flat_plate",
        ] {
            assert!(ids.contains(&required), "missing benchmark '{required}'");
        }
        for b in &suite {
            assert!(!b.reference_data.is_empty(), "empty reference in {}", b.benchmark_id);
            assert_eq!(
                b.acceptance,
                AcceptanceStatus::NotRun,
                "skeleton must never fabricate Passed"
            );
            let round: BenchmarkReport =
                serde_json::from_str(&serde_json::to_string(b).unwrap()).unwrap();
            assert_eq!(&round, b);
        }
    }

    #[test]
    fn canonical_suite_populates_measured_reports_and_leaves_unrun_honest() {
        let suite = run_roadmap_canonical_suite();
        assert_eq!(suite.len(), 7);
        for id in ["poiseuille_flow", "flat_plate", "lid_driven_cavity"] {
            let r = suite.iter().find(|b| b.benchmark_id == id).unwrap();
            assert_eq!(r.acceptance, AcceptanceStatus::Passed, "case {id}: {r:?}");
        }
        for id in ["cantilever_beam", "tension_bar", "plate_with_hole", "naca_airfoil"] {
            let r = suite.iter().find(|b| b.benchmark_id == id).unwrap();
            assert_eq!(r.acceptance, AcceptanceStatus::NotRun, "case {id} must stay NotRun");
        }
    }
}
