// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Failure and safety-factor engine (Milestone 5).
//!
//! Every allowable carries a [`AllowableProvenance`] naming the material
//! property and source it came from. A material without the required strength
//! block is refused by name; no default allowables are invented. Display bands
//! are a separate field from the acceptance policy, so a colour band can never
//! silently turn into a pass/fail verdict.

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::composites::LaminateResult;
use crate::material::{MaterialError, MaterialRecord};

#[derive(Debug, Error)]
pub enum FailureError {
    #[error(transparent)]
    Material(#[from] MaterialError),
    #[error("failure criterion '{criterion}' is not available: {reason}")]
    CriterionUnavailable {
        criterion: &'static str,
        reason: String,
    },
    #[error("stress input for element {element} is invalid: {reason}")]
    InvalidStress { element: usize, reason: String },
    #[error("failure policy field '{field}' is invalid: {reason}")]
    InvalidPolicy { field: &'static str, reason: String },
}

/// Where an allowable came from. `property` is the material-file field, never
/// a made-up table lookup.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct AllowableProvenance {
    pub material: String,
    pub source: String,
    pub property: String,
    pub value_pa: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference_temperature_k: Option<f64>,
}

impl AllowableProvenance {
    fn new(material: &MaterialRecord, property: &str, value_pa: f64) -> Self {
        Self {
            material: material.name.clone(),
            source: material.source.clone(),
            property: property.into(),
            value_pa,
            reference_temperature_k: material.references_k,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum FailureCriterion {
    /// von Mises stress against tensile yield.
    VonMisesYield,
    /// Max principal tensile stress against ultimate tensile strength and min
    /// principal compressive stress against ultimate compressive (yield when
    /// no separate compressive ultimate exists).
    MaxPrincipalStress,
    /// Mohr-Coulomb built from the supplied tensile/compressive allowables:
    /// sin(phi) = (fc - ft) / (fc + ft), c = sqrt(ft*fc) / 2.
    MohrCoulomb,
    /// Existing laminate criteria (Max Stress/Max Strain/Tsai-Wu/Hashin 2D);
    /// indices are read from a completed [`LaminateResult`].
    CompositeLaminate,
}

impl FailureCriterion {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::VonMisesYield => "von_mises_yield",
            Self::MaxPrincipalStress => "max_principal_stress",
            Self::MohrCoulomb => "mohr_coulomb",
            Self::CompositeLaminate => "composite_laminate",
        }
    }
}

/// Acceptance policy is separate from display.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct FailurePolicy {
    pub criterion: FailureCriterion,
    /// Minimum acceptable safety factor. `None` reports factors without a
    /// pass/fail verdict.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub required_safety_factor: Option<f64>,
    /// Optional display-only bands. Not used to decide acceptance.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub display_bands: Vec<SafetyFactorBand>,
}

impl Default for FailurePolicy {
    fn default() -> Self {
        Self {
            criterion: FailureCriterion::VonMisesYield,
            required_safety_factor: None,
            display_bands: Vec::new(),
        }
    }
}

impl FailurePolicy {
    pub fn validate(&self) -> Result<(), FailureError> {
        if let Some(required) = self.required_safety_factor {
            if !required.is_finite() || required <= 0.0 {
                return Err(FailureError::InvalidPolicy {
                    field: "required_safety_factor",
                    reason: format!("must be finite and positive, got {required}"),
                });
            }
        }
        for (i, band) in self.display_bands.iter().enumerate() {
            if band.label.trim().is_empty() {
                return Err(FailureError::InvalidPolicy {
                    field: "display_bands",
                    reason: format!("band {i} has an empty label"),
                });
            }
            if !band.min_sf.is_finite() || !band.max_sf.is_finite() || band.min_sf >= band.max_sf {
                return Err(FailureError::InvalidPolicy {
                    field: "display_bands",
                    reason: format!(
                        "band {i} ('{}') needs finite min_sf < max_sf, got {}..{}",
                        band.label, band.min_sf, band.max_sf
                    ),
                });
            }
        }
        Ok(())
    }

    /// The display band containing a safety factor, or `None` when no band
    /// covers it. Display bands never affect acceptance.
    pub fn display_band_for(&self, safety_factor: f64) -> Option<&SafetyFactorBand> {
        self.display_bands
            .iter()
            .find(|b| safety_factor >= b.min_sf && safety_factor < b.max_sf)
    }
}

/// A display-only safety-factor band.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct SafetyFactorBand {
    pub label: String,
    pub min_sf: f64,
    pub max_sf: f64,
    pub color_rgb: [u8; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FailureAssessment {
    pub element_id: usize,
    pub criterion: FailureCriterion,
    /// Criterion utilisation (1.0 = at allowable).
    pub utilisation: f64,
    /// Non-negative safety factor when utilisation is finite and positive.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub safety_factor: Option<f64>,
    /// Governing stress/principal value in Pa.
    pub governing_stress_pa: f64,
    pub allowables: Vec<AllowableProvenance>,
    /// Acceptance verdict; `None` when policy states no threshold.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub accepted: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub display_band: Option<String>,
}

impl FailureAssessment {
    fn from_utilisation(
        element_id: usize,
        criterion: FailureCriterion,
        utilisation: f64,
        governing_stress_pa: f64,
        allowables: Vec<AllowableProvenance>,
        policy: &FailurePolicy,
    ) -> Result<Self, FailureError> {
        if !utilisation.is_finite() || utilisation < 0.0 {
            return Err(FailureError::InvalidStress {
                element: element_id,
                reason: format!("non-finite or negative utilisation {utilisation}"),
            });
        }
        let safety_factor = if utilisation > 0.0 {
            Some(1.0 / utilisation)
        } else {
            None
        };
        let accepted = policy
            .required_safety_factor
            .zip(safety_factor)
            .map(|(required, sf)| sf >= required);
        let display_band = safety_factor
            .and_then(|sf| policy.display_band_for(sf))
            .map(|b| b.label.clone());
        Ok(Self {
            element_id,
            criterion,
            utilisation,
            safety_factor,
            governing_stress_pa,
            allowables,
            accepted,
            display_band,
        })
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FailureReport {
    pub criterion: FailureCriterion,
    pub elements: Vec<FailureAssessment>,
    /// Lowest safety factor over elements, or `None` when every utilisation is
    /// zero (no stress demand).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_safety_factor: Option<f64>,
    /// `None` when the policy has no required factor or no finite minimum.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub all_accepted: Option<bool>,
    pub required_safety_factor: Option<f64>,
}

/// Validated isotropic allowables taken directly from the material record.
#[derive(Debug, Clone)]
pub struct IsotropicAllowables {
    pub yield_pa: f64,
    pub ultimate_tension_pa: f64,
    pub ultimate_compression_pa: f64,
    pub yield_provenance: AllowableProvenance,
    pub ultimate_tension_provenance: AllowableProvenance,
    pub ultimate_compression_provenance: AllowableProvenance,
}

/// Reads isotropic strength from the material record. Missing strength or
/// non-positive values are refused; no handbook values are filled in.
pub fn isotropic_allowables(
    material: &MaterialRecord,
) -> Result<IsotropicAllowables, FailureError> {
    let st = material.require_strength()?;
    for (name, value) in [("yield_pa", st.yield_pa), ("ultimate_pa", st.ultimate_pa)] {
        if !value.is_finite() || value <= 0.0 {
            return Err(FailureError::Material(MaterialError::InvalidProperty {
                name: material.name.clone(),
                property: "strength",
                reason: format!("{name} must be finite and positive, got {value}"),
            }));
        }
    }
    // IsotropicStrength has no separate compressive allowable, so compression
    // is checked against yield (named on the provenance property).
    Ok(IsotropicAllowables {
        yield_pa: st.yield_pa,
        ultimate_tension_pa: st.ultimate_pa,
        ultimate_compression_pa: st.yield_pa,
        yield_provenance: AllowableProvenance::new(material, "strength.yield_pa", st.yield_pa),
        ultimate_tension_provenance: AllowableProvenance::new(
            material,
            "strength.ultimate_pa",
            st.ultimate_pa,
        ),
        ultimate_compression_provenance: AllowableProvenance::new(
            material,
            "strength.yield_pa (used as compressive allowable; no separate compressive strength is recorded)",
            st.yield_pa,
        ),
    })
}

/// One element's stress demand in the Voigt order used by the solver:
/// `[sigma_xx, sigma_yy, sigma_zz, tau_xy, tau_yz, tau_zx]`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ElementStressDemand {
    pub element_id: usize,
    pub voigt_stress_pa: [f64; 6],
}

fn validate_stress(demand: &ElementStressDemand) -> Result<(), FailureError> {
    if !demand.voigt_stress_pa.iter().all(|v| v.is_finite()) {
        return Err(FailureError::InvalidStress {
            element: demand.element_id,
            reason: "non-finite Voigt stress component".into(),
        });
    }
    Ok(())
}

/// von Mises stress from Voigt components.
pub fn von_mises_pa(s: [f64; 6]) -> f64 {
    let [sx, sy, sz, txy, tyz, tzx] = s;
    let half = ((sx - sy).powi(2) + (sy - sz).powi(2) + (sz - sx).powi(2)) / 2.0;
    (half + 3.0 * (txy * txy + tyz * tyz + tzx * tzx)).sqrt()
}

/// Principal stresses via the invariants (roots of the cubic characteristic
/// equation), returned in descending order. Uses the trigonometric solution
/// for three real roots.
pub fn principal_stresses_pa(s: [f64; 6]) -> [f64; 3] {
    let [sx, sy, sz, txy, tyz, tzx] = s;
    let p1 = txy * txy + tyz * tyz + tzx * tzx;
    let i1 = sx + sy + sz;
    let i2 = sx * sy + sy * sz + sz * sx - p1;
    let det =
        sx * (sy * sz - tyz * tyz) - txy * (txy * sz - tyz * tzx) + tzx * (txy * tyz - sy * tzx);
    let q = (i1 * i1 - 3.0 * i2) / 9.0;
    let r = (2.0 * i1.powi(3) - 9.0 * i1 * i2 + 27.0 * det) / 54.0;
    if q <= 0.0 {
        return [i1 / 3.0, i1 / 3.0, i1 / 3.0];
    }
    let sqrt_q = q.sqrt();
    let cos_arg = (r / (q * sqrt_q)).clamp(-1.0, 1.0);
    let theta = cos_arg.acos();
    let two_sqrt_q = 2.0 * sqrt_q;
    let mut roots = [
        i1 / 3.0 + two_sqrt_q * (theta / 3.0).cos(),
        i1 / 3.0 + two_sqrt_q * ((theta + 2.0 * std::f64::consts::PI) / 3.0).cos(),
        i1 / 3.0 + two_sqrt_q * ((theta + 4.0 * std::f64::consts::PI) / 3.0).cos(),
    ];
    roots.sort_by(|a, b| b.total_cmp(a));
    roots
}

fn assess_isotropic_element(
    material: &MaterialRecord,
    demand: &ElementStressDemand,
    policy: &FailurePolicy,
) -> Result<FailureAssessment, FailureError> {
    validate_stress(demand)?;
    match policy.criterion {
        FailureCriterion::VonMisesYield => {
            let allow = isotropic_allowables(material)?;
            let vm = von_mises_pa(demand.voigt_stress_pa);
            let utilisation = vm / allow.yield_pa;
            FailureAssessment::from_utilisation(
                demand.element_id,
                policy.criterion,
                utilisation,
                vm,
                vec![allow.yield_provenance],
                policy,
            )
        }
        FailureCriterion::MaxPrincipalStress => {
            let allow = isotropic_allowables(material)?;
            let principal = principal_stresses_pa(demand.voigt_stress_pa);
            let [s1, _, s3] = principal;
            let util_tension = if s1 > 0.0 {
                s1 / allow.ultimate_tension_pa
            } else {
                0.0
            };
            let util_compression = if s3 < 0.0 {
                -s3 / allow.ultimate_compression_pa
            } else {
                0.0
            };
            if util_tension >= util_compression {
                FailureAssessment::from_utilisation(
                    demand.element_id,
                    policy.criterion,
                    util_tension,
                    s1,
                    vec![allow.ultimate_tension_provenance],
                    policy,
                )
            } else {
                FailureAssessment::from_utilisation(
                    demand.element_id,
                    policy.criterion,
                    util_compression,
                    s3,
                    vec![allow.ultimate_compression_provenance],
                    policy,
                )
            }
        }
        FailureCriterion::MohrCoulomb => {
            let allow = isotropic_allowables(material)?;
            let ft = allow.ultimate_tension_pa;
            let fc = allow.ultimate_compression_pa;
            let sin_phi = (fc - ft) / (fc + ft);
            let cohesion = (ft * fc).sqrt() / 2.0;
            let [s1, _, s3] = principal_stresses_pa(demand.voigt_stress_pa);
            // Mohr-Coulomb: (sigma1 - sigma3)/2 + ((sigma1+sigma3)/2) sin(phi) <= c cos(phi)
            let shear_half = 0.5 * (s1 - s3);
            let mean = 0.5 * (s1 + s3);
            let demand_metric = shear_half + mean * sin_phi;
            let allowable = cohesion * (1.0 - sin_phi * sin_phi).max(0.0).sqrt();
            if allowable <= 0.0 || !allowable.is_finite() {
                return Err(FailureError::CriterionUnavailable {
                    criterion: "mohr_coulomb",
                    reason: format!("degenerate MC allowable {allowable}"),
                });
            }
            let utilisation = demand_metric.max(0.0) / allowable;
            FailureAssessment::from_utilisation(
                demand.element_id,
                policy.criterion,
                utilisation,
                demand_metric,
                vec![
                    allow.ultimate_tension_provenance,
                    allow.ultimate_compression_provenance,
                ],
                policy,
            )
        }
        FailureCriterion::CompositeLaminate => Err(FailureError::CriterionUnavailable {
            criterion: "composite_laminate",
            reason: "use assess_laminate_failure with a LaminateResult; isotropic stress inputs do not carry ply directions".into(),
        }),
    }
}

/// Assesses a set of element stress demands against one material and policy.
pub fn assess_failure(
    material: &MaterialRecord,
    demands: &[ElementStressDemand],
    policy: &FailurePolicy,
) -> Result<FailureReport, FailureError> {
    policy.validate()?;
    if policy.criterion == FailureCriterion::CompositeLaminate {
        return Err(FailureError::CriterionUnavailable {
            criterion: "composite_laminate",
            reason: "use assess_laminate_failure with a LaminateResult".into(),
        });
    }
    let mut elements = Vec::with_capacity(demands.len());
    for demand in demands {
        elements.push(assess_isotropic_element(material, demand, policy)?);
    }
    let min_safety_factor = elements
        .iter()
        .filter_map(|e| e.safety_factor)
        .fold(None, |acc: Option<f64>, sf| {
            Some(acc.map_or(sf, |a| a.min(sf)))
        });
    let all_accepted = policy
        .required_safety_factor
        .and_then(|required| min_safety_factor.map(|min_sf| min_sf >= required));
    Ok(FailureReport {
        criterion: policy.criterion,
        elements,
        min_safety_factor,
        all_accepted,
        required_safety_factor: policy.required_safety_factor,
    })
}

/// Wraps an existing laminate result's first-ply load factor as a failure
/// assessment. The criterion is chosen from a named implemented criterion; the
/// material source is carried as provenance and no new composite criteria are
/// fabricated.
pub fn assess_laminate_failure(
    material: &MaterialRecord,
    laminate: &LaminateResult,
    criterion_name: &str,
    required_first_ply_factor: Option<f64>,
) -> Result<FailureAssessment, FailureError> {
    let criterion_name = criterion_name.trim().to_ascii_lowercase();
    let supported = ["max_stress", "max_strain", "tsai_wu", "hashin"];
    if !supported.contains(&criterion_name.as_str()) {
        return Err(FailureError::CriterionUnavailable {
            criterion: "composite_laminate",
            reason: format!(
                "criterion '{criterion_name}' is not one of the implemented laminate criteria {supported:?}"
            ),
        });
    }
    if material.orthotropic_strength.is_none() {
        return Err(FailureError::CriterionUnavailable {
            criterion: "composite_laminate",
            reason: format!(
                "material '{}' has no orthotropic_strength block",
                material.name
            ),
        });
    }
    let factor = laminate.first_ply_failure_load_factor;
    if !factor.is_finite() || factor <= 0.0 {
        return Err(FailureError::InvalidStress {
            element: 0,
            reason: format!("first_ply_failure_load_factor must be positive, got {factor}"),
        });
    }
    let utilisation = 1.0 / factor;
    let safety_factor = Some(factor);
    let accepted = required_first_ply_factor
        .zip(safety_factor)
        .map(|(req, sf)| sf >= req);
    Ok(FailureAssessment {
        element_id: 0,
        criterion: FailureCriterion::CompositeLaminate,
        utilisation,
        safety_factor,
        governing_stress_pa: laminate
            .plies
            .iter()
            .map(|p| {
                p.stress_12_pa
                    .iter()
                    .map(|v| v.abs())
                    .fold(0.0_f64, f64::max)
            })
            .fold(0.0_f64, f64::max),
        allowables: vec![AllowableProvenance {
            material: material.name.clone(),
            source: material.source.clone(),
            property: format!("orthotropic_strength ({criterion_name})"),
            value_pa: f64::NAN,
            reference_temperature_k: material.references_k,
        }],
        accepted,
        display_band: None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::material::{IsotropicElastic, IsotropicStrength, MATERIAL_SCHEMA_VERSION};

    fn test_material() -> MaterialRecord {
        MaterialRecord {
            schema_version: MATERIAL_SCHEMA_VERSION.into(),
            name: "UnitTestSteel".into(),
            category: "metal".into(),
            source: "unit-test handbook citation".into(),
            rho_kg_m3: 7850.0,
            elastic: Some(IsotropicElastic {
                e_pa: 210e9,
                nu: 0.3,
            }),
            orthotropic_elastic: None,
            strength: Some(IsotropicStrength {
                yield_pa: 250e6,
                ultimate_pa: 400e6,
                elongation: Some(0.2),
                elongation_source: None,
            }),
            orthotropic_strength: None,
            thermal: None,
            references_k: Some(293.15),
            sn_curve: None,
            weakness: None,
            appearance: None,
        }
    }

    #[test]
    fn von_mises_safety_factor_comes_from_material_yield_with_provenance() {
        let material = test_material();
        let demands = vec![ElementStressDemand {
            element_id: 7,
            voigt_stress_pa: [125e6, 0.0, 0.0, 0.0, 0.0, 0.0],
        }];
        let policy = FailurePolicy {
            criterion: FailureCriterion::VonMisesYield,
            required_safety_factor: Some(1.5),
            display_bands: vec![SafetyFactorBand {
                label: "green".into(),
                min_sf: 1.0,
                max_sf: 10.0,
                color_rgb: [0, 255, 0],
            }],
        };
        let report = assess_failure(&material, &demands, &policy).unwrap();
        assert_eq!(report.elements.len(), 1);
        assert!((report.elements[0].safety_factor.unwrap() - 2.0).abs() < 1e-12);
        assert_eq!(report.elements[0].accepted, Some(true));
        assert_eq!(report.elements[0].display_band.as_deref(), Some("green"));
        let prov = &report.elements[0].allowables[0];
        assert_eq!(prov.property, "strength.yield_pa");
        assert_eq!(prov.source, "unit-test handbook citation");
        assert_eq!(prov.reference_temperature_k, Some(293.15));
    }

    #[test]
    fn principal_and_mohr_coulomb_use_separate_provenance_and_fail_below_required() {
        let material = test_material();
        let tension = vec![ElementStressDemand {
            element_id: 1,
            voigt_stress_pa: [300e6, 0.0, 0.0, 0.0, 0.0, 0.0],
        }];
        let principal_policy = FailurePolicy {
            criterion: FailureCriterion::MaxPrincipalStress,
            required_safety_factor: Some(2.0),
            display_bands: vec![],
        };
        let report = assess_failure(&material, &tension, &principal_policy).unwrap();
        let util = report.elements[0].utilisation;
        assert!((util - 0.75).abs() < 1e-12, "{util}");
        assert_eq!(report.elements[0].accepted, Some(false));
        assert_eq!(
            report.elements[0].allowables[0].property,
            "strength.ultimate_pa"
        );

        let compression = vec![ElementStressDemand {
            element_id: 2,
            voigt_stress_pa: [-300e6, 0.0, 0.0, 0.0, 0.0, 0.0],
        }];
        let report = assess_failure(&material, &compression, &principal_policy).unwrap();
        assert!((report.elements[0].utilisation - 1.2).abs() < 1e-12);
        assert!(report.elements[0].allowables[0]
            .property
            .contains("strength.yield_pa"));

        let mc_policy = FailurePolicy {
            criterion: FailureCriterion::MohrCoulomb,
            required_safety_factor: None,
            display_bands: vec![],
        };
        let mc = assess_failure(&material, &tension, &mc_policy).unwrap();
        assert_eq!(mc.elements[0].allowables.len(), 2);
        assert!(mc.elements[0].safety_factor.is_some());
    }

    #[test]
    fn missing_strength_or_bad_policy_refuses_by_name() {
        let mut material = test_material();
        material.strength = None;
        let demands = vec![ElementStressDemand {
            element_id: 1,
            voigt_stress_pa: [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        }];
        let err = assess_failure(&material, &demands, &FailurePolicy::default()).unwrap_err();
        assert!(err.to_string().contains("strength"), "{err}");

        material.strength = test_material().strength;
        let bad_policy = FailurePolicy {
            criterion: FailureCriterion::VonMisesYield,
            required_safety_factor: Some(0.0),
            display_bands: vec![],
        };
        let err = assess_failure(&material, &demands, &bad_policy).unwrap_err();
        assert!(matches!(err, FailureError::InvalidPolicy { .. }));
    }

    #[test]
    fn principal_stress_cubic_matches_uniaxial_and_pure_shear() {
        let p = principal_stresses_pa([10.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        assert!((p[0] - 10.0).abs() < 1e-12);
        assert!(p[1].abs() < 1e-12 && p[2].abs() < 1e-12);
        let shear = principal_stresses_pa([0.0, 0.0, 0.0, 5.0, 0.0, 0.0]);
        assert!((shear[0] - 5.0).abs() < 1e-12);
        assert!((shear[1]).abs() < 1e-12);
        assert!((shear[2] + 5.0).abs() < 1e-12);
        assert!(
            (von_mises_pa([0.0, 0.0, 0.0, 5.0, 0.0, 0.0]) - 3.0_f64.sqrt() * 5.0).abs() < 1e-12
        );
    }
}
