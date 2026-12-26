// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Milestone 6: additive engineering-material schema extensions.
//!
//! This packet is versioned separately (`bb-material-ext/1`) and loaded beside
//! the existing `0.1.0` material record, so old files and hashes are unchanged.
//! Temperature lookup interpolates only inside a supplied table range and
//! refuses extrapolation; engineering-to-true/plastic conversion is explicit.

use serde::{Deserialize, Serialize};
use thiserror::Error;

pub const MATERIAL_EXT_SCHEMA_VERSION: &str = "bb-material-ext/1";

#[derive(Debug, Error)]
pub enum MaterialV2Error {
    #[error(
        "material extension schema_version '{found}' is not supported (expected '{expected}')"
    )]
    UnsupportedSchema { found: String, expected: String },
    #[error("material extension JSON error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("material extension field '{field}' is invalid: {reason}")]
    Invalid { field: &'static str, reason: String },
    #[error("temperature {requested_k} K is outside table range [{min_k}, {max_k}] K for '{table}'; extrapolation is refused")]
    TemperatureOutOfRange {
        table: String,
        requested_k: f64,
        min_k: f64,
        max_k: f64,
    },
    #[error("curve conversion refused at point {index}: {reason}")]
    CurveConversion { index: usize, reason: String },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PropertyProvenance {
    pub field: String,
    pub source: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub standard: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub table: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub uncertainty: Option<f64>,
}

impl PropertyProvenance {
    fn validate(&self) -> Result<(), MaterialV2Error> {
        if self.field.trim().is_empty() || self.source.trim().is_empty() {
            return Err(MaterialV2Error::Invalid {
                field: "provenance",
                reason: "field and source must both be non-empty".into(),
            });
        }
        if let Some(u) = self.uncertainty {
            if !u.is_finite() || u < 0.0 {
                return Err(MaterialV2Error::Invalid {
                    field: "provenance.uncertainty",
                    reason: format!("must be finite and non-negative, got {u}"),
                });
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct TemperatureValue {
    pub temperature_k: f64,
    pub value: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct TemperatureTable {
    pub property: String,
    pub unit: String,
    pub points: Vec<TemperatureValue>,
}

impl TemperatureTable {
    pub fn validate(&self) -> Result<(), MaterialV2Error> {
        if self.property.trim().is_empty() || self.unit.trim().is_empty() {
            return Err(MaterialV2Error::Invalid {
                field: "temperature_table",
                reason: "property and unit must be non-empty".into(),
            });
        }
        if self.points.len() < 2 {
            return Err(MaterialV2Error::Invalid {
                field: "temperature_table.points",
                reason: "at least two points are required for interpolation".into(),
            });
        }
        let mut previous = f64::NEG_INFINITY;
        for (i, p) in self.points.iter().enumerate() {
            if !p.temperature_k.is_finite() || !p.value.is_finite() {
                return Err(MaterialV2Error::Invalid {
                    field: "temperature_table.points",
                    reason: format!("point {i} has non-finite temperature or value"),
                });
            }
            if p.temperature_k <= previous {
                return Err(MaterialV2Error::Invalid {
                    field: "temperature_table.points",
                    reason: format!(
                        "point {i} temperature {} K is not strictly increasing",
                        p.temperature_k
                    ),
                });
            }
            previous = p.temperature_k;
        }
        Ok(())
    }

    /// Linear interpolation inside the table. Temperatures outside the first
    /// and last point are refused, never extrapolated.
    pub fn lookup(&self, temperature_k: f64) -> Result<f64, MaterialV2Error> {
        self.validate()?;
        let min_k = self.points[0].temperature_k;
        let max_k = self.points[self.points.len() - 1].temperature_k;
        if !temperature_k.is_finite() || temperature_k < min_k || temperature_k > max_k {
            return Err(MaterialV2Error::TemperatureOutOfRange {
                table: self.property.clone(),
                requested_k: temperature_k,
                min_k,
                max_k,
            });
        }
        for pair in self.points.windows(2) {
            let (lo, hi) = (&pair[0], &pair[1]);
            if temperature_k >= lo.temperature_k && temperature_k <= hi.temperature_k {
                let span = hi.temperature_k - lo.temperature_k;
                if span == 0.0 {
                    return Ok(lo.value);
                }
                let t = (temperature_k - lo.temperature_k) / span;
                return Ok(lo.value + t * (hi.value - lo.value));
            }
        }
        Err(MaterialV2Error::TemperatureOutOfRange {
            table: self.property.clone(),
            requested_k: temperature_k,
            min_k,
            max_k,
        })
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct EngineeringPoint {
    pub engineering_strain: f64,
    pub engineering_stress_pa: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct TruePlasticPoint {
    pub true_strain: f64,
    pub true_stress_pa: f64,
    pub plastic_strain: f64,
}

/// Converts engineering stress-strain points to true stress/true strain and
/// plastic strain:
/// `sigma_true = sigma_eng * (1 + eps_eng)`,
/// `eps_true = ln(1 + eps_eng)`,
/// `eps_plastic = eps_true - sigma_true / E`.
/// Requires `E > 0`, `eps_eng > -1`; every point must lie past yield (plastic
/// strain >= 0), otherwise the conversion is refused by point index.
pub fn engineering_to_true_plastic(
    points: &[EngineeringPoint],
    e_pa: f64,
) -> Result<Vec<TruePlasticPoint>, MaterialV2Error> {
    if !e_pa.is_finite() || e_pa <= 0.0 {
        return Err(MaterialV2Error::Invalid {
            field: "e_pa",
            reason: format!("Young's modulus must be finite and positive, got {e_pa}"),
        });
    }
    let mut out = Vec::with_capacity(points.len());
    for (index, p) in points.iter().enumerate() {
        if !p.engineering_strain.is_finite() || !p.engineering_stress_pa.is_finite() {
            return Err(MaterialV2Error::CurveConversion {
                index,
                reason: "non-finite strain or stress".into(),
            });
        }
        if p.engineering_strain <= -1.0 {
            return Err(MaterialV2Error::CurveConversion {
                index,
                reason: format!(
                    "engineering strain {} must be > -1 for ln(1+eps)",
                    p.engineering_strain
                ),
            });
        }
        let true_strain = (1.0 + p.engineering_strain).ln();
        let true_stress = p.engineering_stress_pa * (1.0 + p.engineering_strain);
        let plastic_strain = true_strain - true_stress / e_pa;
        if plastic_strain < -1e-12 {
            return Err(MaterialV2Error::CurveConversion {
                index,
                reason: format!("point lies before yield: plastic strain {plastic_strain:.3e} < 0"),
            });
        }
        out.push(TruePlasticPoint {
            true_strain,
            true_stress_pa: true_stress,
            plastic_strain: plastic_strain.max(0.0),
        });
    }
    Ok(out)
}

/// Additive material extension packet carried beside a `0.1.0` material record.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct MaterialExtension {
    pub schema_version: String,
    pub material_name: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub provenance: Vec<PropertyProvenance>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub temperature_tables: Vec<TemperatureTable>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engineering_curve: Option<Vec<EngineeringPoint>>,
}

impl MaterialExtension {
    pub fn from_json_str(raw: &str) -> Result<Self, MaterialV2Error> {
        let ext: Self = serde_json::from_str(raw)?;
        ext.validate()?;
        Ok(ext)
    }

    pub fn validate(&self) -> Result<(), MaterialV2Error> {
        if self.schema_version != MATERIAL_EXT_SCHEMA_VERSION {
            return Err(MaterialV2Error::UnsupportedSchema {
                found: self.schema_version.clone(),
                expected: MATERIAL_EXT_SCHEMA_VERSION.into(),
            });
        }
        if self.material_name.trim().is_empty() {
            return Err(MaterialV2Error::Invalid {
                field: "material_name",
                reason: "must not be empty".into(),
            });
        }
        for p in &self.provenance {
            p.validate()?;
        }
        for table in &self.temperature_tables {
            table.validate()?;
        }
        if let Some(curve) = &self.engineering_curve {
            if curve.is_empty() {
                return Err(MaterialV2Error::Invalid {
                    field: "engineering_curve",
                    reason: "must not be empty when present".into(),
                });
            }
            for (i, p) in curve.iter().enumerate() {
                if !p.engineering_strain.is_finite() || !p.engineering_stress_pa.is_finite() {
                    return Err(MaterialV2Error::Invalid {
                        field: "engineering_curve",
                        reason: format!("point {i} has non-finite values"),
                    });
                }
            }
        }
        Ok(())
    }

    pub fn to_json_pretty(&self) -> Result<String, MaterialV2Error> {
        self.validate()?;
        Ok(serde_json::to_string_pretty(self)?)
    }

    /// Looks up one named temperature table at a temperature, refusing
    /// extrapolation.
    pub fn lookup_temperature(
        &self,
        property: &str,
        temperature_k: f64,
    ) -> Result<f64, MaterialV2Error> {
        let table = self
            .temperature_tables
            .iter()
            .find(|t| t.property == property)
            .ok_or_else(|| MaterialV2Error::Invalid {
                field: "temperature_tables",
                reason: format!("no table named '{property}'"),
            })?;
        table.lookup(temperature_k)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn extension() -> MaterialExtension {
        MaterialExtension {
            schema_version: MATERIAL_EXT_SCHEMA_VERSION.into(),
            material_name: "Ti-6Al-4V".into(),
            provenance: vec![PropertyProvenance {
                field: "elastic.e_pa".into(),
                source: "unit-test citation".into(),
                standard: Some("ASTM E8".into()),
                table: Some("table 2".into()),
                note: None,
                uncertainty: Some(0.02),
            }],
            temperature_tables: vec![TemperatureTable {
                property: "elastic.e_pa".into(),
                unit: "Pa".into(),
                points: vec![
                    TemperatureValue {
                        temperature_k: 293.15,
                        value: 114e9,
                    },
                    TemperatureValue {
                        temperature_k: 573.15,
                        value: 100e9,
                    },
                ],
            }],
            engineering_curve: Some(vec![
                EngineeringPoint {
                    engineering_strain: 0.01,
                    engineering_stress_pa: 900e6,
                },
                EngineeringPoint {
                    engineering_strain: 0.1,
                    engineering_stress_pa: 950e6,
                },
            ]),
        }
    }

    #[test]
    fn extension_round_trips_and_interpolates_only_inside_range() {
        let ext = extension();
        let json = ext.to_json_pretty().unwrap();
        let back = MaterialExtension::from_json_str(&json).unwrap();
        assert_eq!(back, ext);
        assert!((back.lookup_temperature("elastic.e_pa", 293.15).unwrap() - 114e9).abs() < 1.0);
        let mid = back.lookup_temperature("elastic.e_pa", 433.15).unwrap();
        assert!((mid - 107e9).abs() < 1.0);
        let err = back.lookup_temperature("elastic.e_pa", 600.0).unwrap_err();
        assert!(matches!(err, MaterialV2Error::TemperatureOutOfRange { .. }));
        assert!(err.to_string().contains("extrapolation is refused"));
    }

    #[test]
    fn curve_conversion_matches_identities_and_refuses_pre_yield() {
        let curve = extension().engineering_curve.unwrap();
        let converted = engineering_to_true_plastic(&curve, 110e9).unwrap();
        assert_eq!(converted.len(), 2);
        let p = &converted[0];
        assert!((p.true_strain - (1.01_f64).ln()).abs() < 1e-15);
        assert!((p.true_stress_pa - 900e6 * 1.01).abs() < 1e-6);
        assert!((p.plastic_strain - (p.true_strain - p.true_stress_pa / 110e9)).abs() < 1e-15);

        let elastic = vec![EngineeringPoint {
            engineering_strain: 1e-6,
            engineering_stress_pa: 1e6,
        }];
        let err = engineering_to_true_plastic(&elastic, 110e9).unwrap_err();
        assert!(matches!(
            err,
            MaterialV2Error::CurveConversion { index: 0, .. }
        ));
    }

    #[test]
    fn future_schema_and_unknown_fields_are_refused() {
        let raw = r#"{"schema_version":"bb-material-ext/9","material_name":"X"}"#;
        assert!(matches!(
            MaterialExtension::from_json_str(raw),
            Err(MaterialV2Error::UnsupportedSchema { .. })
        ));
        let raw = r#"{"schema_version":"bb-material-ext/1","material_name":"X","bogus":1}"#;
        assert!(matches!(
            MaterialExtension::from_json_str(raw),
            Err(MaterialV2Error::Json(_))
        ));
    }
}
