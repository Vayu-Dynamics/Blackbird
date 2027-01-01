// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Airfoil geometry representation:
//! - NACA 4-digit analytical generator
//! - UIUC .dat parser (Selig and Lednicer formats)
//! - Kulfan CST (Class/Shape Transformation) canonical representation

use nalgebra::{DMatrix, DVector};
use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum AirfoilError {
    #[error("invalid NACA 4-digit code '{0}' (expected 4 ASCII digits, e.g. '0012' or '2412')")]
    InvalidNacaCode(String),
    #[error("invalid NACA 4-digit parameters: {0}")]
    InvalidNacaParams(String),
    #[error("failed to parse UIUC .dat airfoil: {0}")]
    InvalidDatFormat(String),
    #[error("CST fitting failed: {0}")]
    CstFitFailed(String),
    #[error(
        "{requested} points per side is too few to describe a surface; the minimum is \
         {minimum}, which is one chord point on each side of the leading edge"
    )]
    TooFewPoints { requested: usize, minimum: usize },
}

/// Fewest points per side an airfoil surface may be sampled with.
///
/// The sampler walks `beta` from 0 to pi over `n - 1` intervals, so `n = 1`
/// divides by zero. `n = 2` gives the leading edge and the trailing edge and
/// nothing in between, which a panel method cannot use, so the documented floor
/// is 3 and anything smaller is refused rather than raised to a silent minimum.
pub const MIN_POINTS_PER_SIDE: usize = 3;

/// Canonical 2D airfoil section ordered in Selig convention (upper TE -> LE -> lower TE).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Airfoil {
    pub name: String,
    /// Normalized `(x/c, z/c)` coordinates, TE-upper -> LE -> TE-lower.
    pub points: Vec<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cst: Option<CstAirfoil>,
}

/// Kulfan CST parameterization (`N1 = 0.5`, `N2 = 1.0`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CstAirfoil {
    pub upper_weights: Vec<f64>,
    pub lower_weights: Vec<f64>,
    pub dz_te: f64,
}

fn binomial(n: usize, k: usize) -> f64 {
    let mut res = 1.0_f64;
    for i in 0..k {
        res *= (n - i) as f64 / (i + 1) as f64;
    }
    res
}

fn bernstein(n: usize, i: usize, x: f64) -> f64 {
    binomial(n, i) * x.powi(i as i32) * (1.0 - x).powi((n - i) as i32)
}

fn class_function(x: f64) -> f64 {
    if x <= 0.0 || x >= 1.0 {
        0.0
    } else {
        x.sqrt() * (1.0 - x)
    }
}

impl CstAirfoil {
    /// Evaluates upper and lower surface z/c at chordwise station `x` in `[0, 1]`.
    pub fn evaluate_surfaces(&self, x: f64) -> (f64, f64) {
        let c = class_function(x);
        let n_u = self.upper_weights.len().saturating_sub(1);
        let s_u: f64 = self
            .upper_weights
            .iter()
            .enumerate()
            .map(|(i, w)| w * bernstein(n_u, i, x))
            .sum();

        let n_l = self.lower_weights.len().saturating_sub(1);
        let s_l: f64 = self
            .lower_weights
            .iter()
            .enumerate()
            .map(|(i, w)| w * bernstein(n_l, i, x))
            .sum();

        let z_u = c * s_u + 0.5 * x * self.dz_te;
        let z_l = c * s_l - 0.5 * x * self.dz_te;
        (z_u, z_l)
    }

    /// Samples the CST airfoil in Selig order (upper TE -> LE -> lower TE).
    ///
    /// `points_per_side` is a resolution: the old `max(16)` turned a requested
    /// 8-point surface into a 16-point one, so a caller comparing resolutions
    /// was quietly given the same geometry twice. Fewer than
    /// [`MIN_POINTS_PER_SIDE`] is refused.
    pub fn to_coordinates(
        &self,
        points_per_side: usize,
    ) -> Result<Vec<[f64; 2]>, AirfoilError> {
        if points_per_side < MIN_POINTS_PER_SIDE {
            return Err(AirfoilError::TooFewPoints {
                requested: points_per_side,
                minimum: MIN_POINTS_PER_SIDE,
            });
        }
        let n = points_per_side;
        let mut pts = Vec::with_capacity(2 * n - 1);
        // Upper surface: TE (1.0) -> LE (0.0)
        for i in 0..n {
            let beta = std::f64::consts::PI * (i as f64) / ((n - 1) as f64);
            let x = 0.5 * (1.0 + beta.cos());
            let (z_u, _) = self.evaluate_surfaces(x);
            pts.push([x, z_u]);
        }
        // Lower surface: LE (skip 0.0) -> TE (1.0)
        for i in 1..n {
            let beta = std::f64::consts::PI * (i as f64) / ((n - 1) as f64);
            let x = 0.5 * (1.0 - beta.cos());
            let (_, z_l) = self.evaluate_surfaces(x);
            pts.push([x, z_l]);
        }
        Ok(pts)
    }

    /// Fits a CST representation of Bernstein order `order` to upper/lower points.
    pub fn fit_from_points(points: &[[f64; 2]], order: usize) -> Result<Self, AirfoilError> {
        if points.len() < 10 {
            return Err(AirfoilError::CstFitFailed("too few points".into()));
        }
        let le_idx = points
            .iter()
            .enumerate()
            .min_by(|a, b| a.1[0].total_cmp(&b.1[0]))
            .map(|(i, _)| i)
            .ok_or_else(|| AirfoilError::CstFitFailed("empty points".into()))?;

        let upper = &points[..=le_idx];
        let lower = &points[le_idx..];
        // Both slices are non-empty (`le_idx` indexes into `points`), so index
        // them directly: the old `.unwrap_or(0.0)` would have read a missing
        // trailing-edge ordinate as a zero gap and fitted a closed trailing edge
        // to an open one.
        let dz_te = (upper[0][1] - lower[lower.len() - 1][1]).abs();

        let fit_surface = |surf: &[[f64; 2]], sign: f64| -> Result<Vec<f64>, AirfoilError> {
            let interior: Vec<[f64; 2]> = surf
                .iter()
                .copied()
                .filter(|p| p[0] > 1e-4 && p[0] < 1.0 - 1e-4)
                .collect();
            let m = interior.len();
            let k = order + 1;
            if m < k {
                return Err(AirfoilError::CstFitFailed(
                    "insufficient interior points for CST order".into(),
                ));
            }
            let mut a = DMatrix::<f64>::zeros(m, k);
            let mut b = DVector::<f64>::zeros(m);
            for (row, p) in interior.iter().enumerate() {
                let x = p[0];
                let c = class_function(x);
                b[row] = p[1] - 0.5 * sign * x * dz_te;
                for col in 0..k {
                    a[(row, col)] = c * bernstein(order, col, x);
                }
            }
            let ata = a.transpose() * &a;
            let atb = a.transpose() * b;
            let sol = ata
                .lu()
                .solve(&atb)
                .ok_or_else(|| AirfoilError::CstFitFailed("singular normal equations".into()))?;
            Ok(sol.iter().copied().collect())
        };

        let upper_weights = fit_surface(upper, 1.0)?;
        let lower_weights = fit_surface(lower, -1.0)?;
        Ok(Self {
            upper_weights,
            lower_weights,
            dz_te,
        })
    }
}

impl Airfoil {
    /// Generates a NACA 4-digit airfoil with cosine clustering and sharp trailing edge.
    pub fn naca4(code: &str, points_per_side: usize) -> Result<Self, AirfoilError> {
        let trimmed = code.trim();
        let digits: Vec<u32> = trimmed
            .chars()
            .map(|c| c.to_digit(10))
            .collect::<Option<Vec<_>>>()
            .ok_or_else(|| AirfoilError::InvalidNacaCode(code.to_string()))?;
        if digits.len() != 4 {
            return Err(AirfoilError::InvalidNacaCode(code.to_string()));
        }

        // A panel count is a resolution. `max(20)` used to give a requested
        // 12-point airfoil 20 points, so a grid study on the panel count
        // silently stopped refining.
        if points_per_side < MIN_POINTS_PER_SIDE {
            return Err(AirfoilError::TooFewPoints {
                requested: points_per_side,
                minimum: MIN_POINTS_PER_SIDE,
            });
        }
        let m = digits[0] as f64 / 100.0;
        let p = digits[1] as f64 / 10.0;
        let t = (digits[2] * 10 + digits[3]) as f64 / 100.0;
        let mut foil = Self::naca4_params(m, p, t, points_per_side)?;
        foil.name = format!("NACA {trimmed}");
        Ok(foil)
    }

    /// Generates a NACA 4-digit section from numeric parameters: maximum
    /// camber fraction `m` (0..=0.09), camber position `p` (0 < p < 1 when
    /// camber is nonzero) and thickness ratio `t` (positive, e.g. 0.12).
    ///
    /// This is the one NACA 4-digit generator: `naca4` parses the code and
    /// delegates here, and CAD callers with a numeric thickness (which may
    /// not be an exact two-digit percentage) reuse the same formulas without
    /// a second copy.
    pub fn naca4_params(
        m: f64,
        p: f64,
        t: f64,
        points_per_side: usize,
    ) -> Result<Self, AirfoilError> {
        if !(m.is_finite() && p.is_finite() && t.is_finite()) {
            return Err(AirfoilError::InvalidNacaParams(format!(
                "camber ({m}), camber position ({p}) and thickness ({t}) must be finite"
            )));
        }
        if m < 0.0 || m > 0.09 {
            return Err(AirfoilError::InvalidNacaParams(format!(
                "camber {m} must be in 0..=0.09 (fraction of chord)"
            )));
        }
        if m > 0.0 && !(p > 0.0 && p < 1.0) {
            return Err(AirfoilError::InvalidNacaParams(format!(
                "camber position {p} must be in (0, 1) when camber is {m}"
            )));
        }
        if t <= 0.0 || t > 0.40 {
            return Err(AirfoilError::InvalidNacaParams(format!(
                "thickness ratio {t} must be in (0, 0.40]"
            )));
        }
        if points_per_side < MIN_POINTS_PER_SIDE {
            return Err(AirfoilError::TooFewPoints {
                requested: points_per_side,
                minimum: MIN_POINTS_PER_SIDE,
            });
        }
        let n = points_per_side;

        let thickness = |x: f64| -> f64 {
            5.0 * t
                * (0.2969 * x.sqrt() - 0.1260 * x - 0.3516 * x.powi(2) + 0.2843 * x.powi(3)
                    - 0.1036 * x.powi(4))
        };
        let camber = |x: f64| -> (f64, f64) {
            if m == 0.0 || p == 0.0 {
                (0.0, 0.0)
            } else if x < p {
                let yc = (m / (p * p)) * (2.0 * p * x - x * x);
                let dyc = (2.0 * m / (p * p)) * (p - x);
                (yc, dyc)
            } else {
                let yc = (m / ((1.0 - p) * (1.0 - p))) * ((1.0 - 2.0 * p) + 2.0 * p * x - x * x);
                let dyc = (2.0 * m / ((1.0 - p) * (1.0 - p))) * (p - x);
                (yc, dyc)
            }
        };

        let mut upper = Vec::with_capacity(n);
        let mut lower = Vec::with_capacity(n);

        for i in 0..n {
            let beta = std::f64::consts::PI * (i as f64) / ((n - 1) as f64);
            let x = 0.5 * (1.0 - beta.cos());
            let yt = thickness(x);
            let (yc, dyc) = camber(x);
            let theta = dyc.atan();
            upper.push([x - yt * theta.sin(), yc + yt * theta.cos()]);
            lower.push([x + yt * theta.sin(), yc - yt * theta.cos()]);
        }

        let mut points = Vec::with_capacity(2 * n - 1);
        for pt in upper.iter().rev() {
            points.push(*pt);
        }
        for pt in lower.iter().skip(1) {
            points.push(*pt);
        }

        let cst = CstAirfoil::fit_from_points(&points, 6).ok();
        Ok(Self {
            name: format!("NACA {m:.2}{p:.1}{t:.2}"),
            points,
            cst,
        })
    }

    /// Parses a UIUC `.dat` airfoil file in either Selig or Lednicer format.
    ///
    /// The first non-blank line is the name; every later non-blank line
    /// must start with two finite coordinates (extra trailing tokens are
    /// ignored). A malformed or non-finite coordinate line is refused by
    /// line number rather than silently dropped, so the parsed geometry is
    /// always the file's geometry. A Lednicer point-count header (either
    /// value above 2.0, since normalized Selig coordinates stay near 1)
    /// must declare whole counts of at least 3 per surface that exactly
    /// account for the body points; fractional, undersized, oversized, or
    /// mismatched counts are refused rather than rounded or truncated.
    /// At the Lednicer join only an exact repeat of the upper
    /// leading-edge point is skipped; a distinct lower leading-edge
    /// point (a blunt leading edge) is kept, as in Selig order. Each
    /// Lednicer surface must itself start at the leading edge: a
    /// single truncated surface is refused even though the other
    /// surface's nose point survives the join.
    /// Geometry points must sit in the normalized range (x/c in [0, 1]
    /// within a 1%-of-chord tolerance for the small leading-edge dip
    /// surface-offset generators emit, |z/c| at most 1); a point far
    /// outside it is a wrong-unit or corrupt file and is refused by
    /// value rather than solved as a section it is not. A point repeated
    /// consecutively is a zero-length segment and is likewise refused;
    /// the closed trailing edge (first point repeated as the last) is
    /// not consecutive and stays valid. Points must also be in section
    /// order (upper TE -> LE -> lower TE, which is what a Lednicer
    /// file's two surfaces join into): x falls to the leading edge and
    /// rises after it, allowing 0.1%-of-chord rounding jitter and
    /// equal-x points such as a blunt trailing edge. A scrambled
    /// surface or a single surface with no return side is refused
    /// rather than solved as crossing panels. The leading edge must
    /// likewise sit at x/c = 0 and the trailing edge at x/c = 1, each
    /// within the same 1%-of-chord tolerance; a file truncated short
    /// of either end is refused rather than solved as a section it
    /// is not. The chord line must likewise sit on the z = 0 datum:
    /// the leading-edge datum (midpoint of any blunt LE face) within
    /// 2% of chord of z = 0, and the trailing-edge datum (midpoint
    /// of the two TE points) within 2% of chord of the leading-edge
    /// datum, so a section shifted or rotated in z is refused rather
    /// than solved at an incidence it does not declare; camber
    /// mid-chord and a blunt face's span are not datum and stay
    /// legal. The upper surface must also stay at or above the lower
    /// surface, allowing 0.1%-of-chord rounding: a file whose surfaces
    /// cross (negative thickness, e.g. swapped surfaces) is refused
    /// rather than solved as a self-intersecting section, while zero
    /// thickness where the surfaces meet at the leading or trailing
    /// edge stays valid.
    pub fn from_uiuc_dat(content: &str) -> Result<Self, AirfoilError> {
        let mut name: Option<String> = None;
        let mut coords = Vec::<[f64; 2]>::new();
        for (index, raw) in content.lines().enumerate() {
            let line = raw.trim();
            if line.is_empty() {
                continue;
            }
            if name.is_none() {
                name = Some(line.to_string());
                continue;
            }
            let mut tokens = line.split_whitespace();
            let parsed = match (tokens.next(), tokens.next()) {
                (Some(x), Some(y)) => match (x.parse::<f64>(), y.parse::<f64>()) {
                    (Ok(x), Ok(y)) if x.is_finite() && y.is_finite() => Some([x, y]),
                    _ => None,
                },
                _ => None,
            };
            match parsed {
                Some(point) => coords.push(point),
                None => {
                    return Err(AirfoilError::InvalidDatFormat(format!(
                        "line {} is not a finite coordinate pair: `{line}`",
                        index + 1
                    )));
                }
            }
        }
        let name = name.ok_or_else(|| AirfoilError::InvalidDatFormat("empty file".into()))?;
        if coords.len() < 6 {
            return Err(AirfoilError::InvalidDatFormat(
                "fewer than 6 coordinate pairs".into(),
            ));
        }

        // 1%-of-chord x tolerance, shared by the range, leading-edge,
        // and trailing-edge checks below.
        const X_TOLERANCE: f64 = 0.01;

        // Lednicer files begin with a point-count header line. Either value
        // above 2.0 marks a header: normalized Selig coordinates stay near
        // 1, and requiring both let a one-sided header (e.g. `30. -5.`)
        // fall through to Selig, turning the header into geometry.
        let points = if coords[0][0] > 2.0 || coords[0][1] > 2.0 {
            let body = &coords[1..];
            let (raw_up, raw_lo) = (coords[0][0], coords[0][1]);
            // Validate before casting: `.round() as usize` silently rounded
            // fractional counts, bypassed the per-surface floor, and
            // saturated on huge counts so the sum could overflow.
            let valid_count =
                |count: f64| count.fract() == 0.0 && count >= 3.0 && count <= body.len() as f64;
            if !valid_count(raw_up) || !valid_count(raw_lo) {
                return Err(AirfoilError::InvalidDatFormat(format!(
                    "Lednicer point counts ({raw_up}, {raw_lo}) must be whole numbers \
                     of at least 3 and no more than the {} body points",
                    body.len()
                )));
            }
            let n_up = raw_up as usize;
            let n_lo = raw_lo as usize;
            if body.len() != n_up + n_lo {
                return Err(AirfoilError::InvalidDatFormat(format!(
                    "Lednicer point counts declare {n_up} + {n_lo} = {} body points \
                     but the file has {}",
                    n_up + n_lo,
                    body.len()
                )));
            }
            // Each Lednicer surface runs leading edge -> trailing edge,
            // so each surface's first point must itself reach the nose.
            // The joined-loop foremost-point check below cannot see a
            // single truncated surface: the other surface's distinct
            // leading-edge point is kept at the join, so min-x still
            // reaches 0 while the truncated surface's missing nose
            // segment is silently replaced by a straight chord.
            for (surface, first) in [("upper", body[0]), ("lower", body[n_up])] {
                if first[0] > X_TOLERANCE {
                    return Err(AirfoilError::InvalidDatFormat(format!(
                        "leading edge is not at x/c = 0: Lednicer {surface} surface \
                         starts at ({}, {}), short of the nose",
                        first[0], first[1]
                    )));
                }
            }
            let mut out = Vec::with_capacity(n_up + n_lo);
            for pt in body[..n_up].iter().rev() {
                out.push(*pt);
            }
            // The lower surface's first point is skipped only when it
            // exactly repeats the upper surface's leading-edge point
            // (the join would otherwise be a consecutive duplicate).
            // A distinct lower leading-edge point — a blunt leading
            // edge states one per surface — is geometry and is kept,
            // matching the Selig loop; skipping it unconditionally
            // silently solved a section the file does not state.
            let lower = &body[n_up..n_up + n_lo];
            let lower = if lower.first() == Some(&body[0]) {
                &lower[1..]
            } else {
                lower
            };
            out.extend_from_slice(lower);
            out
        } else {
            coords
        };

        // Normalized range: x/c spans [0, 1] and no real section is a
        // full chord thick, so |z/c| stays under 1. The 1%-of-chord
        // x tolerance covers rounding and the small negative leading-edge
        // dip of surface-offset coordinates (the NACA generator's own
        // upper surface dips ~1e-4 below 0); anything farther out is a
        // wrong-unit (percent, millimetre) or corrupt file that used to
        // parse and solve as a section it is not.
        for point in &points {
            let (x, z) = (point[0], point[1]);
            if !(-X_TOLERANCE..=1.0 + X_TOLERANCE).contains(&x) || z.abs() > 1.0 {
                return Err(AirfoilError::InvalidDatFormat(format!(
                    "coordinate ({x}, {z}) is outside the normalized airfoil \
                     range x/c in [0, 1], |z/c| <= 1"
                )));
            }
        }

        // A point repeated immediately after itself is a zero-length
        // segment in the section loop (a degenerate panel downstream),
        // so it is refused rather than solved. Only exact repeats: dense
        // leading-edge clustering legitimately places distinct points
        // arbitrarily close, and the closed trailing edge repeats the
        // first point as the last, which is not consecutive in loop
        // order and stays valid.
        for pair in points.windows(2) {
            if pair[0] == pair[1] {
                return Err(AirfoilError::InvalidDatFormat(format!(
                    "coordinate ({}, {}) is repeated consecutively: a zero-length \
                     segment is not a section point",
                    pair[0][0], pair[0][1]
                )));
            }
        }

        // Section order: upper TE -> LE -> lower TE, so x falls to the
        // leading edge (the minimum-x point) and rises after it. Equal
        // x is fine (a blunt trailing edge, a vertical leading-edge
        // face) and a reversal of at most 0.1% of chord is coordinate
        // rounding; anything larger is a scrambled surface that would
        // reach the panel solver as crossing panels. The leading edge
        // needs at least two points on each side (TE, one surface
        // point, LE): a lone surface has no return side and is not a
        // section, whichever direction it runs.
        const X_ORDER_TOLERANCE: f64 = 0.001;
        let le_idx = points
            .iter()
            .enumerate()
            .min_by(|a, b| a.1[0].total_cmp(&b.1[0]))
            .map(|(index, _)| index)
            .unwrap_or(0);
        let out_of_order = le_idx < 2
            || points.len() - le_idx < 3
            || points[..=le_idx]
                .windows(2)
                .any(|pair| pair[1][0] > pair[0][0] + X_ORDER_TOLERANCE)
            || points[le_idx..]
                .windows(2)
                .any(|pair| pair[1][0] < pair[0][0] - X_ORDER_TOLERANCE);
        if out_of_order {
            return Err(AirfoilError::InvalidDatFormat(
                "coordinate points are not in section order (upper trailing edge -> \
                 leading edge -> lower trailing edge): x must fall to the leading \
                 edge and rise after it"
                    .to_string(),
            ));
        }

        // The leading edge must actually be at x/c = 0 (within the same
        // 1%-of-chord tolerance as the range check), mirroring the
        // trailing-edge check below: everything downstream assumes the
        // foremost point is the nose there — the panel solver wraps its
        // panels around it, the CST fit anchors its shape functions at
        // it, and CAD lofts scale by the declared chord. A file
        // truncated short of the nose used to parse and solve as a
        // section whose chord starts mid-airfoil. The z datum is
        // checked with the trailing edge below.
        let foremost = points[le_idx];
        if foremost[0] > X_TOLERANCE {
            return Err(AirfoilError::InvalidDatFormat(format!(
                "leading edge is not at x/c = 0: foremost point ({}, {}) \
                 must reach the nose",
                foremost[0], foremost[1]
            )));
        }

        // The trailing edge must actually be at x/c = 1 (within the same
        // 1%-of-chord tolerance as the range check): everything downstream
        // assumes the first and last points are the TE there — the panel
        // solver puts the Kutta condition and wake on them and takes
        // moments about quarter-chord, the CST fit reads their z as the
        // TE gap, and CAD lofts scale by the declared chord. A file
        // truncated short of full chord (on either surface) used to parse
        // and solve as a section it is not. No z-gap limit: a blunt or
        // open trailing edge is a legal section; its midpoint is the
        // TE datum checked next.
        let first = points.first().copied().unwrap_or([0.0, 0.0]);
        let last = points.last().copied().unwrap_or([0.0, 0.0]);
        if first[0] < 1.0 - X_TOLERANCE || last[0] < 1.0 - X_TOLERANCE {
            return Err(AirfoilError::InvalidDatFormat(format!(
                "trailing edge is not at x/c = 1: first point ({}, {}) and last \
                 point ({}, {}) must both reach full chord",
                first[0], first[1], last[0], last[1]
            )));
        }

        // The chord line must sit on the z = 0 datum, mirroring the
        // x checks above: everything downstream takes incidence and
        // quarter-chord moments from that datum, so a section shifted
        // or rotated in z used to parse and solve at an incidence it
        // does not declare. The datum at each end is a midpoint, not
        // an endpoint: a blunt LE face or open TE spans a z range
        // whose centre is the chord line, and camber mid-chord is
        // not datum at all. The LE datum must sit within 2% of chord
        // of z = 0 (a shifted section) and the TE datum within 2% of
        // chord of the LE datum (a rotated one); the TE bound is
        // relative so a drooped section, whose TE datum sits below
        // z = 0 by design, stays legal.
        const Z_DATUM_TOLERANCE: f64 = 0.02;
        let le_z: Vec<f64> = points
            .iter()
            .filter(|point| point[0] == foremost[0])
            .map(|point| point[1])
            .collect();
        let le_datum = (le_z.iter().copied().fold(f64::INFINITY, f64::min)
            + le_z.iter().copied().fold(f64::NEG_INFINITY, f64::max))
            / 2.0;
        let te_datum = (first[1] + last[1]) / 2.0;
        if le_datum.abs() > Z_DATUM_TOLERANCE || (te_datum - le_datum).abs() > Z_DATUM_TOLERANCE {
            return Err(AirfoilError::InvalidDatFormat(format!(
                "chord line is not on the z/c = 0 datum: leading-edge                  datum z/c {le_datum} and trailing-edge datum z/c                  {te_datum} must both sit on it within 2% of chord"
            )));
        }

        // The upper surface must stay at or above the lower surface:
        // thickness is upper z minus lower z at each x/c, and a file
        // whose surfaces cross (swapped surfaces, a lower surface
        // rising through the upper one) is a self-intersecting section
        // with negative thickness that used to reach the panel solver
        // and the CST fit as if it were geometry. Both surfaces are
        // piecewise linear in x, so their difference is too and its
        // minimum on the overlap sits at a vertex x of one surface or
        // the other; checking every vertex x therefore catches a
        // crossing between vertices as well. At a given x a surface
        // can carry a range of z (a blunt leading-edge or trailing-edge
        // face, equal-x points, the rounding jitter the order check
        // allows), so compare the lowest upper z against the highest
        // lower z there. Meeting is not crossing: zero thickness at
        // the leading edge join and at a closed trailing edge, and a
        // blunt trailing edge's open gap, all stay valid, as does a
        // dip of at most 0.1% of chord (the order check's jitter
        // tolerance) from coordinate rounding. A vertex x outside the
        // other surface's span (an end inside the 1% tolerance) has
        // no counterpart to cross and is skipped.
        const Z_CROSSING_TOLERANCE: f64 = 0.001;
        let upper = &points[..=le_idx];
        let lower = &points[le_idx..];
        let z_range_at = |surface: &[[f64; 2]], x: f64| -> Option<(f64, f64)> {
            let mut range: Option<(f64, f64)> = None;
            for pair in surface.windows(2) {
                let (x1, z1) = (pair[0][0], pair[0][1]);
                let (x2, z2) = (pair[1][0], pair[1][1]);
                if x < x1.min(x2) || x > x1.max(x2) {
                    continue;
                }
                // A vertical segment (equal x) spans its whole z range
                // at this x; any other segment contributes the linearly
                // interpolated z.
                let (lo, hi) = if x1 == x2 {
                    (z1.min(z2), z1.max(z2))
                } else {
                    let z = z1 + (z2 - z1) * (x - x1) / (x2 - x1);
                    (z, z)
                };
                range = Some(match range {
                    None => (lo, hi),
                    Some((r_lo, r_hi)) => (r_lo.min(lo), r_hi.max(hi)),
                });
            }
            range
        };
        for point in &points {
            let x = point[0];
            if let (Some((upper_lo, _)), Some((_, lower_hi))) =
                (z_range_at(upper, x), z_range_at(lower, x))
            {
                if upper_lo < lower_hi - Z_CROSSING_TOLERANCE {
                    return Err(AirfoilError::InvalidDatFormat(format!(
                        "upper surface crosses below the lower surface at \
                         x/c = {x}: upper z/c {upper_lo} is below lower \
                         z/c {lower_hi} (negative thickness)"
                    )));
                }
            }
        }

        let cst = CstAirfoil::fit_from_points(&points, 6).ok();
        Ok(Self { name, points, cst })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn naca0012_is_symmetric_and_cst_fits() {
        let foil = Airfoil::naca4("0012", 65).unwrap();
        assert_eq!(foil.points.len(), 129);
        let max_z = foil.points.iter().map(|p| p[1]).fold(0.0_f64, f64::max);
        let min_z = foil.points.iter().map(|p| p[1]).fold(0.0_f64, f64::min);
        assert!((max_z + min_z).abs() < 1e-10);
        assert!((max_z - 0.06).abs() < 1e-3);
        let cst = foil.cst.as_ref().unwrap();
        let (zu, zl) = cst.evaluate_surfaces(0.3);
        assert!((zu + zl).abs() < 1e-6);
    }

    #[test]
    fn a_panel_count_is_honoured_or_refused_never_raised() {
        // `points_per_side.max(20)` and `.max(16)` replaced a requested
        // resolution with a larger one, so a grid study on the panel count
        // silently stopped refining: asking for 12 points and asking for 20
        // returned the same geometry. The count is now used as given.
        let f12 = Airfoil::naca4("0012", 12).expect("12 points per side is valid");
        let f20 = Airfoil::naca4("0012", 20).expect("20 points per side is valid");
        assert_eq!(f12.points.len(), 2 * 12 - 1);
        assert_eq!(f20.points.len(), 2 * 20 - 1);
        assert_ne!(
            f12.points.len(),
            f20.points.len(),
            "a finer panel count must produce more points"
        );

        // A trailing edge is closed (both surfaces meet) at the requested count.
        let first = f12.points.first().unwrap();
        let last = f12.points.last().unwrap();
        assert!((first[0] - 1.0).abs() < 1e-12 && (last[0] - 1.0).abs() < 1e-12);

        // Too few points to describe a surface is refused by name instead of
        // being raised to the old minimum.
        for requested in [0_usize, 1, 2] {
            let err = Airfoil::naca4("0012", requested).unwrap_err();
            assert!(
                matches!(
                    err,
                    AirfoilError::TooFewPoints {
                        requested: r,
                        minimum: MIN_POINTS_PER_SIDE
                    } if r == requested
                ),
                "{err}"
            );
            assert!(err.to_string().contains("minimum"), "{err}");
        }
        // The documented floor itself works.
        assert!(Airfoil::naca4("0012", MIN_POINTS_PER_SIDE).is_ok());

        // The CST sampler follows the same contract.
        let cst = f12.cst.clone().expect("naca4 carries a CST fit");
        assert_eq!(
            cst.to_coordinates(12).unwrap().len(),
            2 * 12 - 1,
            "the CST sampler must use the requested count"
        );
        assert!(matches!(
            cst.to_coordinates(1),
            Err(AirfoilError::TooFewPoints { requested: 1, .. })
        ));
    }

    #[test]
    fn uiuc_selig_and_lednicer_parse() {
        let selig = "Test Selig\n1.0 0.0\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 0.0\n";
        let a = Airfoil::from_uiuc_dat(selig).unwrap();
        assert_eq!(a.name, "Test Selig");
        assert_eq!(a.points.len(), 6);

        let lednicer = "Test Lednicer\n3. 3.\n0.0 0.0\n0.5 0.05\n1.0 0.0\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n";
        let b = Airfoil::from_uiuc_dat(lednicer).unwrap();
        assert_eq!(b.points.len(), 5);
        assert!((b.points[0][0] - 1.0).abs() < 1e-9);
    }

    #[test]
    fn uiuc_lednicer_distinct_lower_leading_edge_point_is_kept() {
        // The Lednicer join skipped the lower surface's first point
        // unconditionally, assuming it repeats the upper surface's
        // leading-edge point. A blunt leading edge states two distinct
        // points there (upper [0, 0.01], lower [0, -0.01]); the lower
        // one was silently dropped, so the parsed section was not the
        // file's geometry — while the same section in Selig order
        // keeps both. Only an exact repeat of the upper leading-edge
        // point may be skipped at the join.
        let lednicer = "Test Lednicer\n3. 3.\n0.0 0.01\n0.5 0.05\n1.0 0.0\n\
                         0.0 -0.01\n0.5 -0.05\n1.0 0.0\n";
        let parsed = Airfoil::from_uiuc_dat(lednicer).unwrap();
        assert_eq!(
            parsed.points,
            vec![
                [1.0, 0.0],
                [0.5, 0.05],
                [0.0, 0.01],
                [0.0, -0.01],
                [0.5, -0.05],
                [1.0, 0.0],
            ],
            "a distinct lower leading-edge point is geometry, not a repeat"
        );

        // Selig parity: the same section in Selig order parses to the
        // identical loop.
        let selig = "Test Selig\n1.0 0.0\n0.5 0.05\n0.0 0.01\n0.0 -0.01\n\
                     0.5 -0.05\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(selig).unwrap().points, parsed.points);

        // Control: a lower surface that does repeat the upper
        // leading-edge point still joins without a consecutive
        // duplicate.
        let joined = "Test Lednicer\n3. 3.\n0.0 0.0\n0.5 0.05\n1.0 0.0\n\
                      0.0 0.0\n0.5 -0.05\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(joined).unwrap().points.len(), 5);
    }

    #[test]
    fn uiuc_dat_malformed_or_nonfinite_lines_are_refused() {
        // A coordinate line that does not parse used to be dropped
        // silently, and NaN/inf coordinates were accepted into the point
        // list; either way the solved geometry was not the file's geometry.
        let body = "Test Selig\n1.0 0.0\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 0.0\n";
        for poison in [
            "0.5 NaN",
            "inf 0.0",
            "0.5 1e999",
            "0.5 abc",
            "0.5",
            "garbage line here",
        ] {
            let content = format!("{body}{poison}\n");
            let err = Airfoil::from_uiuc_dat(&content)
                .expect_err("a malformed coordinate line is refused, not dropped");
            assert!(
                matches!(err, AirfoilError::InvalidDatFormat(_)),
                "{poison}: {err}"
            );
            assert!(
                err.to_string().contains("line 8"),
                "must name the line: {err}"
            );
        }

        // Regression: the Selig/Lednicer fixtures, a blank-line variant, and
        // a trailing-token line all parse to the identical points.
        let plain = Airfoil::from_uiuc_dat(body).unwrap();
        let blanked = Airfoil::from_uiuc_dat(
            "\nTest Selig\n\n1.0 0.0\n0.5 0.05\n\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 0.0\n\n",
        )
        .unwrap();
        assert_eq!(blanked.name, plain.name);
        assert_eq!(blanked.points, plain.points);
        let trailing = Airfoil::from_uiuc_dat(&format!("{body}1.0 -0.01 trailing\n")).unwrap();
        assert_eq!(trailing.points.len(), plain.points.len() + 1);
        assert_eq!(&trailing.points[..plain.points.len()], &plain.points[..]);
    }

    #[test]
    fn uiuc_lednicer_malformed_point_counts_are_refused() {
        // The Lednicer header used to be rounded and truncated to fit:
        // fractional counts were silently rounded, extra body points were
        // dropped, huge counts overflowed, and a one-sided header fell
        // through to Selig so the header became geometry.
        let body6 = "0.0 0.0\n0.5 0.05\n1.0 0.0\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n";
        for (header, body) in [
            ("3.4 3.4", body6),
            ("2.4 2.4", body6),
            ("30. -5.", body6),
            ("3. 2.", "0.0 0.0\n0.5 0.05\n1.0 0.0\n0.0 0.0\n0.5 -0.05\n"),
            ("9e18 9e18", body6),
        ] {
            let content = format!("Test Lednicer\n{header}\n{body}");
            let err = Airfoil::from_uiuc_dat(&content)
                .expect_err("a malformed Lednicer count is refused, not rounded or dropped");
            assert!(
                matches!(err, AirfoilError::InvalidDatFormat(_)),
                "{header}: {err}"
            );
        }

        // Extra body points past the declared counts are refused, not dropped.
        let extra = format!("Test Lednicer\n3. 3.\n{body6}0.8 -0.02\n");
        let err = Airfoil::from_uiuc_dat(&extra)
            .expect_err("extra Lednicer body points are refused, not dropped");
        assert!(matches!(err, AirfoilError::InvalidDatFormat(_)), "{err}");
        assert!(err.to_string().contains('6'), "must name declared: {err}");
        assert!(err.to_string().contains('7'), "must name actual: {err}");

        // Regression: an exact header parses, a short body and a non-finite
        // header refuse, and Selig input is unchanged.
        let exact = Airfoil::from_uiuc_dat(&format!("Test Lednicer\n3. 3.\n{body6}")).unwrap();
        assert_eq!(exact.points.len(), 5);
        assert!(Airfoil::from_uiuc_dat(&format!("Test Lednicer\n4. 3.\n{body6}")).is_err());
        assert!(Airfoil::from_uiuc_dat(&format!("Test Lednicer\nNaN 3.\n{body6}")).is_err());
        let selig = "Test Selig\n1.0 0.0\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(selig).unwrap().points.len(), 6);
    }

    #[test]
    fn uiuc_dat_out_of_range_coordinates_are_refused() {
        // Coordinates are normalized by chord, so a point far outside
        // x/c in [0, 1] (or |z/c| above 1) is a wrong-unit or corrupt
        // file, not a section; it used to parse and solve as-is.
        let body = "Test Selig\n1.0 0.0\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 0.0\n";
        for poison in ["1.5 -0.01", "-0.5 -0.01", "0.9 5.0", "0.9 -5.0"] {
            let content = format!("{body}{poison}\n");
            let err = Airfoil::from_uiuc_dat(&content)
                .expect_err("an out-of-range coordinate is refused, not solved");
            assert!(
                matches!(err, AirfoilError::InvalidDatFormat(_)),
                "{poison}: {err}"
            );
            assert!(
                err.to_string().contains("normalized"),
                "must name the range: {err}"
            );
        }

        // The Lednicer body is held to the same range.
        let lednicer =
            "Test Lednicer\n3. 3.\n0.0 0.0\n0.5 0.05\n1.5 0.0\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n";
        assert!(Airfoil::from_uiuc_dat(lednicer).is_err());

        // Controls: the valid body parses, and the small leading-edge dip
        // below x = 0 that surface-offset generators emit stays accepted.
        assert_eq!(Airfoil::from_uiuc_dat(body).unwrap().points.len(), 6);
        let dipped =
            "Test Selig\n1.0 0.0\n0.5 0.05\n-0.0001 0.001\n0.5 -0.05\n0.8 -0.02\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(dipped).unwrap().points.len(), 6);
    }

    #[test]
    fn uiuc_dat_consecutive_duplicate_points_are_refused() {
        // A point repeated immediately after itself is a zero-length
        // segment in the section loop; it used to parse and reach the
        // panel solver as a degenerate panel.
        let selig_dup = "Test Selig\n1.0 0.0\n0.5 0.05\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n";
        let err = Airfoil::from_uiuc_dat(selig_dup)
            .expect_err("a consecutive duplicate point is refused");
        assert!(matches!(err, AirfoilError::InvalidDatFormat(_)), "{err}");
        assert!(
            err.to_string().contains("consecutive"),
            "must name the duplication: {err}"
        );

        // The Lednicer body is held to the same rule, including a
        // duplicate that only becomes consecutive once the surfaces are
        // joined at the leading edge.
        for lednicer in [
            "Test Lednicer\n3. 3.\n0.0 0.0\n0.5 0.05\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n",
            "Test Lednicer\n3. 4.\n0.0 0.0\n0.5 0.05\n1.0 0.0\n0.0 0.0\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n",
        ] {
            assert!(
                Airfoil::from_uiuc_dat(lednicer).is_err(),
                "a Lednicer consecutive duplicate is refused: {lednicer}"
            );
        }

        // Controls: the closed trailing edge repeats the first point as
        // the last (not consecutive in the loop order) and stays valid,
        // and near-but-distinct points from dense leading-edge clustering
        // are not duplicates.
        let closed_te = "Test Selig\n1.0 0.0\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(closed_te).unwrap().points.len(), 6);
        let clustered =
            "Test Selig\n1.0 0.0\n0.001 0.01\n0.0 0.0\n0.001 -0.01\n0.5 -0.05\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(clustered).unwrap().points.len(), 6);
        let lednicer =
            "Test Lednicer\n3. 3.\n0.0 0.0\n0.5 0.05\n1.0 0.0\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(lednicer).unwrap().points.len(), 5);
    }

    #[test]
    fn uiuc_dat_out_of_order_points_are_refused() {
        // A section loop runs upper TE -> LE -> lower TE (Selig), and a
        // Lednicer file's two LE -> TE surfaces join into the same loop,
        // so x falls to the leading edge and rises after it. A scrambled
        // surface, or a single surface with no return side, used to parse
        // and reach the panel solver as crossing panels.
        for content in [
            // Upper surface reverses direction mid-chord.
            "Test Selig\n1.0 0.0\n0.5 0.05\n0.8 0.04\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n",
            // Lower surface reverses direction mid-chord.
            "Test Selig\n1.0 0.0\n0.5 0.05\n0.0 0.0\n0.8 -0.02\n0.5 -0.05\n1.0 0.0\n",
            // One surface only, TE -> LE, with no lower side.
            "Test Selig\n1.0 0.0\n0.8 0.03\n0.6 0.05\n0.4 0.05\n0.2 0.03\n0.0 0.0\n",
            // One surface only, LE -> TE, with no upper side before it.
            "Test Selig\n0.0 0.0\n0.2 -0.03\n0.4 -0.05\n0.6 -0.05\n0.8 -0.03\n1.0 0.0\n",
            // Lednicer upper surface out of order (scrambled before the
            // surfaces are joined).
            "Test Lednicer\n4. 3.\n0.0 0.0\n0.8 0.02\n0.5 0.05\n1.0 0.0\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n",
        ] {
            let err = Airfoil::from_uiuc_dat(content)
                .expect_err("out-of-order .dat points are refused, not solved");
            assert!(
                matches!(err, AirfoilError::InvalidDatFormat(_)),
                "{content}: {err}"
            );
            assert!(
                err.to_string().contains("order"),
                "must name the ordering: {err}"
            );
        }

        // Controls: a proper Selig loop, a Lednicer file, equal-x points
        // (a blunt trailing edge), and a sub-0.1%-chord x jitter from
        // coordinate rounding all stay accepted.
        let selig = "Test Selig\n1.0 0.01\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 -0.01\n";
        assert_eq!(Airfoil::from_uiuc_dat(selig).unwrap().points.len(), 6);
        let lednicer =
            "Test Lednicer\n3. 3.\n0.0 0.0\n0.5 0.05\n1.0 0.0\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(lednicer).unwrap().points.len(), 5);
        let jittered =
            "Test Selig\n1.0 0.0\n0.5 0.05\n0.5005 0.0501\n0.0 0.0\n0.5 -0.05\n0.4995 -0.0501\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(jittered).unwrap().points.len(), 7);
    }

    #[test]
    fn uiuc_dat_trailing_edge_short_of_full_chord_is_refused() {
        // Everything downstream assumes the first and last points are the
        // trailing edge at x/c = 1: the panel solver puts the Kutta
        // condition and wake there and takes moments about quarter-chord,
        // the CST fit reads the first/last z as the TE gap, and CAD lofts
        // scale by the declared chord. A truncated file used to parse and
        // solve as a shorter-chord section it is not.
        for content in [
            // Selig, both surfaces truncated at x/c = 0.5.
            "Test Selig\n0.5 0.01\n0.25 0.05\n0.0 0.0\n0.25 -0.05\n0.4 -0.02\n0.5 -0.01\n",
            // Selig, asymmetric: upper reaches 1.0, lower ends at 0.5.
            "Test Selig\n1.0 0.01\n0.5 0.05\n0.0 0.0\n0.25 -0.05\n0.4 -0.02\n0.5 -0.01\n",
            // Lednicer, both surfaces ending at x/c = 0.5.
            "Test Lednicer\n3. 3.\n0.0 0.0\n0.25 0.05\n0.5 0.01\n0.0 0.0\n0.25 -0.05\n0.5 -0.01\n",
        ] {
            let err = Airfoil::from_uiuc_dat(content)
                .expect_err("a trailing edge short of x/c = 1 is refused, not solved");
            assert!(
                matches!(err, AirfoilError::InvalidDatFormat(_)),
                "{content}: {err}"
            );
            assert!(
                err.to_string().contains("trailing edge"),
                "must name the trailing edge: {err}"
            );
        }

        // Controls: a closed TE, a blunt (open) TE at x/c = 1 with a z
        // gap, a TE within the 1%-of-chord tolerance at 0.995, and an
        // exact Lednicer file all stay accepted. There is no z-gap limit:
        // blunt trailing edges are legal sections.
        let closed_te = "Test Selig\n1.0 0.0\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(closed_te).unwrap().points.len(), 6);
        let blunt_te = "Test Selig\n1.0 0.01\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 -0.01\n";
        assert_eq!(Airfoil::from_uiuc_dat(blunt_te).unwrap().points.len(), 6);
        let near_te =
            "Test Selig\n0.995 0.01\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n0.995 -0.01\n";
        assert_eq!(Airfoil::from_uiuc_dat(near_te).unwrap().points.len(), 6);
        let lednicer =
            "Test Lednicer\n3. 3.\n0.0 0.0\n0.5 0.05\n1.0 0.0\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(lednicer).unwrap().points.len(), 5);
    }

    #[test]
    fn uiuc_dat_truncated_leading_edge_is_refused() {
        // Mirror of the trailing-edge rule: everything downstream assumes
        // the foremost point is the leading edge at x/c = 0, so a file
        // truncated short of the nose used to parse and solve as a
        // section whose chord starts mid-airfoil.
        for content in [
            // Selig, both surfaces truncated at x/c = 0.2.
            "Test Selig\n1.0 0.01\n0.5 0.05\n0.2 0.03\n0.5 -0.05\n0.8 -0.02\n1.0 -0.01\n",
            // Lednicer, both surfaces starting at x/c = 0.2.
            "Test Lednicer\n3. 3.\n0.2 0.03\n0.5 0.05\n1.0 0.0\n0.2 -0.03\n0.5 -0.05\n1.0 0.0\n",
            // Lednicer, upper surface alone starting at x/c = 0.2: the
            // lower surface's distinct leading-edge point is kept at
            // the join, so the joined loop's foremost point still
            // reaches the nose — only the per-surface check sees the
            // truncated upper surface.
            "Test Lednicer\n3. 3.\n0.2 0.03\n0.5 0.05\n1.0 0.0\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n",
            // Lednicer, lower surface alone starting at x/c = 0.2,
            // mirror of the above.
            "Test Lednicer\n3. 3.\n0.0 0.0\n0.5 0.05\n1.0 0.0\n0.2 -0.03\n0.5 -0.05\n1.0 0.0\n",
        ] {
            let err = Airfoil::from_uiuc_dat(content)
                .expect_err("a leading edge short of x/c = 0 is refused, not solved");
            assert!(
                matches!(err, AirfoilError::InvalidDatFormat(_)),
                "{content}: {err}"
            );
            assert!(
                err.to_string().contains("leading edge"),
                "must name the leading edge: {err}"
            );
        }

        // Controls: a leading edge at x/c = 0, one within the
        // 1%-of-chord tolerance at 0.005, a blunt vertical leading-edge
        // face at x = 0 spanning z = +/-0.01, and an exact Lednicer
        // file all stay accepted.
        let at_zero = "Test Selig\n1.0 0.0\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(at_zero).unwrap().points.len(), 6);
        let near_zero =
            "Test Selig\n1.0 0.01\n0.5 0.05\n0.005 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 -0.01\n";
        assert_eq!(Airfoil::from_uiuc_dat(near_zero).unwrap().points.len(), 6);
        let blunt_le =
            "Test Selig\n1.0 0.01\n0.5 0.05\n0.0 0.01\n0.0 -0.01\n0.5 -0.05\n1.0 -0.01\n";
        assert_eq!(Airfoil::from_uiuc_dat(blunt_le).unwrap().points.len(), 6);
        let lednicer =
            "Test Lednicer\n3. 3.\n0.0 0.0\n0.5 0.05\n1.0 0.0\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(lednicer).unwrap().points.len(), 5);
    }

    #[test]
    fn uiuc_dat_crossed_surfaces_are_refused() {
        // The upper surface must stay at or above the lower: a file whose
        // surfaces cross (negative thickness, e.g. the two surfaces
        // swapped) used to parse and reach the panel solver as a
        // self-intersecting section.
        for content in [
            // Selig, surfaces swapped: the "upper" surface runs below
            // the "lower" one over the whole chord.
            "Test Selig\n1.0 0.0\n0.5 -0.05\n0.0 0.0\n0.5 0.05\n0.8 0.02\n1.0 0.0\n",
            // Selig, crossing only aft: the lower surface rises through
            // the upper one toward the trailing edge.
            "Test Selig\n1.0 0.01\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 0.04\n1.0 0.02\n",
            // Selig, blunt trailing edge inverted: upper TE below
            // lower TE while mid-chord thickness is positive.
            "Test Selig\n1.0 -0.01\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 0.01\n",
            // Lednicer, surfaces swapped before the join.
            "Test Lednicer\n3. 3.\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n0.0 0.0\n0.5 0.05\n1.0 0.0\n",
        ] {
            let err = Airfoil::from_uiuc_dat(content)
                .expect_err("crossed .dat surfaces are refused, not solved");
            assert!(
                matches!(err, AirfoilError::InvalidDatFormat(_)),
                "{content}: {err}"
            );
            assert!(
                err.to_string().contains("below"),
                "must name the crossing: {err}"
            );
        }

        // Controls: a closed TE (zero thickness at both ends), a blunt
        // TE, a blunt vertical leading-edge face, a zero-thickness
        // plate (surfaces coincident, never crossed), a drooped section
        // whose upper surface sits below z = 0 but above the lower, a
        // rounding-level 0.05%-of-chord dip at the TE, and an exact
        // Lednicer file all stay accepted.
        let closed_te = "Test Selig\n1.0 0.0\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(closed_te).unwrap().points.len(), 6);
        let blunt_te = "Test Selig\n1.0 0.01\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 -0.01\n";
        assert_eq!(Airfoil::from_uiuc_dat(blunt_te).unwrap().points.len(), 6);
        let blunt_le =
            "Test Selig\n1.0 0.01\n0.5 0.05\n0.0 0.01\n0.0 -0.01\n0.5 -0.05\n1.0 -0.01\n";
        assert_eq!(Airfoil::from_uiuc_dat(blunt_le).unwrap().points.len(), 6);
        let plate = "Test Selig\n1.0 0.0\n0.5 0.0\n0.0 0.0\n0.5 0.0\n0.8 0.0\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(plate).unwrap().points.len(), 6);
        let drooped =
            "Test Selig\n1.0 -0.02\n0.5 0.01\n0.0 -0.01\n0.5 -0.04\n0.8 -0.03\n1.0 -0.03\n";
        assert_eq!(Airfoil::from_uiuc_dat(drooped).unwrap().points.len(), 6);
        let rounding = "Test Selig\n1.0 0.0\n0.5 0.05\n0.0 0.0\n0.5 -0.05\n0.8 -0.02\n1.0 0.0005\n";
        assert_eq!(Airfoil::from_uiuc_dat(rounding).unwrap().points.len(), 6);
        let lednicer =
            "Test Lednicer\n3. 3.\n0.0 0.0\n0.5 0.05\n1.0 0.0\n0.0 0.0\n0.5 -0.05\n1.0 0.0\n";
        assert_eq!(Airfoil::from_uiuc_dat(lednicer).unwrap().points.len(), 5);
    }

    #[test]
    fn uiuc_dat_off_chord_line_datum_is_refused() {
        // x normalization alone does not pin the chord line to z = 0:
        // a section shifted or rotated in z used to parse and solve
        // as if its chord line were the datum, moving the panel
        // solver's incidence and quarter-chord moment reference.
        for shifted in [
            // Selig, whole section shifted +0.1 chord in z.
            "Test Selig\n1.0 0.1\n0.5 0.15\n0.0 0.1\n0.5 0.05\n0.8 0.08\n1.0 0.1\n",
            // Selig, rotated about the leading edge: TE datum +0.05.
            "Test Selig\n1.0 0.05\n0.5 0.075\n0.0 0.0\n0.5 -0.025\n0.8 0.03\n1.0 0.05\n",
            // Lednicer, whole section shifted -0.1 chord in z.
            "Test Lednicer\n3. 3.\n0.0 -0.1\n0.5 -0.05\n1.0 -0.1\n0.0 -0.1\n0.5 -0.15\n1.0 -0.1\n",
        ] {
            let err = Airfoil::from_uiuc_dat(shifted)
                .expect_err("an off-datum chord line is refused, not solved as z = 0");
            assert!(err.to_string().contains("chord line"), "{err}");
        }
        // Controls: camber mid-chord is not datum, a blunt LE/TE face
        // is judged by its midpoint, the drooped section the crossing
        // check accepts stays legal, and a sub-tolerance shift parses.
        for legal in [
            // Cambered: mid-chord z well above 0, LE/TE on datum.
            "Test Selig\n1.0 0.0\n0.5 0.09\n0.0 0.0\n0.5 0.01\n0.8 0.005\n1.0 0.0\n",
            // Blunt LE face spanning z = +/-0.03, blunt TE +/-0.03.
            "Test Selig\n1.0 0.03\n0.5 0.05\n0.0 0.03\n0.0 -0.03\n0.5 -0.05\n1.0 -0.03\n",
            // Drooped section (LE z = -0.01, TE midpoint -0.025).
            "Test Selig\n1.0 -0.02\n0.5 0.01\n0.0 -0.01\n0.5 -0.04\n0.8 -0.03\n1.0 -0.03\n",
            // Shifted +0.01, inside the 2%-of-chord tolerance.
            "Test Selig\n1.0 0.01\n0.5 0.06\n0.0 0.01\n0.5 -0.04\n0.8 -0.01\n1.0 0.01\n",
        ] {
            assert!(
                Airfoil::from_uiuc_dat(legal).is_ok(),
                "legal section refused: {legal}"
            );
        }
    }
}
