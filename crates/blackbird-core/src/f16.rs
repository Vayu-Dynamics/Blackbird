// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Single shared IEEE-754 binary16 (FP16) conversion helpers with exact
//! round-to-nearest-even semantics.
//!
//! Consolidates the former triple-duplicated implementations across
//! `blackbird-gpu::lbm`, `blackbird-gpu::block_linalg`, and
//! `blackbird-solvers::krylov` (where an earlier bitwise-OR bug silently halved
//! odd-exponent values on mantissa carry overflow).

/// Converts IEEE-754 `f32` to binary16 bits using round-to-nearest-even.
#[inline]
pub fn f32_to_f16_bits(x: f32) -> u16 {
    let bits = x.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let exp = ((bits >> 23) & 0xff) as i32;
    let frac = bits & 0x007f_ffff;
    if exp == 0xff {
        return sign | 0x7c00 | if frac != 0 { 0x0200 } else { 0 };
    }
    let e = exp - 127 + 15;
    if e >= 31 {
        return sign | 0x7c00;
    }
    if e <= 0 {
        if e < -10 {
            return sign;
        }
        let m = frac | 0x0080_0000;
        let shift = 14 - e;
        let mut half = m >> shift;
        let rem = m & ((1u32 << shift) - 1);
        let halfway = 1u32 << (shift - 1);
        if rem > halfway || (rem == halfway && (half & 1) == 1) {
            half += 1;
        }
        return sign | (half as u16);
    }
    let mut half = ((e as u32) << 10) | (frac >> 13);
    let rem = frac & 0x1fff;
    // Incrementing the combined (exp << 10 | mant) word naturally carries
    // from mantissa overflow into the exponent (and from e=30 into +Inf=0x7c00).
    if rem > 0x1000 || (rem == 0x1000 && (half & 1) == 1) {
        half += 1;
    }
    sign | (half as u16)
}

/// Converts IEEE-754 binary16 bits to `f32` (exact for every finite value).
#[inline]
pub fn f16_bits_to_f32(h: u16) -> f32 {
    let sign = ((h >> 15) & 1) as u32;
    let exp = ((h >> 10) & 0x1f) as i32;
    let frac = (h & 0x03ff) as u32;
    let bits: u32 = if exp == 0 {
        if frac == 0 {
            sign << 31
        } else {
            // Subnormal: (-1)^s * (frac / 2^10) * 2^-14.
            let v = (frac as f32) / 1024.0 * f32::powi(2.0, -14);
            return if sign != 0 { -v } else { v };
        }
    } else if exp == 31 {
        (sign << 31) | 0x7f80_0000 | (frac << 13)
    } else {
        let e = (exp - 15 + 127) as u32;
        (sign << 31) | (e << 23) | (frac << 13)
    };
    f32::from_bits(bits)
}

/// Packs pairs of `f32` values into IEEE-754 binary16 `u32` words
/// (`low 16 bits = vals[2i]`, `high 16 bits = vals[2i+1]`), matching WGSL
/// `unpack2x16float`. Returns `None` if `vals.len()` is odd.
pub fn pack_f32_to_f16_u32(vals: &[f32]) -> Option<Vec<u32>> {
    if !vals.len().is_multiple_of(2) {
        return None;
    }
    let mut out = Vec::with_capacity(vals.len() / 2);
    for pair in vals.as_chunks::<2>().0 {
        let lo = f32_to_f16_bits(pair[0]) as u32;
        let hi = f32_to_f16_bits(pair[1]) as u32;
        out.push(lo | (hi << 16));
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn odd_exponent_mantissa_carry_does_not_corrupt() {
        // Regression for former krylov.rs bitwise-OR bug:
        // new_exp=1, mant=0x007FF000 must carry to 0x0800 (NOT 0x0400, a 50% error).
        let x = f32::from_bits(((127 - 15 + 1) << 23) | 0x007f_f000);
        assert_eq!(f32_to_f16_bits(x), 0x0800);
        assert_eq!(f32_to_f16_bits(-x), 0x8800);
        // Overflow carry from max normal (e=30, max mant) -> +Inf.
        let near_max = f32::from_bits(((127 - 15 + 30) << 23) | 0x007f_f000);
        assert_eq!(f32_to_f16_bits(near_max), 0x7c00);
        assert_eq!(f32_to_f16_bits(-near_max), 0xfc00);
    }

    #[test]
    fn ties_round_to_nearest_even() {
        let tie_to_even_down = 1.0_f32 + 2.0_f32.powi(-11);
        assert_eq!(f32_to_f16_bits(tie_to_even_down), 0x3c00);
        let tie_to_even_up = 1.0_f32 + 3.0_f32 * 2.0_f32.powi(-11);
        assert_eq!(f32_to_f16_bits(tie_to_even_up), 0x3c02);
        // Signed zero, infinity, NaN.
        assert_eq!(f32_to_f16_bits(0.0), 0x0000);
        assert_eq!(f32_to_f16_bits(-0.0), 0x8000);
        assert_eq!(f32_to_f16_bits(f32::INFINITY), 0x7c00);
        assert_eq!(f32_to_f16_bits(f32::NEG_INFINITY), 0xfc00);
        assert!(f16_bits_to_f32(f32_to_f16_bits(f32::NAN)).is_nan());
    }

    #[test]
    fn all_65536_f16_patterns_round_trip_identically() {
        for h in 0..=u16::MAX {
            let f = f16_bits_to_f32(h);
            let back = f32_to_f16_bits(f);
            if f.is_nan() {
                assert!(f16_bits_to_f32(back).is_nan(), "NaN lost for {h:#06x}");
            } else {
                assert_eq!(back, h, "round-trip mismatch for {h:#06x} -> {f}");
            }
        }
    }

    #[test]
    fn pack_pairs_matches_wgsl_layout_and_rejects_odd_len() {
        assert_eq!(pack_f32_to_f16_u32(&[1.0, 2.0, 3.0]), None);
        let packed = pack_f32_to_f16_u32(&[1.0, -2.0]).expect("even");
        assert_eq!(packed.len(), 1);
        assert_eq!(packed[0] & 0xffff, f32_to_f16_bits(1.0) as u32);
        assert_eq!(packed[0] >> 16, f32_to_f16_bits(-2.0) as u32);
    }
}
