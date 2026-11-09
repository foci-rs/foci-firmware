//! Integer-to-float conversion that states the loss of precision is intended.

/// Convert an integer expression to `f32` or `f64`, rounding to nearest.
///
/// Expands to the plain `as` cast with one `expect` on the expansion, so rounding is unchanged and
/// `clippy::cast_precision_loss` stays enforced for every written-out cast. A macro rather than a
/// function, because a helper function changed inlining decisions in the commissioning analysis
/// and grew the images.
///
/// ```
/// assert_eq!(foci_firmware::lossy_float!(16_777_217_i32, f32), 16_777_216.0_f32);
/// ```
#[macro_export]
macro_rules! lossy_float {
    ($value:expr, $float:ty) => {{
        #[expect(
            clippy::cast_precision_loss,
            reason = "rounding to nearest is the intent"
        )]
        let converted = $value as $float;
        converted
    }};
}

#[cfg(test)]
mod tests {
    #[test]
    fn i32_rounds_to_nearest_above_the_f32_mantissa() {
        assert_eq!(
            crate::lossy_float!(16_777_217_i32, f32).to_bits(),
            16_777_216.0_f32.to_bits()
        );
        assert_eq!(
            crate::lossy_float!(i32::MIN, f32).to_bits(),
            (-2_147_483_648.0_f32).to_bits()
        );
    }

    #[test]
    fn u32_max_rounds_up_to_two_pow_32() {
        assert_eq!(
            crate::lossy_float!(u32::MAX, f32).to_bits(),
            4_294_967_296.0_f32.to_bits()
        );
    }

    #[test]
    fn i64_rounds_to_nearest_above_the_f64_mantissa() {
        assert_eq!(
            crate::lossy_float!(9_007_199_254_740_993_i64, f64).to_bits(),
            9_007_199_254_740_992.0_f64.to_bits()
        );
        assert_eq!(
            crate::lossy_float!(u64::MAX, f64).to_bits(),
            18_446_744_073_709_551_616.0_f64.to_bits()
        );
    }
}
