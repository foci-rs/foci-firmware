pub(crate) const OUTER_FLOOR_REFERENCE_BANDWIDTH_HZ: u32 = 1000;

// A calibration against tuned belt axes, not a physical bandwidth: the plant gain comes from the
// first milliseconds of a torque pulse, which see mostly the rotor. A ratio of 17 reproduced the
// original hand tune; tuned axes sit about 1.5 times higher.
const REFERENCE_TO_VELOCITY_BANDWIDTH_RATIO: f32 = 17.0 / 1.5;
const VELOCITY_I_TO_P_NUMERATOR: u32 = 1;
// Tied to the 1.5 above: `velocity_i` is calibrated at half of the hand-tune `velocity_p`, so
// the denominator is twice that factor.
const VELOCITY_I_TO_P_DENOMINATOR: u32 = 3;

// Homing runs without velocity feedforward, so its lag scales inversely with `position_p`.
const REFERENCE_TO_POSITION_BANDWIDTH_RATIO: f32 = 9.0;

pub(crate) fn compute_velocity_p(
    accel_per_count: f32,
    reference_bw_hz: u32,
) -> Result<foci_tmc4671::pid::PidPGain, crate::commissioning::run_types::CommissionError> {
    let omega_target_rad_s =
        2.0 * core::f32::consts::PI * crate::lossy_float!(reference_bw_hz, f32)
            / REFERENCE_TO_VELOCITY_BANDWIDTH_RATIO;
    let velocity_p_raw = libm::ceilf(
        256.0 * omega_target_rad_s * 2.0 * core::f32::consts::PI / (60.0 * accel_per_count),
    );
    if velocity_p_raw <= 0.0 {
        return Err(
            crate::commissioning::run_types::CommissionError::GainFloorVelocityGainUnrepresentable,
        );
    }
    let raw = velocity_p_raw as u32;
    let gain =
        foci_tmc4671::pid::PidPGain::new(raw.min(u32::from(u16::MAX)) as u16).map_err(|_| {
            crate::commissioning::run_types::CommissionError::GainFloorVelocityGainUnrepresentable
        })?;
    if gain == foci_tmc4671::pid::PidPGain::ZERO
        || raw > u32::from(foci_tmc4671::pid::PidPGain::MAX.raw())
    {
        return Err(
            crate::commissioning::run_types::CommissionError::GainFloorVelocityGainUnrepresentable,
        );
    }
    Ok(gain)
}

/// Plant gain in milli rad/s^2 per commanded current count, rounded and saturating.
///
/// Non-finite and non-positive inputs return 0, which the host reads as "not measured".
pub(crate) fn plant_gain_milli(accel_per_count: f32) -> u32 {
    if !accel_per_count.is_finite() || accel_per_count <= 0.0 {
        return 0;
    }
    libm::roundf(accel_per_count * 1000.0) as u32
}

pub(crate) fn compute_velocity_i(
    velocity_p: foci_tmc4671::pid::PidPGain,
) -> Result<foci_tmc4671::pid::PidIGain, crate::commissioning::run_types::CommissionError> {
    let raw = (u32::from(velocity_p.raw()) * VELOCITY_I_TO_P_NUMERATOR)
        .div_ceil(VELOCITY_I_TO_P_DENOMINATOR);
    foci_tmc4671::pid::PidIGain::new(raw.min(u32::from(u16::MAX)) as u16).map_err(|_| {
        crate::commissioning::run_types::CommissionError::GainFloorVelocityGainUnrepresentable
    })
}

pub(crate) fn compute_position_p(
    reference_bw_hz: u32,
) -> Result<foci_tmc4671::pid::PidPGain, crate::commissioning::run_types::CommissionError> {
    let bw_position_target_rad_s =
        2.0 * core::f32::consts::PI * crate::lossy_float!(reference_bw_hz, f32)
            / REFERENCE_TO_POSITION_BANDWIDTH_RATIO;
    let position_p_raw = libm::ceilf(bw_position_target_rad_s * 60.0 * 256.0 / 65536.0);
    if position_p_raw <= 0.0 {
        return Err(
            crate::commissioning::run_types::CommissionError::GainFloorPositionGainUnrepresentable,
        );
    }
    let raw = position_p_raw as u32;
    let gain =
        foci_tmc4671::pid::PidPGain::new(raw.min(u32::from(u16::MAX)) as u16).map_err(|_| {
            crate::commissioning::run_types::CommissionError::GainFloorPositionGainUnrepresentable
        })?;
    if gain == foci_tmc4671::pid::PidPGain::ZERO
        || raw > u32::from(foci_tmc4671::pid::PidPGain::MAX.raw())
    {
        return Err(
            crate::commissioning::run_types::CommissionError::GainFloorPositionGainUnrepresentable,
        );
    }
    Ok(gain)
}

pub(crate) fn accel_raw_per_count_to_accel_per_count(
    accel_raw_per_us2_per_count: f64,
    position_units_per_rev: f64,
) -> Option<f32> {
    const US_TO_S_SQUARED: f64 = 1_000_000.0 * 1_000_000.0;
    if position_units_per_rev <= 0.0 {
        return None;
    }
    let accel_per_count = accel_raw_per_us2_per_count
        * US_TO_S_SQUARED
        * (2.0 * core::f64::consts::PI / position_units_per_rev);
    if !accel_per_count.is_finite() {
        return None;
    }
    Some(accel_per_count as f32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn velocity_p_is_one_and_a_half_times_the_original_calibration() {
        let x =
            compute_velocity_p(19.5, OUTER_FLOOR_REFERENCE_BANDWIDTH_HZ).expect("representable");
        let y =
            compute_velocity_p(19.2, OUTER_FLOOR_REFERENCE_BANDWIDTH_HZ).expect("representable");
        assert_eq!(x.raw(), 763);
        assert_eq!(y.raw(), 775);
    }

    #[test]
    fn velocity_i_is_a_third_of_velocity_p_rounded_up() {
        let i = |p: u16| {
            compute_velocity_i(foci_tmc4671::pid::PidPGain::new(p).expect("valid"))
                .expect("representable")
                .raw()
        };
        assert_eq!(i(441), 147);
        assert_eq!(i(763), 255);
        assert_eq!(i(1), 1);
    }

    #[test]
    fn velocity_p_round_up_never_down() {
        let velocity_p = compute_velocity_p(28.9, 600).expect("representable");
        assert_eq!(velocity_p.raw(), 309);
    }

    #[test]
    fn a_low_plant_gain_still_gives_a_representable_velocity_p() {
        let velocity_p =
            compute_velocity_p(0.5, OUTER_FLOOR_REFERENCE_BANDWIDTH_HZ).expect("representable");
        assert_eq!(velocity_p.raw(), 29_725);
    }

    #[test]
    fn position_p_reproduces_the_hand_tune_at_the_live_rig_bandwidth() {
        assert_eq!(compute_position_p(600).expect("representable").raw(), 99);
    }

    #[test]
    fn velocity_p_max_overflow_rejected() {
        let result = compute_velocity_p(1e-6, 600);
        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::GainFloorVelocityGainUnrepresentable)
        );
    }

    #[test]
    fn position_p_max_overflow_rejected() {
        let result = compute_position_p(1_000_000_000);
        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::GainFloorPositionGainUnrepresentable)
        );
    }

    #[test]
    fn accel_raw_q32_conversion_is_dimensionally_correct() {
        let result = accel_raw_per_count_to_accel_per_count(0.0001 / 2000.0, 4000.0)
            .expect("valid conversion");
        assert!(
            (result - 78.54).abs() < 0.01,
            "expected ~78.54, got {result}"
        );
    }

    #[test]
    fn accel_raw_conversion_rejects_zero_ppr_or_non_finite_gain() {
        assert_eq!(accel_raw_per_count_to_accel_per_count(1e-6, 0.0), None);
        assert_eq!(
            accel_raw_per_count_to_accel_per_count(f64::NAN, 4000.0),
            None
        );
    }

    #[test]
    fn plant_gain_milli_rounds_and_saturates() {
        assert_eq!(plant_gain_milli(16.7004), 16_700);
        assert_eq!(plant_gain_milli(0.0004), 0);
        assert_eq!(plant_gain_milli(f32::NAN), 0);
        assert_eq!(plant_gain_milli(-1.0), 0);
        assert_eq!(plant_gain_milli(5e9), u32::MAX);
    }
}
