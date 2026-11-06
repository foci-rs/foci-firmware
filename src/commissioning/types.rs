//! Public data types for commissioning.

use crate::commissioning::run_types::{CommissionError, CommissionPhase, CommissionStatus};

/// Compatibility re-export for existing `commissioning::types` backend users.
pub use crate::commissioning::backend::CommissioningBackend;

/// One current-axis validation evidence item for a single sample delay.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct CurrentValidationAxisEvidence {
    /// `CURRENT_AXIS_VALIDATION_*` status code for this delay.
    pub status: u8,
    pub attempt: u8,
    /// Signed current target used for each pulse.
    pub target: i16,
    pub sample_delay_ms: u16,
    /// Positive-pulse response normalized to target, in permille.
    pub positive_response_permille: u16,
    /// Negative-pulse response normalized to target, in permille.
    pub negative_response_permille: u16,
    pub cross_axis_permille: u16,
    pub cross_axis_peak_permille: u16,
    pub voltage_output_permille: u16,
    pub encoder_delta_counts: u16,
    /// Signed encoder movement observed during the positive pulse.
    pub positive_encoder_delta_counts: i32,
    /// Signed encoder movement observed during the negative pulse.
    pub negative_encoder_delta_counts: i32,
    /// OR of TMC4671 `STATUS_FLAGS` captured for the positive/negative pair.
    pub status_flags_or: u32,
}

impl CurrentValidationAxisEvidence {
    pub const EMPTY: Self = Self {
        status: crate::commissioning::analysis::CURRENT_AXIS_VALIDATION_ZERO_TARGET,
        attempt: 0,
        target: 0,
        sample_delay_ms: 0,
        positive_response_permille: 0,
        negative_response_permille: 0,
        cross_axis_permille: 0,
        cross_axis_peak_permille: 0,
        voltage_output_permille: 0,
        encoder_delta_counts: 0,
        positive_encoder_delta_counts: 0,
        negative_encoder_delta_counts: 0,
        status_flags_or: 0,
    };
}

/// One raw read contributing to the settled-flux current-validation gate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct CurrentValidationSettledSampleEvidence {
    /// Stable `CURRENT_AXIS_*` axis identifier.
    pub axis: u8,
    pub sample_index: u8,
    pub direction: u8,
    pub raw_index: u8,
    pub attempt: u8,
    /// Signed current target used for this pulse.
    pub target: i16,
    pub sample_delay_ms: u16,
    /// Same-axis current count from `PID_TORQUE_FLUX_ACTUAL`.
    pub same_axis_count: i16,
    /// Cross-axis current count from `PID_TORQUE_FLUX_ACTUAL`.
    pub cross_axis_count: i16,
    /// Cross-axis response normalized to target, in permille.
    pub cross_axis_permille: u16,
    /// Voltage output normalized to the configured limit, in permille.
    pub voltage_output_permille: u16,
    /// Signed encoder movement observed at this raw read.
    pub encoder_delta_counts: i32,
    /// TMC4671 `STATUS_FLAGS` captured at this raw read.
    pub status_flags: u32,
}

impl CurrentValidationSettledSampleEvidence {
    pub const EMPTY: Self = Self {
        axis: 0,
        sample_index: 0,
        direction: 0,
        raw_index: 0,
        attempt: 0,
        target: 0,
        sample_delay_ms: 0,
        same_axis_count: 0,
        cross_axis_count: 0,
        cross_axis_permille: 0,
        voltage_output_permille: 0,
        encoder_delta_counts: 0,
        status_flags: 0,
    };
}

/// No accepted production inductance source.
pub const INDUCTANCE_SOURCE_NONE: u8 = 0;
/// Accepted production inductance source: rotating-field estimator.
pub const INDUCTANCE_SOURCE_ROTATING_FIELD: u8 = 1;

/// High RMS saliency/ripple evidence; warning only.
pub const INDUCTANCE_WARN_HIGH_RMS: u16 = 1 << 0;
/// Half-window drift exceeded the warning threshold but not the hard failure line.
pub const INDUCTANCE_WARN_DRIFT: u16 = 1 << 1;
/// Magnitude branch disagreed with quadrature but stayed inside tolerance.
pub const INDUCTANCE_WARN_MAG_CROSSCHECK: u16 = 1 << 2;
/// TMC4671 status flags were observed during the AC window; warning only.
pub const INDUCTANCE_WARN_STATUS_FLAGS: u16 = 1 << 3;

/// Run-level production inductance evidence.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct InductanceRunEvidence {
    /// Accepted inductance source code.
    pub source: u8,
    pub status: u8,
    pub warning_flags: u16,
    pub ud_count: i16,
    pub realized_frequency_millihz: u32,
    pub elapsed_us: u32,
    pub openloop_phi_delta_counts: u32,
    pub sample_count: u16,
    pub encoder_delta_counts: i32,
    /// OR of pre/post TMC status flags.
    pub status_flags_or: u32,
}

/// Rotating-frame current evidence for production inductance.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct InductanceFrameEvidence {
    pub id_mean_milli_count: i32,
    pub iq_mean_milli_count: i32,
    pub id_rms_milli_count: u32,
    pub iq_rms_milli_count: u32,
    pub drift_permille: u16,
    pub zero_id_mean_milli_count: i32,
    pub zero_iq_mean_milli_count: i32,
}

/// Accepted count-space inductance estimate and cross-check evidence.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct InductanceEstimateEvidence {
    pub x_average_count_ratio_milli: u32,
    pub x_d_count_ratio_milli: u32,
    pub x_q_count_ratio_milli: u32,
    /// `AC_SALIENCY_*` status code.
    pub saliency_status: u8,
    /// `abs(Ld - Lq) / average(Ld, Lq)` in permille.
    pub saliency_permille: u16,
    pub x_mag_nominal_count_ratio_milli: u32,
    pub x_mag_shift_minus_permille: u16,
    pub x_mag_shift_plus_permille: u16,
    pub x_mag_vs_quad_permille: u16,
}

/// Complete production inductance evidence carried from Phase 5.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct InductanceEvidence {
    pub run: InductanceRunEvidence,
    pub frame: InductanceFrameEvidence,
    pub estimate: InductanceEstimateEvidence,
}

impl InductanceEvidence {
    pub const EMPTY: Self = Self {
        run: InductanceRunEvidence {
            source: INDUCTANCE_SOURCE_NONE,
            status: 0,
            warning_flags: 0,
            ud_count: 0,
            realized_frequency_millihz: 0,
            elapsed_us: 0,
            openloop_phi_delta_counts: 0,
            sample_count: 0,
            encoder_delta_counts: 0,
            status_flags_or: 0,
        },
        frame: InductanceFrameEvidence {
            id_mean_milli_count: 0,
            iq_mean_milli_count: 0,
            id_rms_milli_count: 0,
            iq_rms_milli_count: 0,
            drift_permille: 0,
            zero_id_mean_milli_count: 0,
            zero_iq_mean_milli_count: 0,
        },
        estimate: InductanceEstimateEvidence {
            x_average_count_ratio_milli: 0,
            x_d_count_ratio_milli: 0,
            x_q_count_ratio_milli: 0,
            saliency_status: crate::electrical_capture::AC_SALIENCY_NOT_DETERMINABLE,
            saliency_permille: 0,
            x_mag_nominal_count_ratio_milli: 0,
            x_mag_shift_minus_permille: 0,
            x_mag_shift_plus_permille: 0,
            x_mag_vs_quad_permille: 0,
        },
    };
}

#[cfg(test)]
impl InductanceEvidence {
    pub(crate) const fn test_fixture() -> Self {
        Self {
            run: InductanceRunEvidence {
                source: INDUCTANCE_SOURCE_ROTATING_FIELD,
                status: 0,
                warning_flags: 0,
                ud_count: 768,
                realized_frequency_millihz: 1_000_000,
                elapsed_us: 8_000,
                openloop_phi_delta_counts: 524_288,
                sample_count: 104,
                encoder_delta_counts: 0,
                status_flags_or: 0,
            },
            frame: InductanceFrameEvidence {
                id_mean_milli_count: 20_000,
                iq_mean_milli_count: -84_000,
                id_rms_milli_count: 5_000,
                iq_rms_milli_count: 21_000,
                drift_permille: 40,
                zero_id_mean_milli_count: 0,
                zero_iq_mean_milli_count: 0,
            },
            estimate: InductanceEstimateEvidence {
                x_average_count_ratio_milli: 8_600,
                x_d_count_ratio_milli: 9_200,
                x_q_count_ratio_milli: 8_000,
                saliency_status: crate::electrical_capture::AC_SALIENCY_DETERMINABLE,
                saliency_permille: 140,
                x_mag_nominal_count_ratio_milli: 8_780,
                x_mag_shift_minus_permille: 4,
                x_mag_shift_plus_permille: 4,
                x_mag_vs_quad_permille: 20,
            },
        }
    }
}

/// Which constructor family built a `CommissioningEngine`; selects the terminal reply payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum EngineKind {
    Commission,
    Calibrate,
    Selftest,
}

/// Result of a `step()` call.
#[derive(Debug, defmt::Format)]
#[allow(clippy::large_enum_variant)]
pub enum StepResult {
    ReadyNow,
    At(u64),
    PhaseChanged(CommissionPhase),
    InnerFailed(CommissionError),
    CalibrateDone(AdcCalResult),
    SelftestDone,
    CommissionDone(CommissionResult),
}

/// Timing capture did not run.
pub const COMMISSION_TIMING_NOT_RUN: u8 = 0;
/// Timing capture completed inside its method envelope.
pub const COMMISSION_TIMING_ACCEPTED: u8 = 1;
/// Timing capture was rejected by its method envelope.
pub const COMMISSION_TIMING_REJECTED: u8 = 2;

/// Electrical-identification timing method identifier for resistance.
pub const COMMISSION_TIMING_METHOD_RESISTANCE: u8 = 0;
/// Electrical-identification timing method identifier for inductance.
pub const COMMISSION_TIMING_METHOD_INDUCTANCE: u8 = 1;
/// Electrical-identification timing method slot reserved for the retired delay capture; always
/// reads `CommissionTimingSummary::NOT_RUN`.
pub const COMMISSION_TIMING_METHOD_DELAY: u8 = 2;

/// Compact retained timing result for one electrical-identification method.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct CommissionTimingSummary {
    /// `COMMISSION_TIMING_*` state.
    pub status: u8,
    pub overflowed: bool,
    pub evidence: crate::commissioning::capture_timing::CaptureTimingEvidence,
}

impl CommissionTimingSummary {
    /// Summary for a method that did not run.
    pub const NOT_RUN: Self = Self {
        status: COMMISSION_TIMING_NOT_RUN,
        overflowed: false,
        evidence: crate::commissioning::capture_timing::CaptureTimingEvidence::EMPTY,
    };

    /// Build an accepted summary.
    #[must_use]
    pub const fn accepted(
        evidence: crate::commissioning::capture_timing::CaptureTimingEvidence,
    ) -> Self {
        Self {
            status: COMMISSION_TIMING_ACCEPTED,
            overflowed: false,
            evidence,
        }
    }

    /// Build a rejected summary from the last observable timing snapshot.
    #[must_use]
    pub const fn rejected(
        evidence: crate::commissioning::capture_timing::CaptureTimingEvidence,
        overflowed: bool,
    ) -> Self {
        Self {
            status: COMMISSION_TIMING_REJECTED,
            overflowed,
            evidence,
        }
    }
}

/// Pack three R/L/delay timing summaries into the terminal wire bitfield.
#[must_use]
pub fn pack_commission_timing_summary(summaries: [CommissionTimingSummary; 3]) -> u32 {
    let states = u32::from(summaries[0].status & 0x03)
        | (u32::from(summaries[1].status & 0x03) << 2)
        | (u32::from(summaries[2].status & 0x03) << 4);
    let rejected = summaries
        .iter()
        .any(|summary| summary.status == COMMISSION_TIMING_REJECTED);
    let missed_total = summaries.iter().fold(0_u32, |total, summary| {
        total.saturating_add(u32::from(summary.evidence.missed_samples))
    });
    let max_lateness = summaries
        .iter()
        .map(|summary| summary.evidence.max_lateness_us)
        .max()
        .unwrap_or(0);
    let overflowed = summaries.iter().any(|summary| summary.overflowed)
        || missed_total > u32::from(u8::MAX)
        || max_lateness > u32::from(u16::MAX);

    states
        | (u32::from(rejected) << 6)
        | (u32::from(overflowed) << 7)
        | (missed_total.min(u32::from(u8::MAX)) << 8)
        | (max_lateness.min(u32::from(u16::MAX)) << 16)
}

/// Result of inner (electrical) commissioning.
#[derive(Debug, Clone, defmt::Format)]
pub struct InnerResult {
    pub status: CommissionStatus,
    pub r_count_milli: u32,
    pub l_count_micro: u32,
    /// Computed flux P gain (Q8.8).
    pub flux_p: u16,
    /// Computed flux I gain (raw Q4.12).
    pub flux_i: u16,
    /// Computed torque P gain (Q8.8).
    pub torque_p: u16,
    /// Computed torque I gain (raw Q4.12).
    pub torque_i: u16,
    /// Candidate `CURRENT_GAINS_SOURCE_*` before validation verdict.
    pub candidate_gains_source: u8,
    /// Candidate `AXIS_SPLIT_SOURCE_*` before validation verdict.
    pub candidate_axis_split_source: u8,
    /// Candidate `CURRENT_GAINS_TIER_*` before validation verdict.
    pub candidate_gains_tier: u8,
    pub candidate_measured_axis_split_permille: u16,
    pub candidate_applied_axis_split_permille: u16,
    pub candidate_axis_split_clamped: u8,
    pub candidate_flux_p: u16,
    pub candidate_flux_i: u16,
    pub candidate_torque_p: u16,
    pub candidate_torque_i: u16,
    pub candidate_attempt: u8,
    pub lambda_us: u32,
    pub theta_e_us: u32,
    /// Source of `theta_e_us`: 0 = the accepted inductance run's phase-delay estimate, 1 = board-
    /// configured fallback.
    pub theta_source: u8,
    pub bandwidth_hz: u32,
    pub inductance: InductanceEvidence,
    pub inner_warning_flags: u8,
    pub timing: [CommissionTimingSummary; 3],
    /// Packed terminal timing status derived from [`Self::timing`].
    pub timing_summary: u32,

    pub resistance_selected_count_slope_milli: i32,
    pub resistance_gain_path_count_slope_milli: i32,
    pub resistance_axis0_count_slope_milli: i32,
    pub resistance_axis1_count_slope_milli: i32,
    pub resistance_axis0_intercept_count: i32,
    pub resistance_axis1_intercept_count: i32,
    pub resistance_axis0_rmse_permille: u16,
    pub resistance_axis1_rmse_permille: u16,
    pub resistance_selected_mask_axis0: u16,
    pub resistance_selected_mask_axis1: u16,
    /// Axis 0 signed-anchor count-slope in milli-units.
    pub resistance_axis0_signed_count_slope_milli: i32,
    /// Axis 1 signed-anchor count-slope in milli-units.
    pub resistance_axis1_signed_count_slope_milli: i32,
    /// Axis 0 signed-anchor asymmetry in permille.
    pub resistance_axis0_signed_asymmetry_permille: u16,
    /// Axis 1 signed-anchor asymmetry in permille.
    pub resistance_axis1_signed_asymmetry_permille: u16,
    /// Axis 0 signed-anchor thermal-drift in permille.
    pub resistance_axis0_drift_permille: u16,
    /// Axis 1 signed-anchor thermal-drift in permille.
    pub resistance_axis1_drift_permille: u16,
    /// OR of all sampled `STATUS_FLAGS` during the resistance run.
    pub resistance_status_flags_or: u32,
    /// Resistance run warning bitfield (`ResistanceWarningFlags`).
    pub resistance_warning_flags: u32,
    pub resistance_peak_abs_current_count: u16,
    pub resistance_max_abs_steady_mean_current_count: u16,
    pub resistance_current_ceiling_count: u16,
    pub resistance_power_stage_tripped: bool,

    pub encoder_alignment_count: u32,
    pub encoder_alignment_electrical_residual_counts: u16,
    pub encoder_alignment_stability_counts: u16,
    pub encoder_alignment_movement_counts: u16,
    pub encoder_alignment_min_movement_counts: u16,
    pub encoder_alignment_counts_per_electrical_rev: u16,
    pub adc_residual_chop0: AdcResidualEvidence,
    pub adc_residual_chop7: AdcResidualEvidence,

    /// `CURRENT_GAINS_SOURCE_*`.
    pub current_gains_source: u8,
    /// `AXIS_SPLIT_SOURCE_*`.
    pub axis_split_source: u8,
    /// `CURRENT_GAINS_TIER_*`.
    pub gains_tier: u8,
    /// Measured axis split ratio, permille where 1000 = 1.000x.
    pub measured_axis_split_permille: u16,
    pub applied_axis_split_permille: u16,
    pub axis_split_clamped: u8,
    /// Bitmask of `CURRENT_VALIDATION_AXIS_*` axes that passed validation.
    pub current_validation_axes: u8,
    pub retry_budget_exhausted: u8,
    /// `CURRENT_LOOP_FAILURE_*`.
    pub current_loop_failure_reason: u8,
    /// Closed-loop entry fast stability status (`CLOSED_LOOP_ACTIVATION_STATUS_*`).
    pub closed_loop_activation_status: u8,
    pub closed_loop_activation_position_1: i32,
    pub closed_loop_activation_position_2: i32,
    pub closed_loop_activation_drift_count: u16,
    pub closed_loop_activation_threshold_count: u16,
    pub closed_loop_activation_runaway: u8,
    /// Sustained-hold gate status (`HOLD_GATE_STATUS_*`).
    pub current_hold_status: u8,
    /// Sustained-hold warning bitfield (`HOLD_GATE_WARNING_*`).
    pub current_hold_warning_flags: u16,
    pub current_hold_elapsed_us: u32,
    pub current_hold_requested_sample_period_us: u16,
    pub current_hold_sample_count: u8,
    pub current_hold_position_span_count: u16,
    pub current_hold_position_drift_count: u16,
    pub current_hold_torque_mean_count: i16,
    pub current_hold_torque_rms_count: u16,
    pub current_hold_torque_peak_to_peak_count: u16,
    pub current_hold_torque_crossing_count: u8,
    pub current_hold_flux_mean_count: i16,
    pub current_hold_flux_rms_count: u16,
    pub current_hold_flux_peak_to_peak_count: u16,
    pub current_hold_flux_crossing_count: u8,
    /// OR of all sampled TMC4671 `STATUS_FLAGS`.
    pub current_hold_status_flags_or: u32,
    pub current_hold_actionable_status_count: u8,
    pub current_validation_step_amplitude: u16,
    pub current_validation_flux_step_amplitude: u16,
    pub current_validation_torque_step_amplitude: u16,
    pub current_validation_pidout_limit: u16,
    pub current_validation_current_limited: u16,
    pub current_validation_voltage_limited: u16,
    pub current_validation_max_p: u16,
    pub current_settled_validation_count: u8,
    pub current_settled_validation: [CurrentValidationSettledSampleEvidence;
        crate::commissioning::analysis::CURRENT_VALIDATION_SETTLED_MAX_SAMPLES],
    pub current_flux_validation_count: u8,
    pub current_flux_validation: [CurrentValidationAxisEvidence;
        crate::commissioning::analysis::CURRENT_VALIDATION_MAX_SAMPLES_PER_AXIS],
    pub current_torque_validation_count: u8,
    pub current_torque_validation: [CurrentValidationAxisEvidence;
        crate::commissioning::analysis::CURRENT_VALIDATION_MAX_SAMPLES_PER_AXIS],
}

/// ADC residual stage sampled with PWM chopping disabled after offset programming.
pub const ADC_RESIDUAL_STAGE_CHOP_OFF: u8 = 0;
/// ADC residual stage sampled with PWM chopping restored after offset programming.
pub const ADC_RESIDUAL_STAGE_CHOP_ON: u8 = 1;

/// Zero-current ADC residual evidence captured after programming ADC offsets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct AdcResidualEvidence {
    /// `ADC_RESIDUAL_STAGE_*` discriminator.
    pub stage: u8,
    pub sample_count: u8,
    /// `PWM_SV_CHOP` readback for this residual block.
    pub pwm_sv_chop: u8,
    /// `PWM_BBM_H_BBM_L` readback for this residual block.
    pub pwm_bbm: u32,
    /// `ADC_I0_SCALE_OFFSET` readback after programming.
    pub adc_i0_scale_offset: u32,
    /// `ADC_I1_SCALE_OFFSET` readback after programming.
    pub adc_i1_scale_offset: u32,
    /// Mean low-half raw phase-current monitor from `ADC_IWY_IUX`.
    pub adc_iux_mean_count: i16,
    /// Mean high-half raw phase-current monitor from `ADC_IWY_IUX`.
    pub adc_iwy_mean_count: i16,
    /// Mean low-half measured flux current from `PID_TORQUE_FLUX_ACTUAL`.
    pub pid_flux_mean_count: i16,
    /// Mean high-half measured torque current from `PID_TORQUE_FLUX_ACTUAL`.
    pub pid_torque_mean_count: i16,
}

impl AdcResidualEvidence {
    pub const EMPTY: Self = Self {
        stage: ADC_RESIDUAL_STAGE_CHOP_OFF,
        sample_count: 0,
        pwm_sv_chop: 0,
        pwm_bbm: 0,
        adc_i0_scale_offset: 0,
        adc_i1_scale_offset: 0,
        adc_iux_mean_count: 0,
        adc_iwy_mean_count: 0,
        pid_flux_mean_count: 0,
        pid_torque_mean_count: 0,
    };
}

/// Result of the calibration subset requested by a calibrate engine.
#[derive(Debug, Clone, defmt::Format)]
pub struct AdcCalResult {
    pub adc_i0: u16,
    pub adc_i1: u16,
    pub encoder_count: u32,
    /// Folded residual of `encoder_count` modulo one electrical revolution.
    pub encoder_alignment_electrical_residual_counts: u16,
    pub encoder_alignment_stability_counts: u16,
    pub encoder_alignment_movement_counts: u16,
    pub encoder_alignment_min_movement_counts: u16,
    pub encoder_alignment_counts_per_electrical_rev: u16,
    pub adc_residual_chop0: AdcResidualEvidence,
    pub adc_residual_chop7: AdcResidualEvidence,
}

/// Result of current-loop commissioning.
#[derive(Debug, Clone, defmt::Format)]
pub struct CommissionResult {
    pub inner: InnerResult,
    /// Velocity P gain (Q8.8) written during closed-loop entry.
    pub velocity_p: u16,
    /// Velocity I gain (Q4.12) written during closed-loop entry.
    pub velocity_i: u16,
    /// Position P gain (Q8.8) written during closed-loop entry.
    pub position_p: u16,
    /// Position I gain (Q4.12) written during closed-loop entry.
    pub position_i: u16,
    /// Velocity limit published during closed-loop entry.
    pub velocity_limit: u32,
    /// Applied velocity-filter cutoff in Hz (0 = disabled).
    pub velocity_filter_hz: u16,
    /// Applied torque-filter cutoff in Hz (0 = disabled).
    pub torque_filter_hz: u16,
    /// Applied position-filter cutoff in Hz (0 = disabled).
    pub position_filter_hz: u16,
    /// Applied flux-filter cutoff in Hz (0 = disabled).
    pub flux_filter_hz: u16,
}

#[cfg(test)]
mod commission_timing_tests {
    use super::{
        COMMISSION_TIMING_ACCEPTED, COMMISSION_TIMING_NOT_RUN, COMMISSION_TIMING_REJECTED,
        CommissionTimingSummary, pack_commission_timing_summary,
    };
    use crate::commissioning::capture_timing::CaptureTimingEvidence;

    fn summary(status: u8, missed_samples: u16, max_lateness_us: u32) -> CommissionTimingSummary {
        CommissionTimingSummary {
            status,
            overflowed: false,
            evidence: CaptureTimingEvidence {
                requested_period_us: 100,
                valid_samples: 12,
                missed_samples,
                max_consecutive_misses: 1,
                max_lateness_us,
                max_interval_us: 125,
                max_poll_wall_us: 20,
                max_spi_wall_us: 8,
            },
        }
    }

    #[test]
    fn commission_timing_packs_states_and_worst_case_metrics() {
        let packed = pack_commission_timing_summary([
            summary(COMMISSION_TIMING_ACCEPTED, 2, 15),
            summary(COMMISSION_TIMING_REJECTED, 3, 40),
            CommissionTimingSummary::NOT_RUN,
        ]);

        assert_eq!(packed & 0x03, u32::from(COMMISSION_TIMING_ACCEPTED));
        assert_eq!((packed >> 2) & 0x03, u32::from(COMMISSION_TIMING_REJECTED));
        assert_eq!((packed >> 4) & 0x03, u32::from(COMMISSION_TIMING_NOT_RUN));
        assert_ne!(packed & (1 << 6), 0);
        assert_eq!((packed >> 8) & 0xff, 5);
        assert_eq!(packed >> 16, 40);
    }

    #[test]
    fn commission_timing_marks_metric_saturation_as_overflow() {
        let mut resistance = summary(COMMISSION_TIMING_ACCEPTED, 250, 70_000);
        resistance.overflowed = true;
        let packed = pack_commission_timing_summary([
            resistance,
            summary(COMMISSION_TIMING_ACCEPTED, 20, 1),
            CommissionTimingSummary::NOT_RUN,
        ]);

        assert_ne!(packed & (1 << 7), 0);
        assert_eq!((packed >> 8) & 0xff, 0xff);
        assert_eq!(packed >> 16, 0xffff);
    }
}
