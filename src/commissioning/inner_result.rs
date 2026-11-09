//! Per-phase evidence groups held by [`InnerResult`](crate::commissioning::types::InnerResult).

use crate::commissioning::types::{
    AdcResidualEvidence, CommissionTimingSummary, CurrentValidationAxisEvidence,
    CurrentValidationSettledSampleEvidence, InductanceEvidence,
};

/// Encoder-alignment evidence with the ADC residual blocks sampled around it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct EncoderAlignmentEvidence {
    /// Folded residual of the aligned encoder count modulo one electrical revolution.
    pub electrical_residual_counts: u16,
    pub stability_counts: u16,
    pub movement_counts: u16,
    pub min_movement_counts: u16,
    pub counts_per_electrical_rev: u16,
    pub adc_residual_chop0: AdcResidualEvidence,
    pub adc_residual_chop7: AdcResidualEvidence,
}

impl EncoderAlignmentEvidence {
    /// Evidence for a run that never reached encoder alignment.
    pub const EMPTY: Self = Self {
        electrical_residual_counts: 0,
        stability_counts: 0,
        movement_counts: 0,
        min_movement_counts: 0,
        counts_per_electrical_rev: 0,
        adc_residual_chop0: AdcResidualEvidence::EMPTY,
        adc_residual_chop7: AdcResidualEvidence::EMPTY,
    };
}

/// Resistance-run fit results per axis (slopes, intercepts, RMSE, signed-anchor checks) and
/// power-stage limits, copied from the run that selects `r_count_milli` and reported in the
/// resistance replies.
#[derive(Debug, Clone, defmt::Format)]
pub struct ResistanceEvidence {
    pub selected_count_slope_milli: i32,
    pub gain_path_count_slope_milli: i32,
    pub axis0_count_slope_milli: i32,
    pub axis1_count_slope_milli: i32,
    pub axis0_intercept_count: i32,
    pub axis1_intercept_count: i32,
    pub axis0_rmse_permille: u16,
    pub axis1_rmse_permille: u16,
    pub selected_mask_axis0: u16,
    pub selected_mask_axis1: u16,
    /// Axis 0 signed-anchor count-slope in milli-units.
    pub axis0_signed_count_slope_milli: i32,
    /// Axis 1 signed-anchor count-slope in milli-units.
    pub axis1_signed_count_slope_milli: i32,
    /// Axis 0 signed-anchor asymmetry in permille.
    pub axis0_signed_asymmetry_permille: u16,
    /// Axis 1 signed-anchor asymmetry in permille.
    pub axis1_signed_asymmetry_permille: u16,
    /// Axis 0 signed-anchor thermal-drift in permille.
    pub axis0_drift_permille: u16,
    /// Axis 1 signed-anchor thermal-drift in permille.
    pub axis1_drift_permille: u16,
    /// OR of all sampled `STATUS_FLAGS` during the resistance run.
    pub status_flags_or: u32,
    /// Resistance run warning bitfield (`ResistanceWarningFlags`).
    pub warning_flags: u32,
    pub peak_abs_current_count: u16,
    pub max_abs_steady_mean_current_count: u16,
    pub current_ceiling_count: u16,
    pub power_stage_tripped: bool,
}

/// Sustained-hold gate evidence captured before closed-loop entry.
#[derive(Debug, Clone, defmt::Format)]
pub struct CurrentHoldEvidence {
    /// Sustained-hold gate status (`HOLD_GATE_STATUS_*`).
    pub status: u8,
    /// Sustained-hold warning bitfield (`HOLD_GATE_WARNING_*`).
    pub warning_flags: u16,
    pub elapsed_us: u32,
    pub requested_sample_period_us: u16,
    pub sample_count: u8,
    pub position_span_count: u16,
    pub position_drift_count: u16,
    pub torque_mean_count: i16,
    pub torque_rms_count: u16,
    pub torque_peak_to_peak_count: u16,
    pub torque_crossing_count: u8,
    pub flux_mean_count: i16,
    pub flux_rms_count: u16,
    pub flux_peak_to_peak_count: u16,
    pub flux_crossing_count: u8,
    /// OR of all sampled TMC4671 `STATUS_FLAGS`.
    pub status_flags_or: u32,
    pub actionable_status_count: u8,
}

/// Result of the stability check run on closed-loop entry, reported in the closed-loop activation
/// reply. Holds the not-run status and zeros until that check executes.
#[derive(Debug, Clone, defmt::Format)]
pub struct ClosedLoopActivationEvidence {
    /// Closed-loop entry fast stability status (`CLOSED_LOOP_ACTIVATION_STATUS_*`).
    pub status: u8,
    pub position_1: i32,
    pub position_2: i32,
    pub drift_count: u16,
    pub threshold_count: u16,
    pub runaway: u8,
}

/// Step-response validation of the synthesised current-loop gains, reported in the
/// current-validation replies. Samples and counts stay empty for axes the validation did not run.
#[derive(Debug, Clone, defmt::Format)]
pub struct CurrentValidationEvidence {
    /// Bitmask of `CURRENT_VALIDATION_AXIS_*` axes that passed validation.
    pub axes: u8,
    pub step_amplitude: u16,
    pub flux_step_amplitude: u16,
    pub torque_step_amplitude: u16,
    pub pidout_limit: u16,
    pub current_limited: u16,
    pub voltage_limited: u16,
    pub max_p: u16,
    pub settled_sample_count: u8,
    pub settled_samples: [CurrentValidationSettledSampleEvidence;
        crate::commissioning::analysis::CURRENT_VALIDATION_SETTLED_MAX_SAMPLES],
    pub flux_sample_count: u8,
    pub flux_samples: [CurrentValidationAxisEvidence;
        crate::commissioning::analysis::CURRENT_VALIDATION_MAX_SAMPLES_PER_AXIS],
    pub torque_sample_count: u8,
    pub torque_samples: [CurrentValidationAxisEvidence;
        crate::commissioning::analysis::CURRENT_VALIDATION_MAX_SAMPLES_PER_AXIS],
}

/// Candidate current-loop gains and their provenance before the validation verdict.
#[derive(Debug, Clone, defmt::Format)]
pub struct CandidateGains {
    /// Candidate `CURRENT_GAINS_SOURCE_*` before validation verdict.
    pub gains_source: u8,
    /// Candidate `AXIS_SPLIT_SOURCE_*` before validation verdict.
    pub axis_split_source: u8,
    /// Candidate `CURRENT_GAINS_TIER_*` before validation verdict.
    pub gains_tier: u8,
    pub measured_axis_split_permille: u16,
    pub applied_axis_split_permille: u16,
    pub axis_split_clamped: u8,
    pub flux_p: u16,
    pub flux_i: u16,
    pub torque_p: u16,
    pub torque_i: u16,
    pub attempt: u8,
}

/// Final current-loop gains verdict: where the gains came from, the axis split behind them, and
/// why the current-loop stage failed (`failure_reason` is 0 when it did not).
#[derive(Debug, Clone, defmt::Format)]
pub struct GainsVerdict {
    /// `CURRENT_GAINS_SOURCE_*`.
    pub gains_source: u8,
    /// `AXIS_SPLIT_SOURCE_*`.
    pub axis_split_source: u8,
    /// `CURRENT_GAINS_TIER_*`.
    pub gains_tier: u8,
    /// Measured axis split ratio, permille where 1000 = 1.000x.
    pub measured_axis_split_permille: u16,
    pub applied_axis_split_permille: u16,
    pub axis_split_clamped: u8,
    pub retry_budget_exhausted: u8,
    /// `CURRENT_LOOP_FAILURE_*`.
    pub failure_reason: u8,
}

/// Results of the inductance run that sized the gain synthesis (loop delay terms, bandwidth,
/// timing), reported in the inductance and timing replies.
#[derive(Debug, Clone, defmt::Format)]
pub struct InductanceIdentificationEvidence {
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
}
