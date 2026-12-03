//! Public data types for commissioning.

use crate::commissioning::run_types::{CommissionError, CommissionPhase, CommissionStatus};

/// Compatibility re-export for existing `commissioning::types` backend users.
pub use crate::commissioning::backend::CommissioningBackend;
pub use crate::commissioning::inner_result::{
    CandidateGains, ClosedLoopActivationEvidence, CurrentHoldEvidence, CurrentValidationEvidence,
    GainsVerdict, InductanceIdentificationEvidence, ResistanceEvidence,
};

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

/// What the inductance setup saw of the TMC4671 open-loop velocity ramp.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct InductanceRampEvidence {
    /// `OPENLOOP_VELOCITY_ACTUAL` before the setup rewrote the open-loop target, in rpm.
    pub entry_velocity: i32,
    /// Time from the enable to the read that ended the wait, in microseconds.
    pub wait_us: u32,
    /// `OPENLOOP_VELOCITY_ACTUAL` reads taken during the wait.
    pub polls: u16,
    /// The last `OPENLOOP_VELOCITY_ACTUAL` read, in rpm.
    pub last_velocity: i32,
}

impl InductanceRampEvidence {
    /// No ramp observed.
    pub const EMPTY: Self = Self {
        entry_velocity: 0,
        wait_us: 0,
        polls: 0,
        last_velocity: 0,
    };
}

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
    /// The open-loop velocity ramp observed before the AC window.
    pub ramp: InductanceRampEvidence,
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
            ramp: InductanceRampEvidence::EMPTY,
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
                ramp: InductanceRampEvidence {
                    entry_velocity: -3,
                    wait_us: 1_150,
                    polls: 6,
                    last_velocity: 1_200,
                },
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

/// Sentinel for `GainFloorCaptureTiming::first_dropped_slot` when no slot was dropped.
pub const NO_DROPPED_SLOT: u8 = u8::MAX;

/// Slot timing margin and interference counters recorded for one gain-floor capture.
///
/// All times are microseconds and cover dropped slots as well as kept ones.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, defmt::Format)]
pub struct GainFloorCaptureTiming {
    /// Position of this capture within the gain-floor run.
    pub capture_index: u8,
    /// Wire code of the capture outcome.
    pub result: u8,
    /// Slots dropped because their reads finished after the slot deadline.
    pub dropped_slots: u8,
    /// Samples kept in the capture buffer.
    pub valid_samples: u8,
    /// Grid index of the first dropped slot, capped at 254, or [`NO_DROPPED_SLOT`].
    pub first_dropped_slot: u8,
    /// Largest delay from a slot's scheduled start until the task was ready to read.
    pub max_lateness_us: u32,
    /// Largest time from a slot's scheduled start until both reads completed.
    pub max_service_us: u32,
    /// Largest time spent in the torque and position reads of one slot.
    pub max_spi_wall_us: u32,
    /// Interference counter growth across the capture.
    pub interference: crate::capture_interference::InterferenceSnapshot,
}

/// Per-run record of capture timing, one entry per capture; capacity 4 is the seat capture plus
/// three step captures.
pub type GainFloorTimingLog = heapless::Vec<GainFloorCaptureTiming, 4>;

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
    pub candidate: CandidateGains,
    pub inductance_run: InductanceIdentificationEvidence,
    pub resistance: ResistanceEvidence,

    pub encoder_alignment_count: u32,

    pub gains: GainsVerdict,
    pub validation: CurrentValidationEvidence,
    pub closed_loop_activation: ClosedLoopActivationEvidence,
    pub hold: CurrentHoldEvidence,
}

/// Result of the calibration subset requested by a calibrate engine.
#[derive(Debug, Clone, defmt::Format)]
pub struct AdcCalResult {
    pub adc_i0: u16,
    pub adc_i1: u16,
    pub encoder_count: u32,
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
    /// Measured plant gain in milli rad/s^2 per commanded current count (0 = not measured).
    pub plant_gain_milli: u32,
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
