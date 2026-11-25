use crate::commissioning::analysis::HoldGateAccumulator;

/// Tuning aggressiveness profile for commissioning gain synthesis.
///
/// The profile selects the current-loop bandwidth
/// ([`Self::current_loop_bandwidth_hz`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum CommissionProfile {
    /// Slow, very robust, minimal audible noise.
    Conservative,
    /// Good default for most motors and print setups.
    Balanced,
    /// Fastest safe response; may be audible.
    Stiff,
}

impl CommissionProfile {
    /// Current-loop bandwidth this profile commissions at.
    pub const fn current_loop_bandwidth_hz(self) -> f32 {
        match self {
            Self::Conservative => 600.0,
            Self::Balanced => 1000.0,
            Self::Stiff => 1600.0,
        }
    }

    /// Decode from the wire representation used in the Klipper command.
    ///
    /// | Value | Profile |
    /// |-------|---------|
    /// | 0 | `Conservative` |
    /// | 1 (default) | `Balanced` |
    /// | 2 | `Stiff` |
    ///
    /// `1` and any unknown value map to `Balanced`.
    pub fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Conservative,
            2 => Self::Stiff,
            _ => Self::Balanced,
        }
    }

    /// Encode to the wire representation.
    pub fn to_u8(self) -> u8 {
        match self {
            Self::Conservative => 0,
            Self::Balanced => 1,
            Self::Stiff => 2,
        }
    }
}

pub use crate::commissioning::vocabulary_generated::CommissionError;

impl From<crate::commissioning::capture_timing::TimingReject> for CommissionError {
    fn from(reject: crate::commissioning::capture_timing::TimingReject) -> Self {
        use crate::commissioning::capture_timing::TimingReject;
        match reject {
            TimingReject::NonMonotonicTime => Self::TimingNonMonotonic,
            TimingReject::ArithmeticOverflow => Self::TimingArithmeticOverflow,
            TimingReject::ExcessiveLateness => Self::TimingExcessiveLateness,
            TimingReject::ServiceOverrun => Self::TimingServiceOverrun,
            TimingReject::MissedSamples => Self::TimingMissedSamples,
            TimingReject::ConsecutiveMisses => Self::TimingConsecutiveMisses,
            TimingReject::SpiWallExceedsPoll => Self::TimingSpiWallExceedsPoll,
            TimingReject::TelemetryOverflow => Self::TimingTelemetryOverflow,
            TimingReject::TimestampRange => Self::TimingTimestampRange,
        }
    }
}

/// Overall outcome of a commissioning run.
///
/// Reported in the `foci_commission_done` message.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum CommissionStatus {
    /// All phases passed; gains are reliable.
    Accepted,
    /// All phases passed but at least one used fallback / conservative gains.
    /// Gains are safe to use; the user should review the warnings.
    AcceptedWithWarnings,
    /// Inner commissioning completed successfully; outer commissioning was not
    /// run (e.g., mechanical ID failed). Current-loop gains are valid.
    InnerOnly,
    /// Commissioning failed; no gains should be persisted.
    Failed(CommissionError),
}

impl CommissionStatus {
    /// Encode to the stable status code used in host replies and trace events.
    pub fn to_u8(self) -> u8 {
        match self {
            Self::Accepted => 0,
            Self::AcceptedWithWarnings => 1,
            Self::InnerOnly => 2,
            Self::Failed(e) => e.status_code(),
        }
    }
}

pub use crate::commissioning::vocabulary_generated::CommissionPhase;

/// Sub-states for the `ClosedLoopActivation` engine phase.
#[derive(Debug, Clone, Copy, defmt::Format)]
pub enum ClosedLoopActivationState {
    /// Write current-loop and outer PID gains.
    WriteGains,
    /// Write velocity limit and raise `PIDOUT_UQ_UD_LIMITS`.
    WriteLimits,
    /// Verify `PHI_E_SELECTION` = 3 (ABN encoder from alignment).
    VerifyPhiE,
    /// Zero position, clear integrators, clear status flags.
    ZeroAndClear,
    /// Write `POSITION_SELECTION`, `STEP_WIDTH` with readback.
    WritePositionConfig,
    /// Write biquad filters (best-effort, warn on failure).
    WriteFilters,
    /// Enter position mode: `MODE_RAMP_MODE_MOTION` = `0x8000_0003`.
    EnterPositionMode,
    /// Poll `PID_VELOCITY_ACTUAL` until it reads quiet for consecutive samples
    /// or the cap expires, with the bridge still disabled.
    VelocitySettle {
        /// Next sample timestamp in microseconds.
        next_sample_us: u64,
        /// Cap timestamp in microseconds after which entry proceeds anyway.
        deadline_us: u64,
        /// Consecutive samples so far inside the quiet band.
        quiet_samples: u8,
    },
    /// Re-sync the hold target, clear integrators, assert the enable pin.
    AssertEnable,
    /// Wait 10 ms, read position, wait 20 ms, read again. Verify stable.
    StabilityCheck1 {
        /// First position reading.
        position_1: i32,
        /// Deadline in microseconds for second reading.
        deadline_us: u64,
    },
    /// Second stability read after 20 ms.
    StabilityCheck2 {
        /// First position reading for comparison.
        position_1: i32,
        /// Deadline in microseconds for second reading.
        deadline_us: u64,
    },
    /// Prepare the commissioning-only sustained hold accumulator.
    SustainedHoldStart,
    /// Sample closed-loop hold current, position, and status until the deadline.
    SustainedHoldSample {
        /// Sustained-hold metrics accumulator.
        accumulator: HoldGateAccumulator,
        /// Hold window start timestamp in microseconds.
        started_us: u64,
        /// Next requested sample timestamp in microseconds.
        next_sample_us: u64,
        /// Hold window deadline in microseconds.
        deadline_us: u64,
        /// Requested sample period in microseconds.
        requested_sample_period_us: u16,
        /// True when the cooperative sampler missed the requested cadence.
        sample_overrun: bool,
    },
}

/// Closed-loop entry evidence has not been captured.
pub const CLOSED_LOOP_ACTIVATION_STATUS_NOT_RUN: u8 = 0;
/// Closed-loop entry fast stability check passed.
pub const CLOSED_LOOP_ACTIVATION_STATUS_PASS: u8 = 1;
/// Closed-loop entry detected runaway position growth.
pub const CLOSED_LOOP_ACTIVATION_STATUS_FAIL_RUNAWAY: u8 = 2;
/// Closed-loop entry detected bounded position drift above the threshold.
pub const CLOSED_LOOP_ACTIVATION_STATUS_FAIL_DRIFT: u8 = 3;
/// Closed-loop entry detected bounded drift accepted for downstream hold sampling.
pub const CLOSED_LOOP_ACTIVATION_STATUS_WARN_DRIFT: u8 = 4;

/// Controls which phases run and in what order for the inner engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum InnerSequence {
    /// Re-enable path: ADC cal -> encoder align -> closed-loop entry (saved gains).
    /// Skips coil/wiring/encoder diagnostics -- trusts prior current-loop commissioning validation.
    Calibrate,
    /// Diagnostic path: ADC cal -> coil -> wiring -> encoder -> align -> elec ID.
    Selftest,
    /// Current-loop commissioning path: full diagnostics -> elec ID -> current
    /// tune/validate -> closed-loop entry.
    Commission,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn commission_profile_roundtrip() {
        let profiles = [
            CommissionProfile::Conservative,
            CommissionProfile::Balanced,
            CommissionProfile::Stiff,
        ];
        for p in profiles {
            let code = p.to_u8();
            let decoded = CommissionProfile::from_u8(code);
            assert_eq!(p, decoded, "roundtrip failed for {p:?}");
        }
    }

    #[test]
    fn commission_profile_unknown_maps_to_balanced() {
        assert_eq!(CommissionProfile::from_u8(3), CommissionProfile::Balanced);
        assert_eq!(CommissionProfile::from_u8(255), CommissionProfile::Balanced);
    }

    #[test]
    fn live_error_status_codes_match_the_frozen_wire_contract() {
        let frozen: &[(&str, u8)] = &[
            ("MotorEnabled", 1),
            ("NoCurrent", 2),
            ("Spi", 3),
            ("AdcFault", 4),
            ("CoilFault", 5),
            ("PhaseFault", 6),
            ("EncoderFault", 7),
            ("CurrentValidationFailed", 9),
            ("Shutdown", 14),
            ("AlreadyRunning", 15),
            ("QueueFull", 16),
            ("ChipResetDetected", 18),
            ("ResistanceIdFailed", 19),
            ("ResistanceAdcNotReady", 20),
            ("ResistanceNotArmed", 21),
            ("ResistanceWrongPowerStage", 22),
            ("ResistanceInsufficientLinearPoints", 23),
            ("ResistanceThermalDrift", 24),
            ("ResistanceElectricalAxisMismatch", 25),
            ("ResistanceHighResidual", 26),
            ("ResistanceInvalidMotorType", 27),
            ("ResistancePeakCurrentExceeded", 28),
            ("ResistanceUnsupportedProfile", 29),
            ("ResistanceParameterOutOfBounds", 30),
            ("ResistanceMeasurementEnvelopeUnsupported", 31),
            ("InductanceVelocityTimeout", 32),
            ("InductanceCaptureRejected", 33),
            ("InductanceEncoderMotion", 34),
            ("InductanceCaptureWindow", 35),
            ("InductanceFrequencyOutOfRange", 36),
            ("InductanceLowQuadratureSignal", 37),
            ("InductanceMissingResistanceEvidence", 38),
            ("InductanceReactanceInvalid", 39),
            ("InductanceDriftInvalid", 40),
            ("CurrentHoldFailed", 42),
            ("ClosedLoopActivationUnstable", 43),
            ("ElectricalModelNoSamples", 44),
            ("ElectricalModelScaleZero", 45),
            ("ElectricalThetaTooLarge", 46),
            ("InvalidSchedule", 47),
            ("ResistanceTimingRejected", 48),
            ("ResistanceDeadlineExceeded", 49),
            ("InvalidCurrentLimit", 54),
            ("SchedulePeriodZero", 67),
            ("ScheduleEarlyInvocation", 68),
            ("ScheduleDeadlineOverflow", 69),
            ("ResistanceNonPositiveSlope", 73),
            ("Cancelled", 74),
            ("SafeStateIncomplete", 75),
            ("InductanceCurrentEnvelope", 76),
            ("FaultInterlock", 77),
            ("HostLivenessExpired", 78),
            ("ElapsedTimeConversionInvalid", 83),
            ("TimingNonMonotonic", 88),
            ("TimingArithmeticOverflow", 89),
            ("TimingExcessiveLateness", 90),
            ("TimingServiceOverrun", 91),
            ("TimingMissedSamples", 92),
            ("TimingConsecutiveMisses", 93),
            ("TimingSpiWallExceedsPoll", 94),
            ("TimingTelemetryOverflow", 95),
            ("TimingTimestampRange", 96),
            ("GainFloorInsufficientLinearPoints", 110),
            ("GainFloorNonPositiveSlope", 111),
            ("GainFloorInsufficientCoverage", 113),
            ("GainFloorPeakCurrentExceeded", 114),
            ("GainFloorMotionEnvelopeExceeded", 115),
            ("GainFloorVelocityGainUnrepresentable", 116),
            ("GainFloorPositionGainUnrepresentable", 117),
            ("GainFloorStepOvershoot", 118),
            ("CoilCurrentEnvelope", 119),
            ("CurrentValidationEnvelopeUnreachable", 120),
            ("CurrentGainUnrepresentable", 121),
            ("ResistanceBusVoltageOutOfRange", 122),
            ("GainFloorAxisNotAtRest", 125),
            ("GainFloorStateMissing", 126),
        ];
        assert_eq!(CommissionError::ALL_LIVE.len(), frozen.len());
        for (&(error, code), &(name, frozen_code)) in CommissionError::ALL_LIVE.iter().zip(frozen) {
            assert_eq!(std::format!("{error:?}"), name);
            assert_eq!(code, frozen_code, "{name} differs from the frozen code");
            assert_eq!(
                error.status_code(),
                frozen_code,
                "{name} maps to a different code"
            );
        }
    }

    #[test]
    fn live_error_status_codes_are_unique_and_non_zero() {
        let mut seen = [false; 256];
        for &(error, _) in CommissionError::ALL_LIVE {
            let code = usize::from(error.status_code());
            assert_ne!(
                code, 0,
                "{error:?} must not use code 0 (reserved for success)"
            );
            assert!(!seen[code], "duplicate status_code {code} for {error:?}");
            seen[code] = true;
        }
    }

    #[test]
    fn commission_status_to_u8_uses_stable_status_codes() {
        assert_eq!(CommissionStatus::Accepted.to_u8(), 0);
        assert_eq!(CommissionStatus::AcceptedWithWarnings.to_u8(), 1);
        assert_eq!(CommissionStatus::InnerOnly.to_u8(), 2);
        assert_eq!(
            CommissionStatus::Failed(CommissionError::ChipResetDetected).to_u8(),
            18
        );
    }

    #[test]
    fn phase_wire_codes_are_contiguous() {
        assert_eq!(CommissionPhase::AdcCalibrate.to_u8(), 1);
        assert_eq!(CommissionPhase::CoilCheck.to_u8(), 2);
        assert_eq!(CommissionPhase::PhaseWiringCheck.to_u8(), 3);
        assert_eq!(CommissionPhase::EncoderCheck.to_u8(), 4);
        assert_eq!(CommissionPhase::ElectricalIdentification.to_u8(), 5);
        assert_eq!(CommissionPhase::CurrentTune.to_u8(), 6);
        assert_eq!(CommissionPhase::CurrentValidate.to_u8(), 7);
        assert_eq!(CommissionPhase::InnerDone.to_u8(), 8);
        assert_eq!(CommissionPhase::EncoderAlign.to_u8(), 9);
        assert_eq!(CommissionPhase::ClosedLoopActivation.to_u8(), 10);
        assert_eq!(CommissionPhase::GainFloorMeasurement.to_u8(), 11);
    }

    #[test]
    fn declaration_order_is_frozen() {
        assert_eq!(
            CommissionPhase::DECLARATION_ORDER,
            &[
                ("AdcCalibrate", 1),
                ("CoilCheck", 2),
                ("PhaseWiringCheck", 3),
                ("EncoderCheck", 4),
                ("ElectricalIdentification", 5),
                ("CurrentTune", 6),
                ("CurrentValidate", 7),
                ("InnerDone", 8),
                ("EncoderAlign", 9),
                ("ClosedLoopActivation", 10),
                ("GainFloorMeasurement", 11),
            ]
        );
    }

    #[test]
    fn declaration_order_matches_wire_code_sequence() {
        for (index, &(name, code)) in CommissionPhase::DECLARATION_ORDER.iter().enumerate() {
            assert_eq!(
                usize::from(code),
                index + 1,
                "{name} breaks the no-gap sequence"
            );
        }
    }
}
