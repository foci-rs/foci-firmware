//! Board-agnostic post-processing for `CommissioningEngine::step()` results.

#[cfg(test)]
mod characterization_tests;
pub mod integral;
#[cfg(test)]
mod manifest_completeness_tests;
pub mod post_actions;
pub mod replies;
mod restore;
pub mod restore_machine;
pub mod robustness;
#[cfg(test)]
pub(crate) mod test_support;
#[cfg(test)]
mod tests;

pub use post_actions::{StepperTaskDirective, apply_stepper_post_action_state};
pub use replies::{CommissionReplySink, emit_phase_reply, emit_terminal_reply};
pub use restore_machine::{RestoreStep, TerminalRestoreMachine};

use crate::autotune::CommissionPhase;
use crate::commissioning::integral_retention::IntegralRetentionSlot;
use crate::commissioning::types::{AdcCalResult, CommissionResult, EngineKind};
#[cfg(test)]
use crate::commissioning::{
    CommissioningEngine,
    types::{CommissioningBackend, StepResult},
};
use crate::pid::{InnerLoopGains, OuterLoopGains};
use crate::selftest::SelftestResults;
use crate::state::stepper::StepperChannelState;
use crate::state::tmc::TmcChannelState;

/// Borrowed view of the per-engine task locals the dispatch needs to mutate.
pub struct DispatchState<'a> {
    pub channel: u8,
    pub tmc: &'static TmcChannelState,
    pub stepper: &'static StepperChannelState,
    pub calibrated: &'a mut bool,
    pub motor_enabled: &'a mut bool,
    pub stored_gains: &'a mut Option<InnerLoopGains>,
}

/// Mutable board-wide evidence retention passed through one dispatch call.
///
/// A retention-free board builds it with [`CommissionRetention::none`]; only outer commissioning
/// engines need the slot, and the retention-free request handler never starts one.
pub struct CommissionRetention<'a> {
    /// Board-wide Integral slot, or `None` for a retention-free board.
    pub integral: Option<&'a mut IntegralRetentionSlot>,
}

impl<'a> CommissionRetention<'a> {
    /// Retain Integral state in the board-owned `integral` slot.
    pub fn new(integral: &'a mut IntegralRetentionSlot) -> Self {
        Self {
            integral: Some(integral),
        }
    }

    /// Retain nothing; dispatch that does not need a slot works unchanged.
    pub const fn none() -> Self {
        Self { integral: None }
    }
}

impl<'a> DispatchState<'a> {
    pub fn new(
        channel: u8,
        tmc: &'static TmcChannelState,
        stepper: &'static StepperChannelState,
        calibrated: &'a mut bool,
        motor_enabled: &'a mut bool,
        stored_gains: &'a mut Option<InnerLoopGains>,
    ) -> Self {
        Self {
            channel,
            tmc,
            stepper,
            calibrated,
            motor_enabled,
            stored_gains,
        }
    }
}

/// What the board should do after the dispatch returns.
pub enum CommissionOutcome {
    Continue,
    PhaseChanged {
        oid: u8,
        phase_id: CommissionPhase,
        engine_kind: EngineKind,
    },
    Evidence {
        reply: ReplyPayload,
    },
    Terminal {
        reply: ReplyPayload,
        actions: PostActions,
    },
}

/// Stepper-runtime transition the board performs after a terminal outcome.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum StepperPostAction {
    None,
    ArmPreservePosition,
    Stop,
}

/// RTIC-bound primitives the board fires after a Terminal outcome.
/// Order: stop_trace -> stepper action -> emit reply.
#[derive(Debug, Clone, Copy, defmt::Format)]
pub struct PostActions {
    pub stop_trace: bool,
    pub stepper: StepperPostAction,
}

impl PostActions {
    pub const NONE: Self = Self {
        stop_trace: false,
        stepper: StepperPostAction::None,
    };
}

/// Wire-reply payload for the board to emit via `klipper_reply_from!`.
#[allow(clippy::large_enum_variant)]
pub enum ReplyPayload {
    CommissionPhase {
        oid: u8,
        phase: u8,
        status: u8,
        diagnostics: crate::selftest::CommissionDiagnostics,
    },
    CommissionResult {
        oid: u8,
        status: u8,
        result: CommissionResult,
    },
    CalibrateResult {
        oid: u8,
        status: u8,
        result: AdcCalResult,
        diagnostics: crate::selftest::CommissionDiagnostics,
    },
    Selftest {
        oid: u8,
        results: SelftestResults,
        diagnostics: crate::selftest::CommissionDiagnostics,
        done_status: u8,
    },
}

const _: () = assert!(core::mem::size_of::<ReplyPayload>() <= 1_400);

fn validate_outer_gains(
    position_p: u16,
    position_i: u16,
    velocity_p: u16,
    velocity_i: u16,
) -> Result<OuterLoopGains, foci_tmc4671::pid::PidGainOutOfRange> {
    use foci_tmc4671::pid::{PidIGain, PidPGain};

    Ok(OuterLoopGains {
        position_p: PidPGain::new(position_p)?,
        position_i: PidIGain::new(position_i)?,
        velocity_p: PidPGain::new(velocity_p)?,
        velocity_i: PidIGain::new(velocity_i)?,
    })
}

fn zero_adc_cal_result() -> AdcCalResult {
    AdcCalResult {
        adc_i0: 0,
        adc_i1: 0,
        encoder_count: 0,
        encoder_alignment_electrical_residual_counts: 0,
        encoder_alignment_stability_counts: 0,
        encoder_alignment_movement_counts: 0,
        encoder_alignment_min_movement_counts: 0,
        encoder_alignment_counts_per_electrical_rev: 0,
        adc_residual_chop0: crate::commissioning::types::AdcResidualEvidence::EMPTY,
        adc_residual_chop7: crate::commissioning::types::AdcResidualEvidence::EMPTY,
    }
}

fn zero_commission_result() -> CommissionResult {
    use crate::commissioning::types::{
        AdcResidualEvidence, CommissionTimingSummary, CurrentValidationAxisEvidence,
        CurrentValidationSettledSampleEvidence, InductanceEvidence, InnerResult,
    };

    let inner = InnerResult {
        status: crate::autotune::CommissionStatus::Failed(
            crate::autotune::CommissionError::Cancelled,
        ),
        r_count_milli: 0,
        l_count_micro: 0,
        flux_p: 0,
        flux_i: 0,
        torque_p: 0,
        torque_i: 0,
        candidate_gains_source: 0,
        candidate_axis_split_source: 0,
        candidate_gains_tier: 0,
        candidate_measured_axis_split_permille: 0,
        candidate_applied_axis_split_permille: 0,
        candidate_axis_split_clamped: 0,
        candidate_flux_p: 0,
        candidate_flux_i: 0,
        candidate_torque_p: 0,
        candidate_torque_i: 0,
        candidate_attempt: 0,
        lambda_us: 0,
        theta_e_us: 0,
        theta_source: 0,
        bandwidth_hz: 0,
        inductance: InductanceEvidence::EMPTY,
        inner_warning_flags: 0,
        timing: [CommissionTimingSummary::NOT_RUN; 3],
        timing_summary: 0,
        resistance_selected_count_slope_milli: 0,
        resistance_gain_path_count_slope_milli: 0,
        resistance_axis0_count_slope_milli: 0,
        resistance_axis1_count_slope_milli: 0,
        resistance_axis0_intercept_count: 0,
        resistance_axis1_intercept_count: 0,
        resistance_axis0_rmse_permille: 0,
        resistance_axis1_rmse_permille: 0,
        resistance_selected_mask_axis0: 0,
        resistance_selected_mask_axis1: 0,
        resistance_axis0_signed_count_slope_milli: 0,
        resistance_axis1_signed_count_slope_milli: 0,
        resistance_axis0_signed_asymmetry_permille: 0,
        resistance_axis1_signed_asymmetry_permille: 0,
        resistance_axis0_drift_permille: 0,
        resistance_axis1_drift_permille: 0,
        resistance_status_flags_or: 0,
        resistance_warning_flags: 0,
        resistance_peak_abs_current_count: 0,
        resistance_max_abs_steady_mean_current_count: 0,
        resistance_current_ceiling_count: 0,
        resistance_power_stage_tripped: false,
        encoder_alignment_count: 0,
        encoder_alignment_electrical_residual_counts: 0,
        encoder_alignment_stability_counts: 0,
        encoder_alignment_movement_counts: 0,
        encoder_alignment_min_movement_counts: 0,
        encoder_alignment_counts_per_electrical_rev: 0,
        adc_residual_chop0: AdcResidualEvidence::EMPTY,
        adc_residual_chop7: AdcResidualEvidence::EMPTY,
        current_gains_source: 0,
        axis_split_source: 0,
        gains_tier: 0,
        measured_axis_split_permille: 0,
        applied_axis_split_permille: 0,
        axis_split_clamped: 0,
        current_validation_axes: 0,
        retry_budget_exhausted: 0,
        current_loop_failure_reason: 0,
        closed_loop_activation_status: 0,
        closed_loop_activation_position_1: 0,
        closed_loop_activation_position_2: 0,
        closed_loop_activation_drift_count: 0,
        closed_loop_activation_threshold_count: 0,
        closed_loop_activation_runaway: 0,
        current_hold_status: 0,
        current_hold_warning_flags: 0,
        current_hold_elapsed_us: 0,
        current_hold_requested_sample_period_us: 0,
        current_hold_sample_count: 0,
        current_hold_position_span_count: 0,
        current_hold_position_drift_count: 0,
        current_hold_torque_mean_count: 0,
        current_hold_torque_rms_count: 0,
        current_hold_torque_peak_to_peak_count: 0,
        current_hold_torque_crossing_count: 0,
        current_hold_flux_mean_count: 0,
        current_hold_flux_rms_count: 0,
        current_hold_flux_peak_to_peak_count: 0,
        current_hold_flux_crossing_count: 0,
        current_hold_status_flags_or: 0,
        current_hold_actionable_status_count: 0,
        current_validation_step_amplitude: 0,
        current_validation_flux_step_amplitude: 0,
        current_validation_torque_step_amplitude: 0,
        current_validation_pidout_limit: 0,
        current_validation_current_limited: 0,
        current_validation_voltage_limited: 0,
        current_validation_max_p: 0,
        current_settled_validation_count: 0,
        current_settled_validation: [CurrentValidationSettledSampleEvidence::EMPTY;
            crate::autotune::CURRENT_VALIDATION_SETTLED_MAX_SAMPLES],
        current_flux_validation_count: 0,
        current_flux_validation: [CurrentValidationAxisEvidence::EMPTY;
            crate::autotune::CURRENT_VALIDATION_MAX_SAMPLES_PER_AXIS],
        current_torque_validation_count: 0,
        current_torque_validation: [CurrentValidationAxisEvidence::EMPTY;
            crate::autotune::CURRENT_VALIDATION_MAX_SAMPLES_PER_AXIS],
    };

    CommissionResult {
        inner,
        fallback_velocity_p: 0,
        fallback_velocity_i: 0,
        fallback_position_p: 0,
        fallback_position_i: 0,
        fallback_velocity_limit: 0,
        velocity_filter_hz: 0,
        torque_filter_hz: 0,
        position_filter_hz: 0,
        flux_filter_hz: 0,
    }
}

fn calibration_status_from_commission_error(error: crate::autotune::CommissionError) -> u8 {
    use crate::autotune::CommissionError;
    use crate::calibration::CalibrationError;

    let calibration_error = match error {
        CommissionError::Spi => CalibrationError::SpiError,
        CommissionError::ChipResetDetected => CalibrationError::ChipResetDetected,
        CommissionError::MotorEnabled => CalibrationError::AlreadyEnabled,
        CommissionError::EncoderFault => CalibrationError::EncoderFault,
        CommissionError::ClosedLoopActivationUnstable => {
            CalibrationError::ClosedLoopActivationUnstable
        }
        CommissionError::Cancelled => CalibrationError::Cancelled,
        CommissionError::AdcFault => CalibrationError::AdcFault,
        CommissionError::CoilFault => CalibrationError::CoilFault,
        CommissionError::PhaseFault => CalibrationError::PhaseFault,
        CommissionError::NoCurrent => CalibrationError::NoCurrent,
        CommissionError::CurrentValidationFailed => CalibrationError::CurrentValidationFailed,
        CommissionError::InvalidSchedule => CalibrationError::InvalidSchedule,
        CommissionError::CurrentHoldFailed => CalibrationError::CurrentHoldFailed,
        CommissionError::FaultInterlock => CalibrationError::FaultInterlock,
        CommissionError::Shutdown => CalibrationError::Shutdown,
        CommissionError::SafeStateIncomplete => CalibrationError::SafeStateIncomplete,
        _ => CalibrationError::InternalError,
    };
    calibration_error.status_code()
}

#[cfg(test)]
pub(crate) async fn drive_commission_result<B: CommissioningBackend>(
    result: StepResult,
    engine: &mut Option<CommissioningEngine>,
    backend: &mut B,
    state: &mut DispatchState<'_>,
    pwm_maxcnt: u16,
) -> CommissionOutcome {
    match result {
        StepResult::ReadyNow
        | StepResult::At(_)
        | StepResult::PhaseChanged(_)
        | StepResult::VelocityIntegralEvent(_)
        | StepResult::BreakawayCampaignEvent(_)
        | StepResult::BreakawayIntegralPlanReady { .. } => {
            unreachable!("non-terminal step reached the terminal restore driver")
        }
        terminal @ (StepResult::VelocityIntegralTerminal(_)
        | StepResult::RobustnessReversalTerminal(_)
        | StepResult::SelftestDone
        | StepResult::InnerFailed(_)
        | StepResult::CalibrateDone(_)
        | StepResult::CommissionDone(_)
        | StepResult::OuterDone(_)
        | StepResult::OuterFailed(_)) => {
            let mut machine = TerminalRestoreMachine::start(terminal, state.channel, pwm_maxcnt);
            drive_restore_machine(&mut machine, engine, backend, state, None).await
        }
    }
}

#[cfg(test)]
async fn drive_restore_machine<B: CommissioningBackend>(
    machine: &mut TerminalRestoreMachine,
    engine: &mut Option<CommissioningEngine>,
    backend: &mut B,
    state: &mut DispatchState<'_>,
    mut retention: Option<&mut CommissionRetention<'_>>,
) -> CommissionOutcome {
    loop {
        let retention = retention.as_deref_mut();
        match machine.poll_step(engine, backend, state, retention).await {
            RestoreStep::Pending => {}
            RestoreStep::Done(outcome) => return outcome,
        }
    }
}

#[cfg(test)]
mod unit_tests {
    use super::*;

    #[test]
    fn calibration_status_from_commission_error_maps_cancelled() {
        assert_eq!(
            calibration_status_from_commission_error(crate::autotune::CommissionError::Cancelled),
            crate::calibration::CalibrationError::Cancelled.status_code(),
        );
    }
}
