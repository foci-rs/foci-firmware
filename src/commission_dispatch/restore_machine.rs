//! Poll-driven per-channel terminal restore.

use core::sync::atomic::Ordering::Relaxed;

use crate::commission_dispatch::{
    CommissionOutcome, DispatchState, PostActions, ReplyPayload, StepperPostAction, restore,
    validate_outer_gains, zero_adc_cal_result, zero_commission_result,
};
use crate::commissioning::CommissioningEngine;
use crate::commissioning::run_types::CommissionError;
use crate::commissioning::types::{
    AdcCalResult, CommissionResult, CommissioningBackend, EngineKind, StepResult,
};
use crate::pid::OuterLoopGains;
use crate::tmc_control::lifecycle::{ArmMotorElectricalStep, LifecycleFlag};
use crate::tmc_safe_state::SafeStateRestoreStep;

/// One advance of a terminal restore.
#[allow(clippy::large_enum_variant)]
pub enum RestoreStep {
    /// More backend work remains; poll again on the next tick.
    Pending,
    /// The restore reached its terminal; the engine slot has been consumed.
    Done(CommissionOutcome),
}

#[allow(clippy::large_enum_variant)]
#[derive(Clone)]
enum TerminalPayload {
    Selftest,
    InnerFailed(CommissionError),
    CalibrateDone(AdcCalResult),
    CommissionDone(CommissionResult),
}

struct OwnedTerminalData {
    payload: TerminalPayload,
    status_error: CommissionError,
}

impl OwnedTerminalData {
    fn new(payload: TerminalPayload) -> Self {
        Self {
            payload,
            status_error: CommissionError::Shutdown,
        }
    }
}

#[allow(clippy::large_enum_variant)]
#[derive(Clone, Copy)]
enum RestoreCursor {
    SelftestRestoreGains(Option<restore::CalibrateGainsRestoreStep>),

    InnerFailedSafeState(SafeStateRestoreStep),
    InnerFailedRestoreGains(Option<restore::CalibrateGainsRestoreStep>),

    CalibrateRestoreGains(Option<restore::CalibrateGainsRestoreStep>),
    CalibrateApplyFilters(Option<crate::tmc_control::filters::FilterCutoffsStep>),
    CalibrateArm(Option<ArmMotorElectricalStep>),
    CalibrateDisarm(SafeStateRestoreStep, u8),

    CommissionClassify,
    CommissionWriteCurrentLimit(OuterLoopGains),
    CommissionArm(OuterLoopGains, Option<ArmMotorElectricalStep>),
    CommissionDisarm(SafeStateRestoreStep, u8),

    ForceSafeDisarm,
    Finished,
}

/// Owned, borrow-free, per-channel terminal restore driven one backend
/// operation at a time.
pub struct TerminalRestoreMachine {
    channel: u8,
    pwm_maxcnt: u16,
    cursor: RestoreCursor,
    terminal: OwnedTerminalData,
    engine_consumed: bool,
    #[cfg(test)]
    entered_single_op_arm_this_poll: bool,
}

impl TerminalRestoreMachine {
    /// Begin a terminal restore for one `StepResult`.
    ///
    /// # Panics
    ///
    /// Panics when `result` is not one of the terminal `StepResult` variants;
    /// non-terminal results are handled by the caller without a restore.
    pub fn start(result: StepResult, channel: u8, pwm_maxcnt: u16) -> Self {
        let (payload, cursor) = match result {
            StepResult::SelftestDone => (
                TerminalPayload::Selftest,
                RestoreCursor::SelftestRestoreGains(None),
            ),
            StepResult::InnerFailed(error) => (
                TerminalPayload::InnerFailed(error),
                RestoreCursor::InnerFailedSafeState(SafeStateRestoreStep::default()),
            ),
            StepResult::CalibrateDone(result) => (
                TerminalPayload::CalibrateDone(result),
                RestoreCursor::CalibrateRestoreGains(None),
            ),
            StepResult::CommissionDone(result) => (
                TerminalPayload::CommissionDone(result),
                RestoreCursor::CommissionClassify,
            ),
            StepResult::ReadyNow | StepResult::At(_) | StepResult::PhaseChanged(_) => {
                unreachable!("nonterminal step result cannot start a terminal restore")
            }
        };
        Self {
            channel,
            pwm_maxcnt,
            cursor,
            terminal: OwnedTerminalData::new(payload),
            engine_consumed: false,
            #[cfg(test)]
            entered_single_op_arm_this_poll: false,
        }
    }

    /// Begin a synthetic terminal restore for a channel whose engine is still stepping.
    ///
    /// Builds a placeholder payload for the engine kind and jumps to `ForceSafeDisarm`.
    pub fn start_cancelled(engine_kind: EngineKind, channel: u8, pwm_maxcnt: u16) -> Self {
        let payload = match engine_kind {
            EngineKind::Commission => TerminalPayload::CommissionDone(zero_commission_result()),
            EngineKind::Calibrate => TerminalPayload::CalibrateDone(zero_adc_cal_result()),
            EngineKind::Selftest => TerminalPayload::Selftest,
        };
        let mut terminal = OwnedTerminalData::new(payload);
        terminal.status_error = CommissionError::Cancelled;
        Self {
            channel,
            pwm_maxcnt,
            cursor: RestoreCursor::ForceSafeDisarm,
            terminal,
            engine_consumed: false,
            #[cfg(test)]
            entered_single_op_arm_this_poll: false,
        }
    }

    pub(crate) fn set_status_error(&mut self, status_error: CommissionError) {
        self.terminal.status_error = status_error;
    }

    #[cfg(test)]
    pub(crate) fn status_error(&self) -> CommissionError {
        self.terminal.status_error
    }

    /// Name of the cursor the next poll starts on.
    #[cfg(test)]
    pub(crate) fn cursor_kind(&self) -> &'static str {
        match self.cursor {
            RestoreCursor::SelftestRestoreGains(_) => "SelftestRestoreGains",
            RestoreCursor::InnerFailedSafeState(_) => "InnerFailedSafeState",
            RestoreCursor::InnerFailedRestoreGains(_) => "InnerFailedRestoreGains",
            RestoreCursor::CalibrateRestoreGains(_) => "CalibrateRestoreGains",
            RestoreCursor::CalibrateApplyFilters(_) => "CalibrateApplyFilters",
            RestoreCursor::CalibrateArm(_) => "CalibrateArm",
            RestoreCursor::CalibrateDisarm(..) => "CalibrateDisarm",
            RestoreCursor::CommissionClassify => "CommissionClassify",
            RestoreCursor::CommissionWriteCurrentLimit(_) => "CommissionWriteCurrentLimit",
            RestoreCursor::CommissionArm(..) => "CommissionArm",
            RestoreCursor::CommissionDisarm(..) => "CommissionDisarm",
            RestoreCursor::ForceSafeDisarm => "ForceSafeDisarm",
            RestoreCursor::Finished => "Finished",
        }
    }

    /// Return this machine's board-local TMC channel.
    pub const fn channel(&self) -> u8 {
        self.channel
    }

    /// Return whether the restore still has work left.
    pub const fn is_pending(&self) -> bool {
        !matches!(self.cursor, RestoreCursor::Finished)
    }

    #[cfg(test)]
    pub(crate) fn entered_single_op_arm_this_poll(&self) -> bool {
        self.entered_single_op_arm_this_poll
    }

    /// Advance the restore by at most one awaited backend operation.
    ///
    /// Returns [`RestoreStep::Done`] once the terminal outcome is ready.
    ///
    /// # Panics
    ///
    /// Panics when polled after it already reported a terminal.
    pub async fn poll_step<B: CommissioningBackend>(
        &mut self,
        engine: &mut Option<CommissioningEngine>,
        backend: &mut B,
        state: &mut DispatchState<'_>,
    ) -> RestoreStep {
        assert_eq!(
            self.channel, state.channel,
            "FATAL: terminal restore polled with another channel's dispatch state"
        );
        #[cfg(test)]
        {
            self.entered_single_op_arm_this_poll = false;
        }
        loop {
            match self.cursor {
                RestoreCursor::Finished => {
                    unreachable!("terminal restore polled after it reported its terminal")
                }

                RestoreCursor::SelftestRestoreGains(step) => {
                    let mut step = step.unwrap_or_else(|| {
                        state.tmc.commission_in_flight.store(false, Relaxed);
                        restore::CalibrateGainsRestoreStep::start(*state.stored_gains)
                    });
                    if let Some(result) = step.advance(backend, state.tmc).await {
                        if result.is_err() {
                            defmt::error!("SelftestDone: saved gain restore SPI failed");
                        }
                        let mut consumed = self.take_engine(engine);
                        let oid = consumed.oid();
                        let results = consumed.take_selftest_results();
                        let diagnostics = consumed.take_diagnostics();
                        return RestoreStep::Done(CommissionOutcome::Terminal {
                            reply: ReplyPayload::Selftest {
                                oid,
                                results,
                                diagnostics,
                                done_status: 0,
                            },
                            actions: PostActions::NONE,
                        });
                    }
                    self.cursor = RestoreCursor::SelftestRestoreGains(Some(step));
                    return RestoreStep::Pending;
                }

                RestoreCursor::InnerFailedSafeState(mut step) => {
                    if step.is_start() {
                        state.tmc.commission_in_flight.store(false, Relaxed);
                    }
                    if step.advance(backend).await {
                        self.cursor = RestoreCursor::InnerFailedSafeState(step);
                    } else {
                        self.cursor = RestoreCursor::InnerFailedRestoreGains(None);
                    }
                    return RestoreStep::Pending;
                }
                RestoreCursor::InnerFailedRestoreGains(step) => {
                    let kind = Self::engine_kind(engine.as_ref());
                    if matches!(kind, EngineKind::Selftest | EngineKind::Calibrate) {
                        let mut s = step.unwrap_or_else(|| {
                            restore::CalibrateGainsRestoreStep::start(*state.stored_gains)
                        });
                        if let Some(result) = s.advance(backend, state.tmc).await {
                            if result.is_err() {
                                defmt::error!("InnerFailed: saved gain restore SPI failed");
                            }
                        } else {
                            self.cursor = RestoreCursor::InnerFailedRestoreGains(Some(s));
                            return RestoreStep::Pending;
                        }
                    }
                    let TerminalPayload::InnerFailed(error) = self.terminal.payload.clone() else {
                        unreachable!("inner-failed cursor without an inner-failed payload")
                    };
                    let mut consumed = self.take_engine(engine);
                    let oid = consumed.oid();
                    let selftest_results = consumed.take_selftest_results();
                    let diagnostics = consumed.take_diagnostics();
                    let reply = match kind {
                        EngineKind::Calibrate => ReplyPayload::CalibrateResult {
                            oid,
                            status: super::calibration_status_from_commission_error(error),
                            result: zero_adc_cal_result(),
                            diagnostics,
                        },
                        EngineKind::Selftest => ReplyPayload::Selftest {
                            oid,
                            results: selftest_results,
                            diagnostics,
                            done_status: error.status_code(),
                        },
                        EngineKind::Commission => ReplyPayload::CommissionPhase {
                            oid,
                            phase: 0,
                            status: error.status_code(),
                            diagnostics,
                        },
                    };
                    return RestoreStep::Done(CommissionOutcome::Terminal {
                        reply,
                        actions: PostActions {
                            stop_trace: true,
                            stepper: StepperPostAction::None,
                        },
                    });
                }

                RestoreCursor::CalibrateRestoreGains(step) => {
                    let mut step = step.unwrap_or_else(|| {
                        state.tmc.motor_armed.store(false, Relaxed);
                        restore::CalibrateGainsRestoreStep::start(*state.stored_gains)
                    });
                    match step.advance(backend, state.tmc).await {
                        None => {
                            self.cursor = RestoreCursor::CalibrateRestoreGains(Some(step));
                        }
                        Some(Ok(())) => {
                            self.cursor = RestoreCursor::CalibrateApplyFilters(None);
                        }
                        Some(Err(kind)) => {
                            defmt::error!("CalibrateDone: saved gain restore SPI failed");
                            let status = match kind {
                                restore::GainsRestoreErrorKind::PiRepresentation => {
                                    crate::calibration::CalibrationError::ChipResetDetected
                                        .status_code()
                                }
                                restore::GainsRestoreErrorKind::Spi
                                | restore::GainsRestoreErrorKind::InvalidGains => {
                                    crate::calibration::CalibrationError::SpiError.status_code()
                                }
                            };
                            self.cursor = RestoreCursor::CalibrateDisarm(
                                SafeStateRestoreStep::default(),
                                status,
                            );
                        }
                    }
                    return RestoreStep::Pending;
                }
                RestoreCursor::CalibrateApplyFilters(step) => {
                    #[cfg(test)]
                    {
                        self.entered_single_op_arm_this_poll = true;
                    }
                    let mut step = step.unwrap_or_else(|| {
                        crate::tmc_control::filters::FilterCutoffsStep::from_stored(
                            state.tmc,
                            self.pwm_maxcnt,
                        )
                    });
                    match step.advance(backend).await {
                        None => {
                            self.cursor = RestoreCursor::CalibrateApplyFilters(Some(step));
                        }
                        Some(Ok(())) => {
                            self.cursor = RestoreCursor::CalibrateArm(None);
                        }
                        Some(Err(())) => {
                            defmt::error!("CalibrateDone: stored filter restore SPI failed");
                            self.cursor = RestoreCursor::CalibrateDisarm(
                                SafeStateRestoreStep::default(),
                                crate::calibration::CalibrationError::SpiError.status_code(),
                            );
                        }
                    }
                    return RestoreStep::Pending;
                }
                RestoreCursor::CalibrateArm(step) => {
                    #[cfg(test)]
                    {
                        self.entered_single_op_arm_this_poll = true;
                    }
                    *state.calibrated = true;
                    let mut step = step.unwrap_or_else(ArmMotorElectricalStep::start);
                    match step.advance(backend, state).await {
                        None => {
                            self.cursor = RestoreCursor::CalibrateArm(Some(step));
                        }
                        Some(Ok(())) => {
                            let TerminalPayload::CalibrateDone(cal_result) =
                                self.terminal.payload.clone()
                            else {
                                unreachable!("calibrate cursor without a calibrate payload")
                            };
                            state.tmc.commission_in_flight.store(false, Relaxed);
                            let consumed = self.take_engine(engine);
                            return RestoreStep::Done(CommissionOutcome::Terminal {
                                reply: ReplyPayload::CalibrateResult {
                                    oid: consumed.oid(),
                                    status: 0,
                                    result: cal_result,
                                    diagnostics: crate::selftest::CommissionDiagnostics::default(),
                                },
                                actions: PostActions {
                                    stop_trace: false,
                                    stepper: StepperPostAction::ArmPreservePosition,
                                },
                            });
                        }
                        Some(Err(error)) => {
                            defmt::error!("CalibrateDone: arm sentinel verify failed: {}", error);
                            let status = match error {
                                CommissionError::ChipResetDetected => {
                                    crate::calibration::CalibrationError::ChipResetDetected
                                        .status_code()
                                }
                                CommissionError::FaultInterlock => {
                                    crate::calibration::CalibrationError::FaultInterlock
                                        .status_code()
                                }
                                CommissionError::InvalidCurrentLimit => {
                                    crate::calibration::CalibrationError::ConfigFault.status_code()
                                }
                                CommissionError::SafeStateIncomplete => {
                                    crate::calibration::CalibrationError::SafeStateIncomplete
                                        .status_code()
                                }
                                _ => crate::calibration::CalibrationError::SpiError.status_code(),
                            };
                            self.cursor = RestoreCursor::CalibrateDisarm(
                                SafeStateRestoreStep::default(),
                                status,
                            );
                        }
                    }
                    return RestoreStep::Pending;
                }
                RestoreCursor::CalibrateDisarm(mut step, status) => {
                    if poll_disarm_motor(&mut step, backend, state).await {
                        self.cursor = RestoreCursor::CalibrateDisarm(step, status);
                        return RestoreStep::Pending;
                    }
                    state.tmc.commission_in_flight.store(false, Relaxed);
                    let consumed = self.take_engine(engine);
                    return RestoreStep::Done(CommissionOutcome::Terminal {
                        reply: ReplyPayload::CalibrateResult {
                            oid: consumed.oid(),
                            status,
                            result: zero_adc_cal_result(),
                            diagnostics: crate::selftest::CommissionDiagnostics::default(),
                        },
                        actions: PostActions {
                            stop_trace: false,
                            stepper: StepperPostAction::Stop,
                        },
                    });
                }

                RestoreCursor::CommissionClassify => {
                    let TerminalPayload::CommissionDone(commission_result) =
                        self.terminal.payload.clone()
                    else {
                        unreachable!("commission cursor without a commission payload")
                    };
                    let status = commission_status_code(commission_result.inner.status);
                    if matches!(
                        commission_result.inner.status,
                        crate::commissioning::run_types::CommissionStatus::Failed(_)
                    ) {
                        state.tmc.motor_armed.store(false, Relaxed);
                        *state.calibrated = false;
                        *state.motor_enabled = false;
                        state.tmc.commission_in_flight.store(false, Relaxed);
                        let consumed = self.take_engine(engine);
                        let oid = consumed.oid();
                        defmt::error!("foci_commission failed: oid={} status={}", oid, status);
                        return RestoreStep::Done(CommissionOutcome::Terminal {
                            reply: ReplyPayload::CommissionResult {
                                oid,
                                status,
                                result: commission_result,
                            },
                            actions: PostActions {
                                stop_trace: true,
                                stepper: StepperPostAction::Stop,
                            },
                        });
                    }

                    match validate_outer_gains(
                        commission_result.position_p,
                        commission_result.position_i,
                        commission_result.velocity_p,
                        commission_result.velocity_i,
                    ) {
                        Ok(gains) => {
                            self.cursor = RestoreCursor::CommissionWriteCurrentLimit(gains);
                        }
                        Err(_) => {
                            self.cursor = RestoreCursor::CommissionDisarm(
                                SafeStateRestoreStep::default(),
                                CommissionError::CurrentValidationFailed.status_code(),
                            );
                        }
                    }
                }
                RestoreCursor::CommissionWriteCurrentLimit(gains) => {
                    if backend
                        .write_register(
                            foci_tmc4671::registers::PID_TORQUE_FLUX_LIMITS,
                            crate::tmc_control::current_limit::operational_limit_register(
                                state.tmc,
                            ),
                        )
                        .await
                        .is_err()
                    {
                        defmt::error!("CommissionDone: current-limit restore SPI failed");
                        self.cursor = RestoreCursor::CommissionDisarm(
                            SafeStateRestoreStep::default(),
                            CommissionError::Spi.status_code(),
                        );
                    } else {
                        self.cursor = RestoreCursor::CommissionArm(gains, None);
                    }
                    return RestoreStep::Pending;
                }
                RestoreCursor::CommissionArm(outer_gains, step) => {
                    #[cfg(test)]
                    {
                        self.entered_single_op_arm_this_poll = true;
                    }
                    *state.calibrated = true;
                    let mut step = step.unwrap_or_else(ArmMotorElectricalStep::start);
                    match step.advance(backend, state).await {
                        None => {
                            self.cursor = RestoreCursor::CommissionArm(outer_gains, Some(step));
                        }
                        Some(Err(error)) => {
                            defmt::error!("CommissionDone: arm sentinel verify failed: {}", error);
                            self.cursor = RestoreCursor::CommissionDisarm(
                                SafeStateRestoreStep::default(),
                                error.status_code(),
                            );
                        }
                        Some(Ok(())) => {
                            let TerminalPayload::CommissionDone(commission_result) =
                                self.terminal.payload.clone()
                            else {
                                unreachable!("commission cursor without a commission payload")
                            };
                            let inner = &commission_result.inner;
                            *state.stored_gains = Some(crate::pid::InnerLoopGains {
                                flux_p: foci_tmc4671::pid::PidPGain::new(inner.flux_p)
                                    .expect("commissioned flux P must be valid"),
                                flux_i: foci_tmc4671::pid::PidIGain::new(inner.flux_i)
                                    .expect("commissioned flux I must be valid"),
                                torque_p: foci_tmc4671::pid::PidPGain::new(inner.torque_p)
                                    .expect("commissioned torque P must be valid"),
                                torque_i: foci_tmc4671::pid::PidIGain::new(inner.torque_i)
                                    .expect("commissioned torque I must be valid"),
                            });
                            state.tmc.store_outer_gains(outer_gains, Relaxed);
                            state
                                .tmc
                                .velocity_limit_cfg
                                .store(commission_result.velocity_limit, Relaxed);
                            state.tmc.commission_in_flight.store(false, Relaxed);

                            let status = commission_status_code(inner.status);
                            let consumed = self.take_engine(engine);
                            let oid = consumed.oid();
                            defmt::info!("foci_commission complete: oid={} status={}", oid, status);
                            return RestoreStep::Done(CommissionOutcome::Terminal {
                                reply: ReplyPayload::CommissionResult {
                                    oid,
                                    status,
                                    result: commission_result,
                                },
                                actions: PostActions {
                                    stop_trace: true,
                                    stepper: StepperPostAction::ArmPreservePosition,
                                },
                            });
                        }
                    }
                    return RestoreStep::Pending;
                }
                RestoreCursor::CommissionDisarm(mut step, status) => {
                    if poll_disarm_motor(&mut step, backend, state).await {
                        self.cursor = RestoreCursor::CommissionDisarm(step, status);
                        return RestoreStep::Pending;
                    }
                    let TerminalPayload::CommissionDone(commission_result) =
                        self.terminal.payload.clone()
                    else {
                        unreachable!("commission cursor without a commission payload")
                    };
                    state.tmc.commission_in_flight.store(false, Relaxed);
                    let consumed = self.take_engine(engine);
                    return RestoreStep::Done(CommissionOutcome::Terminal {
                        reply: ReplyPayload::CommissionResult {
                            oid: consumed.oid(),
                            status,
                            result: commission_result,
                        },
                        actions: PostActions {
                            stop_trace: true,
                            stepper: StepperPostAction::Stop,
                        },
                    });
                }

                RestoreCursor::ForceSafeDisarm => {
                    crate::tmc_control::lifecycle::disarm_motor(backend, state).await;
                    state.tmc.commission_in_flight.store(false, Relaxed);
                    let status_error = self.terminal.status_error;
                    let consumed = self.take_engine(engine);
                    return RestoreStep::Done(CommissionOutcome::Terminal {
                        reply: self.cancelled_reply(consumed.oid(), status_error),
                        actions: PostActions {
                            stop_trace: true,
                            stepper: StepperPostAction::Stop,
                        },
                    });
                }
            }
        }
    }

    /// Run the remaining mandatory disarm/safe-state steps and consume the
    /// machine, discarding whatever restore progress was in flight.
    ///
    /// Always de-energizes through [`crate::tmc_control::lifecycle::disarm_motor`].
    pub async fn force_safe_terminal<B: CommissioningBackend>(
        &mut self,
        engine: &mut Option<CommissioningEngine>,
        backend: &mut B,
        state: &mut DispatchState<'_>,
    ) -> CommissionOutcome {
        self.cursor = RestoreCursor::ForceSafeDisarm;
        match self.poll_step(engine, backend, state).await {
            RestoreStep::Done(outcome) => outcome,
            RestoreStep::Pending => {
                unreachable!("forced safe terminal must complete in one step")
            }
        }
    }

    fn engine_kind(engine: Option<&CommissioningEngine>) -> EngineKind {
        engine
            .expect("engine slot None during terminal restore")
            .kind()
    }

    fn take_engine(&mut self, engine: &mut Option<CommissioningEngine>) -> CommissioningEngine {
        self.engine_consumed = true;
        self.cursor = RestoreCursor::Finished;
        engine
            .take()
            .expect("engine slot None at terminal restore completion")
    }

    #[inline(never)]
    fn cancelled_reply(&self, oid: u8, status_error: CommissionError) -> ReplyPayload {
        let status = status_error.status_code();
        match self.terminal.payload.clone() {
            TerminalPayload::Selftest => ReplyPayload::Selftest {
                oid,
                results: crate::selftest::SelftestResults::default(),
                diagnostics: crate::selftest::CommissionDiagnostics::default(),
                done_status: status,
            },
            TerminalPayload::InnerFailed(_) | TerminalPayload::CalibrateDone(_) => {
                ReplyPayload::CalibrateResult {
                    oid,
                    status: super::calibration_status_from_commission_error(status_error),
                    result: zero_adc_cal_result(),
                    diagnostics: crate::selftest::CommissionDiagnostics::default(),
                }
            }
            TerminalPayload::CommissionDone(result) => ReplyPayload::CommissionResult {
                oid,
                status,
                result,
            },
        }
    }
}

fn commission_status_code(status: crate::commissioning::run_types::CommissionStatus) -> u8 {
    match status {
        crate::commissioning::run_types::CommissionStatus::Accepted => 0,
        crate::commissioning::run_types::CommissionStatus::AcceptedWithWarnings => 1,
        crate::commissioning::run_types::CommissionStatus::InnerOnly => 2,
        crate::commissioning::run_types::CommissionStatus::Failed(error) => error.status_code(),
    }
}

async fn poll_disarm_motor<B: CommissioningBackend>(
    step: &mut SafeStateRestoreStep,
    backend: &mut B,
    state: &mut DispatchState<'_>,
) -> bool {
    if step.is_start() {
        state.tmc.motor_armed.store(false, Relaxed);
        backend.record_lifecycle(LifecycleFlag::MotorArmed, false);
    }
    let more = step.advance(backend).await;
    if !more {
        let failed_writes = step.report().failed_writes;
        if failed_writes > 0 {
            defmt::error!(
                "safe-state restore had {=u8} verified-write failures after retries",
                failed_writes
            );
        }
        state.tmc.clear_velocity_clamp_latch();
        *state.calibrated = false;
        *state.motor_enabled = false;
        backend.record_lifecycle(LifecycleFlag::MotorEnabled, false);
    }
    more
}

#[cfg(test)]
mod poll_disarm_motor_tests {
    use super::*;
    use crate::commission_dispatch::test_support::{MockBackend, dispatch_state};
    use foci_firmware_macros::fixture_test;

    #[fixture_test]
    async fn poll_disarm_motor_matches_disarm_motor_when_driven_to_completion() {
        let mut oracle_backend = MockBackend::new();
        let mut oracle_calibrated = true;
        let mut oracle_motor_enabled = true;
        let mut oracle_gains = None;
        let mut oracle_state = dispatch_state(
            &mut oracle_calibrated,
            &mut oracle_motor_enabled,
            &mut oracle_gains,
        );
        crate::tmc_control::lifecycle::disarm_motor(&mut oracle_backend, &mut oracle_state).await;

        let mut backend = MockBackend::new();
        let mut calibrated = true;
        let mut motor_enabled = true;
        let mut gains = None;
        let mut state = dispatch_state(&mut calibrated, &mut motor_enabled, &mut gains);
        let mut step = SafeStateRestoreStep::default();
        let mut polls = 0u32;
        loop {
            assert!(polls < 32, "poll_disarm_motor did not terminate");
            let more = poll_disarm_motor(&mut step, &mut backend, &mut state).await;
            polls += 1;
            if !more {
                break;
            }
        }

        assert_eq!(backend.spi_log, oracle_backend.spi_log);
        assert_eq!(calibrated, oracle_calibrated);
        assert_eq!(motor_enabled, oracle_motor_enabled);
    }
}
