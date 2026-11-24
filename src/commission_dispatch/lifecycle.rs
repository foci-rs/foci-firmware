//! Motor arm and disarm helpers for terminal TMC control paths.

use crate::commission_dispatch::DispatchState;
use crate::commissioning::lifecycle::{ClosedLoopHoldSettleStep, LifecycleFlag};
use crate::commissioning::types::CommissioningBackend;

/// Mark the motor electrically energized after verified calibration.
///
/// Drains pending configuration, verifies the calibration sentinel, zeroes
/// `PID_TORQUE_FLUX_OFFSET`, rewrites `PID_TORQUE_FLUX_LIMITS` with the operational limit,
/// then raises the enable pin, sets `state.motor_enabled`, and writes and verifies the standing
/// flux hold in `PID_TORQUE_FLUX_TARGET`. Does not arm stepping; see [`arm_motor_for_steps`].
///
/// # Panics
///
/// Panics if `state.calibrated` is false.
///
/// # Errors
///
/// Returns [`crate::commissioning::run_types::CommissionError::SafeStateIncomplete`] if the
/// most recent safe-state restore pass had unresolved write failures.
/// Returns [`crate::commissioning::run_types::CommissionError::ChipResetDetected`] if the
/// sentinel is inactive or does not match the TMC4671 readback.
/// Returns [`crate::commissioning::run_types::CommissionError::InvalidCurrentLimit`] if the
/// stored run-current limit is zero (unconfigured).
/// Returns [`crate::commissioning::run_types::CommissionError::Spi`] if the pending-config
/// drain fails (the failed item is named in the log), if the torque-flux
/// offset clear or limit rewrite fails, if configuration was recorded after the drain, or if
/// the standing flux target write or its readback fails after the enable pin is up.
/// Returns [`crate::commissioning::run_types::CommissionError::FaultInterlock`] if the fault
/// interlock is tripped when the enable pin would be raised or after the flux target is written.
///
/// An error from the last two steps returns with the enable pin already up. Callers answer any
/// arm error with [`disarm_motor`], which lowers the pin and writes the flux target to zero.
pub async fn arm_motor_electrical<B: CommissioningBackend>(
    backend: &mut B,
    state: &mut DispatchState<'_>,
) -> Result<(), crate::commissioning::run_types::CommissionError> {
    let mut step = ArmMotorElectricalStep::start();
    loop {
        if let Some(result) = step.advance(backend, state).await {
            return result;
        }
    }
}

/// Arm the stepper for step-timer processing.
///
/// Asserts `state.motor_enabled` (set only by `arm_motor_electrical`);
/// stores the channel motor-armed flag. Caller is responsible for any
/// prerequisite state (e.g. zeroing the stepper channel position) before
/// invoking. Always-on assert.
pub fn arm_motor_for_steps(state: &mut DispatchState<'_>) {
    assert!(
        *state.motor_enabled,
        "FATAL: arm_motor_for_steps called with motor_enabled=false"
    );
    state
        .tmc
        .arming
        .motor_armed
        .store(true, core::sync::atomic::Ordering::Relaxed);
}

/// De-energize the motor and clear all armed/enabled state.
///
/// Runs the safe-state restore, then clears the motor-armed, calibrated, and enabled state and
/// the velocity feedforward clamp. Idempotent. Stopping the stepper queue stays board-side.
pub async fn disarm_motor<B: CommissioningBackend>(backend: &mut B, state: &mut DispatchState<'_>) {
    state
        .tmc
        .arming
        .motor_armed
        .store(false, core::sync::atomic::Ordering::Relaxed);
    backend.record_lifecycle(LifecycleFlag::MotorArmed, false);
    crate::tmc_safe_state::restore_safe_state_via_backend(backend).await;
    state.tmc.feedforward.clear_velocity_clamp_latch();
    *state.calibrated = false;
    *state.motor_enabled = false;
    backend.record_lifecycle(LifecycleFlag::MotorEnabled, false);
}

#[derive(Clone, Copy)]
pub(crate) enum ArmMotorElectricalStep {
    Drain,
    VerifySentinelReadback,
    VerifyPiRepresentation(
        crate::commission_dispatch::pi_representation::PiRepresentationVerifyStep,
    ),
    ClearTorqueOffset,
    WriteCurrentLimit,
    Settle(ClosedLoopHoldSettleStep),
    /// Runs after the enable pin is up. A failure here returns the arm error with the stage
    /// energized and the hold unconfirmed, and every production caller answers an arm error with
    /// `disarm_motor`, which lowers the pin and clears the target.
    WriteIdleFlux,
    /// Carries the register value just written so the readback can compare against it.
    VerifyIdleFlux(u32),
    FinalizeEnable,
}

impl ArmMotorElectricalStep {
    pub(crate) const fn start() -> Self {
        Self::Drain
    }

    pub(crate) async fn advance<B: CommissioningBackend>(
        &mut self,
        backend: &mut B,
        state: &mut DispatchState<'_>,
    ) -> Option<Result<(), crate::commissioning::run_types::CommissionError>> {
        use crate::commissioning::run_types::CommissionError;
        use core::sync::atomic::Ordering::Relaxed;

        match self {
            Self::Drain => {
                assert!(
                    *state.calibrated,
                    "FATAL: arm_motor_electrical called with calibrated=false; \
                     SPI restore must precede arm"
                );
                state.tmc.homing.stall_latched.store(false, Relaxed);
                state.tmc.homing.homing_clamp_active.store(false, Relaxed);
                if state.tmc.arming.safe_state_last_pass_failed.load(Relaxed) {
                    defmt::error!(
                        "arm_motor_electrical: safe-state cleanup incomplete, refusing arm"
                    );
                    return Some(Err(CommissionError::SafeStateIncomplete));
                }
                if let Err(item) = backend
                    .drain_pending_config(crate::commissioning::pending_config::PendingConfigSink {
                        stored_inner_gains: state.stored_gains,
                    })
                    .await
                {
                    defmt::error!(
                        "arm_motor_electrical: pending config apply failed ({}), refusing arm",
                        item
                    );
                    return Some(Err(CommissionError::Spi));
                }
                *self = Self::VerifySentinelReadback;
                None
            }
            Self::VerifySentinelReadback => {
                use foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS;
                let expected = state.tmc.arming.motor_sentinel.load(Relaxed);
                if expected == 0 {
                    defmt::error!("arm_motor_electrical: missing MOTOR_TYPE sentinel");
                    return Some(Err(CommissionError::ChipResetDetected));
                }
                if backend
                    .read_register_verified(MOTOR_TYPE_N_POLE_PAIRS, expected)
                    .await
                    .is_err()
                {
                    return Some(Err(CommissionError::ChipResetDetected));
                }
                *self = Self::VerifyPiRepresentation(
                    crate::commission_dispatch::pi_representation::PiRepresentationVerifyStep::start(),
                );
                None
            }
            Self::VerifyPiRepresentation(step) => match step.advance(backend, state.tmc).await {
                None => None,
                Some(Ok(())) => {
                    state.tmc.arming.safe_state_incomplete.store(false, Relaxed);
                    *self = Self::ClearTorqueOffset;
                    None
                }
                Some(Err(_)) => Some(Err(CommissionError::ChipResetDetected)),
            },
            Self::ClearTorqueOffset => {
                if backend
                    .write_register(foci_tmc4671::registers::PID_TORQUE_FLUX_OFFSET, 0)
                    .await
                    .is_err()
                {
                    return Some(Err(CommissionError::Spi));
                }
                *self = Self::WriteCurrentLimit;
                None
            }
            Self::WriteCurrentLimit => {
                let run_limit = state.tmc.limits.load_current_limit(Relaxed);
                if run_limit.raw() == 0 {
                    defmt::error!("arm_motor_electrical: no run current configured");
                    return Some(Err(CommissionError::InvalidCurrentLimit));
                }
                if backend
                    .write_torque_flux_limit(
                        crate::commissioning::current_limit::LimitWrite::operational(state.tmc),
                    )
                    .await
                    .is_err()
                {
                    return Some(Err(CommissionError::Spi));
                }
                *self = Self::Settle(ClosedLoopHoldSettleStep::start());
                None
            }
            Self::Settle(settle) => match settle.advance(backend).await {
                None => None,
                Some(Ok(())) => {
                    *self = Self::FinalizeEnable;
                    None
                }
                Some(Err(error)) => Some(Err(error)),
            },
            Self::WriteIdleFlux => {
                let target = idle_flux_target(state.tmc, backend.tmc_config());
                if backend
                    .write_register(foci_tmc4671::registers::PID_TORQUE_FLUX_TARGET, target)
                    .await
                    .is_err()
                {
                    return Some(Err(CommissionError::Spi));
                }
                *self = Self::VerifyIdleFlux(target);
                None
            }
            Self::VerifyIdleFlux(target) => {
                if backend
                    .read_register_verified(
                        foci_tmc4671::registers::PID_TORQUE_FLUX_TARGET,
                        *target,
                    )
                    .await
                    .is_err()
                {
                    return Some(Err(CommissionError::Spi));
                }
                // The interlock was last read before the pin rose, and the write and readback
                // above yielded. A fault latched in between must not end in a successful arm.
                if backend.interlock_tripped() {
                    return Some(Err(CommissionError::FaultInterlock));
                }
                Some(Ok(()))
            }
            Self::FinalizeEnable => {
                if backend.interlock_tripped() {
                    return Some(Err(CommissionError::FaultInterlock));
                }
                if !enable_unless_config_pending(backend, state.tmc) {
                    defmt::error!(
                        "arm_motor_electrical: configuration recorded after the drain, refusing arm"
                    );
                    return Some(Err(CommissionError::Spi));
                }
                *state.motor_enabled = true;
                backend.record_lifecycle(LifecycleFlag::MotorEnabled, true);
                *self = Self::WriteIdleFlux;
                None
            }
        }
    }
}

/// Standing flux target for the arm step, in `PID_TORQUE_FLUX_TARGET` layout (torque field zero,
/// flux counts in the low half).
///
/// Converts the stored RMS milliamps to counts like the run-current limit and clamps the result to
/// `offset_headroom` of the committed limit, which is also what acceleration feedforward leaves of
/// the operational limit when it reserves headroom. A value too large for the register uses the
/// cap. A board scale that cannot convert gives zero, so a broken board profile never fails the
/// arm.
fn idle_flux_target(
    tmc: &crate::state::tmc::TmcChannelState,
    config: &crate::config::TmcConfig,
) -> u32 {
    use crate::commissioning::current_limit::{
        CurrentLimitConversionError, current_limit_from_run_ma, offset_headroom,
    };
    use core::sync::atomic::Ordering::Relaxed;

    let cap = u32::from(offset_headroom(tmc.limits.load_current_limit(Relaxed)));
    let requested_ma = tmc.host_config.idle_flux_ma_cfg.load(Relaxed);
    let requested = match current_limit_from_run_ma(requested_ma, config.current_scale_ma_per_lsb) {
        Ok(counts) => Some(counts.register_value()),
        Err(CurrentLimitConversionError::OutOfRange) => None,
        Err(_) => {
            defmt::error!("arm_motor_electrical: idle flux conversion failed, hold disabled");
            return 0;
        }
    };
    match requested {
        Some(counts) if counts <= cap => counts,
        _ => {
            defmt::warn!(
                "arm_motor_electrical: idle flux hold reduced to the cap of {} counts",
                cap
            );
            cap
        }
    }
}

/// Raise the enable pin unless configuration was recorded after the pending-config drain.
///
/// The check and the pin write run in one critical section so a higher-priority config handler
/// cannot record a bit between them. The section is synchronous, so no await can open that
/// window. Returns `false` without touching the pin when a bit is pending.
fn enable_unless_config_pending<B: CommissioningBackend>(
    backend: &mut B,
    tmc: &crate::state::tmc::TmcChannelState,
) -> bool {
    critical_section::with(|_| {
        if tmc.host_config.pending_bits() != 0 {
            return false;
        }
        backend.set_enable_pin(true);
        true
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commission_dispatch::test_support::{
        MockBackend, SpiOp, dispatch_state, fresh_state_locals,
    };
    use crate::commissioning::lifecycle::settle_closed_loop_hold_before_enable;
    use crate::commissioning::pending_config::PendingConfigItem;
    use crate::tmc_register_values::MOTION_POSITION_ADVANCED_PI;
    use foci_firmware_macros::fixture_test;

    fn tmc_state() -> &'static crate::state::tmc::TmcChannelState {
        crate::state::tmc::tmc_channel0()
    }

    #[test]
    #[should_panic(expected = "calibrated=false")]
    fn arm_motor_electrical_panics_when_uncalibrated() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            let (mut cal, mut en, mut gains) = fresh_state_locals();
            let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
            let _ = arm_motor_electrical(&mut backend, &mut state).await;
        });
    }

    #[test]
    #[should_panic(expected = "motor_enabled=false")]
    fn arm_motor_for_steps_panics_when_motor_disabled() {
        let (mut cal, mut en, mut gains) = fresh_state_locals();
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        arm_motor_for_steps(&mut state);
    }

    #[fixture_test]
    async fn arm_then_disarm_returns_to_baseline() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        arm_motor_electrical(&mut backend, &mut state)
            .await
            .expect("sentinel should match");
        arm_motor_for_steps(&mut state);
        assert!(backend.enable_pin);
        assert!(tmc_state().arming.motor_armed.load(Ordering::Relaxed));
        disarm_motor(&mut backend, &mut state).await;
        assert!(!backend.enable_pin);
        assert!(!*state.calibrated);
        assert!(!*state.motor_enabled);
        assert!(!tmc_state().arming.motor_armed.load(Ordering::Relaxed));
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_drains_pending_config_before_energizing() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        tmc_state()
            .host_config
            .set_pending_for_test(crate::state::tmc::PENDING_CURRENT);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;

        arm_motor_electrical(&mut backend, &mut state)
            .await
            .expect("a clean drain and matching sentinel should arm");

        let drained = backend
            .spi_log
            .iter()
            .position(|op| *op == SpiOp::DrainPendingConfig)
            .expect("arming must drain recorded configuration");
        let energized = backend
            .spi_log
            .iter()
            .position(|op| *op == SpiOp::EnablePin(true))
            .expect("a successful arm must assert the enable pin");
        assert!(
            drained < energized,
            "recorded configuration must reach the chip before it is energized"
        );
    }

    #[fixture_test]
    async fn arm_motor_electrical_refuses_when_config_is_recorded_while_it_drains() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        backend.pending_config_set_during_drain = crate::state::tmc::PENDING_FILTERS;

        let result = arm_motor_electrical(&mut backend, &mut state).await;

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::Spi)
        );
        assert!(
            !backend.enable_pin,
            "must not energize against configuration recorded after the drain"
        );
        assert!(!*state.motor_enabled);
        assert_eq!(
            tmc_state().host_config.pending_bits(),
            crate::state::tmc::PENDING_FILTERS,
            "the late bit stays pending for the next control tick to drain"
        );

        tmc_state().host_config.set_pending_for_test(0);
    }

    #[fixture_test]
    async fn arm_motor_electrical_refuses_when_config_lands_just_before_the_enable_pin() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        backend.pending_config_set_at_interlock_check = crate::state::tmc::PENDING_CURRENT;

        let result = arm_motor_electrical(&mut backend, &mut state).await;

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::Spi)
        );
        assert!(
            !backend.enable_pin,
            "the pending check must sit after every awaiting step, not just after the drain"
        );
        assert!(!*state.motor_enabled);

        tmc_state().host_config.set_pending_for_test(0);
    }

    #[fixture_test]
    async fn arm_motor_electrical_refuses_when_the_pending_config_drain_fails() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        tmc_state()
            .host_config
            .set_pending_for_test(crate::state::tmc::PENDING_CURRENT);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        backend.pending_config_result = Err(PendingConfigItem::Current);
        backend.spi_log.clear();

        let result = arm_motor_electrical(&mut backend, &mut state).await;

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::Spi)
        );
        assert!(
            !backend.enable_pin,
            "must not energize while recorded configuration is unwritten"
        );
        assert!(!*state.motor_enabled);
        assert_eq!(
            backend.spi_log.as_slice(),
            &[SpiOp::DrainPendingConfig],
            "a failed drain must return before the sentinel verify touches the chip"
        );
    }

    #[fixture_test]
    async fn arm_motor_electrical_refuses_when_last_safe_state_pass_failed() {
        use core::sync::atomic::Ordering;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        tmc_state()
            .arming
            .safe_state_last_pass_failed
            .store(true, Ordering::Relaxed);
        let spi_log_len_before = backend.spi_log.len();

        let result = arm_motor_electrical(&mut backend, &mut state).await;

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::SafeStateIncomplete)
        );
        assert_eq!(
            backend.spi_log.len(),
            spi_log_len_before,
            "must not touch the chip at all while the last restore pass failed"
        );
        assert!(
            !backend.enable_pin,
            "must not enable while the last restore pass failed"
        );
        assert!(!*state.motor_enabled);

        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
        tmc_state()
            .arming
            .safe_state_last_pass_failed
            .store(false, Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_clears_incomplete_latch_only_after_sentinel_succeeds() {
        use core::sync::atomic::Ordering;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        tmc_state()
            .arming
            .safe_state_last_pass_failed
            .store(false, Ordering::Relaxed);
        tmc_state()
            .arming
            .safe_state_incomplete
            .store(true, Ordering::Relaxed);

        backend.read_override = Some((
            foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS.addr(),
            0x0002_0032 ^ 1,
        ));
        let mismatched = arm_motor_electrical(&mut backend, &mut state).await;
        assert_eq!(
            mismatched,
            Err(crate::commissioning::run_types::CommissionError::ChipResetDetected)
        );
        assert!(
            tmc_state()
                .arming
                .safe_state_incomplete
                .load(Ordering::Relaxed),
            "a failed sentinel check must not clear the compound latch"
        );
        backend.read_override = None;

        tmc_state().limits.store_current_limit(
            foci_tmc4671::current_limit::PidTorqueFluxLimit::new(0x1234).unwrap(),
            Ordering::Relaxed,
        );
        arm_motor_electrical(&mut backend, &mut state)
            .await
            .expect("sentinel should match once the override is removed");
        assert!(
            !tmc_state()
                .arming
                .safe_state_incomplete
                .load(Ordering::Relaxed),
            "a successful sentinel pass must clear the compound latch"
        );

        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
        tmc_state()
            .arming
            .safe_state_incomplete
            .store(false, Ordering::Relaxed);
        tmc_state().limits.store_current_limit(
            foci_tmc4671::current_limit::PidTorqueFluxLimit::ZERO,
            Ordering::Relaxed,
        );
        *state.motor_enabled = false;
    }

    #[fixture_test]
    async fn disarm_motor_clears_latched_velocity_clamp() {
        let mut backend = MockBackend::new();
        let (mut cal, mut en, mut gains) = fresh_state_locals();
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state().feedforward.record_velocity_clamp_engagement();
        assert!(tmc_state().feedforward.velocity_clamp_latched());

        disarm_motor(&mut backend, &mut state).await;

        assert!(!tmc_state().feedforward.velocity_clamp_latched());
        assert_eq!(tmc_state().feedforward.velocity_clamp_count(), 0);
    }

    #[fixture_test]
    async fn arm_motor_success_path() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        arm_motor_electrical(&mut backend, &mut state)
            .await
            .expect("sentinel should match");
        assert!(backend.enable_pin);
        assert!(*state.motor_enabled);
        assert!(!tmc_state().arming.motor_armed.load(Ordering::Relaxed));
        arm_motor_for_steps(&mut state);
        assert!(tmc_state().arming.motor_armed.load(Ordering::Relaxed));
        tmc_state()
            .arming
            .motor_armed
            .store(false, Ordering::Relaxed);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_refuses_when_sentinel_mismatches() {
        let mut backend = MockBackend::new();
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, core::sync::atomic::Ordering::Relaxed);
        backend.read_override = Some((foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS.addr(), 0));
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        let result = arm_motor_electrical(&mut backend, &mut state).await;
        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::ChipResetDetected)
        );
        assert!(
            !backend.enable_pin,
            "enable pin must remain low on mismatch"
        );
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, core::sync::atomic::Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_refuses_when_pi_representation_mismatches() {
        let mut backend = MockBackend::new();
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, core::sync::atomic::Ordering::Relaxed);
        tmc_state().arming.mark_pi_representation_established();
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        backend.read_override = Some((
            foci_tmc4671::registers::CONFIG_ADVANCED_PI_REPRESENT
                .data
                .addr(),
            0,
        ));
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);

        let result = arm_motor_electrical(&mut backend, &mut state).await;

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::ChipResetDetected)
        );
        assert!(!backend.enable_pin);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, core::sync::atomic::Ordering::Relaxed);
        tmc_state().arming.clear_pi_representation_established();
    }

    #[fixture_test]
    async fn arm_motor_electrical_succeeds_when_sentinel_matches() {
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, core::sync::atomic::Ordering::Relaxed);
        let run_limit = PidTorqueFluxLimit::new(0x1234).unwrap();
        tmc_state()
            .limits
            .store_current_limit(run_limit, core::sync::atomic::Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        backend.spi_log.clear();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        let result = arm_motor_electrical(&mut backend, &mut state).await;
        assert_eq!(result, Ok(()));
        assert!(backend.enable_pin);
        let torque_limit_write_index = backend
            .spi_log
            .iter()
            .position(|op| {
                matches!(
                    op,
                    crate::commission_dispatch::test_support::SpiOp::Write(addr, value)
                        if *addr == foci_tmc4671::registers::PID_TORQUE_FLUX_LIMITS.addr()
                            && *value == run_limit.register_value()
                )
            })
            .expect("arm should rewrite PID_TORQUE_FLUX_LIMITS from the stored run-current limit");
        let enable_index = backend
            .spi_log
            .iter()
            .position(|op| {
                matches!(
                    op,
                    crate::commission_dispatch::test_support::SpiOp::EnablePin(true)
                )
            })
            .expect("arm should assert enable");
        assert!(torque_limit_write_index < enable_index);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, core::sync::atomic::Ordering::Relaxed);
    }

    async fn arm_limit_writes(reserved: bool) -> std::vec::Vec<u32> {
        let mut backend = MockBackend::new();
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, core::sync::atomic::Ordering::Relaxed);
        tmc_state().limits.store_current_limit(
            crate::commission_dispatch::test_support::current_limit(2557),
            core::sync::atomic::Ordering::Relaxed,
        );
        tmc_state()
            .limits
            .set_offset_headroom_reserved(reserved, core::sync::atomic::Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        backend.spi_log.clear();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);

        assert_eq!(arm_motor_electrical(&mut backend, &mut state).await, Ok(()));

        backend
            .spi_log
            .iter()
            .filter_map(|op| match op {
                SpiOp::Write(addr, value)
                    if *addr == foci_tmc4671::registers::PID_TORQUE_FLUX_LIMITS.addr() =>
                {
                    Some(*value)
                }
                _ => None,
            })
            .collect()
    }

    #[fixture_test]
    async fn arm_writes_the_reserved_limit_while_the_reservation_is_set() {
        assert_eq!(arm_limit_writes(true).await, std::vec![2557 - 1278]);
    }

    #[fixture_test]
    async fn arm_writes_the_committed_limit_while_the_reservation_is_clear() {
        assert_eq!(arm_limit_writes(false).await, std::vec![2557]);
    }

    #[fixture_test]
    async fn arm_motor_electrical_clears_stale_stall_latch() {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        tmc_state().homing.stall_latched.store(true, Relaxed);
        tmc_state().homing.homing_clamp_active.store(true, Relaxed);
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);

        arm_motor_electrical(&mut backend, &mut state)
            .await
            .expect("sentinel and run current should be valid");

        assert!(!tmc_state().homing.stall_latched.load(Relaxed));
        assert!(!tmc_state().homing.homing_clamp_active.load(Relaxed));
        tmc_state().arming.motor_sentinel.store(0, Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_refuses_without_run_current() {
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, core::sync::atomic::Ordering::Relaxed);
        tmc_state().limits.store_current_limit(
            PidTorqueFluxLimit::ZERO,
            core::sync::atomic::Ordering::Relaxed,
        );
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);

        let result = arm_motor_electrical(&mut backend, &mut state).await;

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::InvalidCurrentLimit)
        );
        assert!(
            !backend.enable_pin,
            "enable pin must remain low without a configured run current"
        );
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, core::sync::atomic::Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_sets_hold_target_before_enable_in_position_mode() {
        use foci_tmc4671::registers::{
            MODE_RAMP_MODE_MOTION, MOTOR_TYPE_N_POLE_PAIRS, PID_POSITION_ACTUAL,
            PID_POSITION_TARGET, STATUS_FLAGS,
        };

        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, core::sync::atomic::Ordering::Relaxed);
        tmc_state().limits.store_current_limit(
            PidTorqueFluxLimit::new(0x1234).unwrap(),
            core::sync::atomic::Ordering::Relaxed,
        );
        let _ = backend
            .write_register(MOTOR_TYPE_N_POLE_PAIRS, 0x0002_0032)
            .await;
        let _ = backend
            .write_register(MODE_RAMP_MODE_MOTION, 0x8000_0003)
            .await;
        let _ = backend.write_register(PID_POSITION_TARGET, 0).await;
        let _ = backend.write_register(PID_POSITION_ACTUAL, 11).await;
        backend.spi_log.clear();

        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        let result = arm_motor_electrical(&mut backend, &mut state).await;

        assert_eq!(result, Ok(()));
        let enable_index = backend
            .spi_log
            .iter()
            .position(|op| {
                matches!(
                    op,
                    crate::commission_dispatch::test_support::SpiOp::EnablePin(true)
                )
            })
            .expect("arm should assert enable");
        let target_rewrite_index = backend
            .spi_log
            .iter()
            .position(|op| {
                matches!(
                    op,
                    crate::commission_dispatch::test_support::SpiOp::Write(addr, 11)
                        if *addr == PID_POSITION_ACTUAL.addr()
                )
            })
            .expect("arm should rewrite PID_POSITION_ACTUAL to observed actual");
        let status_clear_index = backend
            .spi_log
            .iter()
            .position(|op| {
                matches!(
                    op,
                    crate::commission_dispatch::test_support::SpiOp::Write(addr, 0)
                        if *addr == STATUS_FLAGS.addr()
                )
            })
            .expect("arm should clear STATUS_FLAGS");
        assert!(target_rewrite_index < enable_index);
        assert!(status_clear_index < enable_index);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, core::sync::atomic::Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_refuses_to_raise_the_enable_pin_when_the_interlock_is_tripped() {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;

        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        state.tmc.arming.motor_sentinel.store(0x0002_0032, Relaxed);
        state
            .tmc
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        backend.interlock_tripped = true;

        let result = arm_motor_electrical(&mut backend, &mut state).await;

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::FaultInterlock)
        );
        assert!(!backend.enable_pin);
        assert!(!*state.motor_enabled);

        state.tmc.arming.motor_sentinel.store(0, Relaxed);
    }

    #[fixture_test]
    async fn pre_arm_reset_does_not_clear_status_flags_when_the_interlock_is_tripped() {
        use foci_tmc4671::registers::{MODE_RAMP_MODE_MOTION, STATUS_FLAGS};

        let mut backend = MockBackend::new();
        backend
            .registers
            .insert(MODE_RAMP_MODE_MOTION.addr(), MOTION_POSITION_ADVANCED_PI)
            .unwrap();
        backend.interlock_tripped = true;

        let result = settle_closed_loop_hold_before_enable(&mut backend).await;

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::FaultInterlock)
        );
        assert!(
            !backend.spi_log.iter().any(|op| matches!(
                op,
                crate::commission_dispatch::test_support::SpiOp::Write(addr, _)
                    if *addr == STATUS_FLAGS.addr()
            )),
            "STATUS_FLAGS must not be written while the interlock is tripped"
        );
    }

    async fn arm_op_log(position_mode: bool) -> std::vec::Vec<SpiOp> {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;

        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        if position_mode {
            let _ = backend
                .write_register(
                    foci_tmc4671::registers::MODE_RAMP_MODE_MOTION,
                    MOTION_POSITION_ADVANCED_PI,
                )
                .await;
        }
        backend.spi_log.clear();

        arm_motor_electrical(&mut backend, &mut state)
            .await
            .expect("arm must succeed against a healthy mock backend");
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
        backend.spi_log
    }

    fn arm_prefix() -> [SpiOp; 7] {
        use foci_tmc4671::registers::{
            CONFIG_ADVANCED_PI_REPRESENT, PID_TORQUE_FLUX_LIMITS, PID_TORQUE_FLUX_OFFSET,
        };
        [
            SpiOp::DrainPendingConfig,
            SpiOp::Read,
            SpiOp::Write(
                CONFIG_ADVANCED_PI_REPRESENT.addr.addr(),
                u32::from(CONFIG_ADVANCED_PI_REPRESENT.sub_addr),
            ),
            SpiOp::Read,
            SpiOp::Write(PID_TORQUE_FLUX_OFFSET.addr(), 0),
            SpiOp::Write(PID_TORQUE_FLUX_LIMITS.addr(), 0x1234),
            SpiOp::Read,
        ]
    }

    /// The write and readback of the standing flux target that follow the enable pin. The default
    /// test state stores no hold, so the target is written as zero.
    fn arm_idle_flux_ops() -> [SpiOp; 2] {
        [
            SpiOp::Write(foci_tmc4671::registers::PID_TORQUE_FLUX_TARGET.addr(), 0),
            SpiOp::Read,
        ]
    }

    fn arm_suffix() -> [SpiOp; 2] {
        [
            SpiOp::EnablePin(true),
            SpiOp::Lifecycle {
                flag: LifecycleFlag::MotorEnabled,
                value: true,
            },
        ]
    }

    #[fixture_test]
    async fn arm_motor_electrical_op_log_not_in_position_mode() {
        let expected: std::vec::Vec<SpiOp> = arm_prefix()
            .into_iter()
            .chain(arm_suffix())
            .chain(arm_idle_flux_ops())
            .collect();

        assert_eq!(arm_op_log(false).await, expected);
    }

    #[fixture_test]
    async fn arm_motor_electrical_op_log_in_position_mode() {
        use foci_tmc4671::registers::{
            PID_ERROR_PID_FLUX_ERROR_SUM, PID_ERROR_PID_POSITION_ERROR_SUM,
            PID_ERROR_PID_TORQUE_ERROR_SUM, PID_ERROR_PID_VELOCITY_ERROR_SUM, PID_POSITION_ACTUAL,
            STATUS_FLAGS,
        };
        let mut expected: std::vec::Vec<SpiOp> = arm_prefix().into();
        expected.push(SpiOp::Read);
        expected.push(SpiOp::Write(PID_POSITION_ACTUAL.addr(), 0));
        for sum in [
            PID_ERROR_PID_TORQUE_ERROR_SUM,
            PID_ERROR_PID_FLUX_ERROR_SUM,
            PID_ERROR_PID_VELOCITY_ERROR_SUM,
            PID_ERROR_PID_POSITION_ERROR_SUM,
        ] {
            expected.push(SpiOp::Write(sum.addr.addr(), u32::from(sum.sub_addr)));
            expected.push(SpiOp::Write(sum.data.addr(), 0));
        }
        expected.push(SpiOp::Write(STATUS_FLAGS.addr(), 0));
        expected.extend(arm_suffix());
        expected.extend(arm_idle_flux_ops());

        assert_eq!(arm_op_log(true).await, expected);
    }

    const REAL_SCALE_MA_PER_LSB: f32 = 1.272;

    /// Result and register traffic of one arm against a healthy mock with the given stored hold,
    /// committed current limit (counts) and board scale. `tweak` adjusts the mock before the arm.
    async fn arm_with_hold(
        hold_ma: u32,
        limit_counts: u16,
        scale: f32,
        tweak: impl FnOnce(&mut MockBackend),
    ) -> (
        Result<(), crate::commissioning::run_types::CommissionError>,
        MockBackend,
    ) {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;

        let mut backend = MockBackend::new();
        backend.tmc_config.current_scale_ma_per_lsb = scale;
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state().limits.store_current_limit(
            PidTorqueFluxLimit::new(u32::from(limit_counts)).unwrap(),
            Ordering::Relaxed,
        );
        tmc_state()
            .host_config
            .idle_flux_ma_cfg
            .store(hold_ma, Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        tweak(&mut backend);
        backend.spi_log.clear();

        let result = arm_motor_electrical(&mut backend, &mut state).await;
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
        tmc_state()
            .host_config
            .idle_flux_ma_cfg
            .store(0, Ordering::Relaxed);
        (result, backend)
    }

    fn flux_target_writes(backend: &MockBackend) -> std::vec::Vec<u32> {
        let target = foci_tmc4671::registers::PID_TORQUE_FLUX_TARGET.addr();
        backend
            .spi_log
            .iter()
            .filter_map(|op| match op {
                SpiOp::Write(addr, value) if *addr == target => Some(*value),
                _ => None,
            })
            .collect()
    }

    #[fixture_test]
    async fn arm_motor_electrical_writes_idle_flux_target_after_enable() {
        let (result, backend) = arm_with_hold(425, 2557, REAL_SCALE_MA_PER_LSB, |_| {}).await;

        assert_eq!(result, Ok(()));
        assert_eq!(flux_target_writes(&backend), std::vec![472]);
        let target_at = backend
            .spi_log
            .iter()
            .position(|op| matches!(op, SpiOp::Write(addr, 472) if *addr == foci_tmc4671::registers::PID_TORQUE_FLUX_TARGET.addr()))
            .unwrap();
        let pin_at = backend
            .spi_log
            .iter()
            .position(|op| matches!(op, SpiOp::EnablePin(true)))
            .unwrap();
        assert!(target_at > pin_at, "the hold is written once the pin is up");
        assert!(matches!(backend.spi_log[target_at + 1], SpiOp::Read));
    }

    #[fixture_test]
    async fn arm_motor_electrical_writes_zero_flux_when_hold_unset() {
        let (result, backend) = arm_with_hold(0, 2557, REAL_SCALE_MA_PER_LSB, |_| {}).await;

        assert_eq!(result, Ok(()));
        assert_eq!(flux_target_writes(&backend), std::vec![0]);
    }

    #[fixture_test]
    async fn arm_motor_electrical_clamps_idle_flux_to_half_the_limit() {
        let (result, backend) = arm_with_hold(2000, 300, REAL_SCALE_MA_PER_LSB, |_| {}).await;

        assert_eq!(result, Ok(()));
        assert_eq!(flux_target_writes(&backend), std::vec![150]);
    }

    #[fixture_test]
    async fn arm_motor_electrical_oversized_idle_flux_uses_the_cap() {
        let (result, backend) = arm_with_hold(u32::MAX, 2557, REAL_SCALE_MA_PER_LSB, |_| {}).await;

        assert_eq!(result, Ok(()));
        assert_eq!(flux_target_writes(&backend), std::vec![1278]);
    }

    #[fixture_test]
    async fn arm_motor_electrical_invalid_scale_writes_zero_flux() {
        let (result, backend) = arm_with_hold(425, 2557, 0.0, |_| {}).await;

        assert_eq!(result, Ok(()));
        assert_eq!(flux_target_writes(&backend), std::vec![0]);
    }

    #[fixture_test]
    async fn arm_motor_electrical_overwrites_stale_flux_target() {
        let target = foci_tmc4671::registers::PID_TORQUE_FLUX_TARGET;
        let (result, backend) = arm_with_hold(0, 2557, REAL_SCALE_MA_PER_LSB, |backend| {
            backend
                .registers
                .insert(target.addr(), 0x0000_1234)
                .unwrap();
        })
        .await;

        assert_eq!(result, Ok(()));
        assert_eq!(flux_target_writes(&backend), std::vec![0]);
        assert_eq!(backend.registers.get(&target.addr()), Some(&0));
    }

    #[fixture_test]
    async fn arm_motor_electrical_idle_flux_write_failure_returns_the_spi_error() {
        let target = foci_tmc4671::registers::PID_TORQUE_FLUX_TARGET;
        let (result, _backend) = arm_with_hold(425, 2557, REAL_SCALE_MA_PER_LSB, |backend| {
            backend.fail_on_write = Some(target.addr());
        })
        .await;

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::Spi)
        );
    }

    #[fixture_test]
    async fn arm_motor_electrical_interlock_trip_during_the_hold_write_returns_the_interlock_error()
    {
        let target = foci_tmc4671::registers::PID_TORQUE_FLUX_TARGET;
        let (result, _backend) = arm_with_hold(425, 2557, REAL_SCALE_MA_PER_LSB, |backend| {
            backend.trip_interlock_on_write = Some(target.addr());
        })
        .await;

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::FaultInterlock)
        );
    }

    #[fixture_test]
    async fn arm_motor_electrical_idle_flux_readback_failure_returns_the_spi_error() {
        let target = foci_tmc4671::registers::PID_TORQUE_FLUX_TARGET;
        let (result, _backend) = arm_with_hold(425, 2557, REAL_SCALE_MA_PER_LSB, |backend| {
            backend.fail_on_read = Some(target.addr());
        })
        .await;

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::Spi)
        );
    }

    #[fixture_test]
    async fn disarm_motor_recovers_from_a_failed_idle_flux_arm() {
        let target = foci_tmc4671::registers::PID_TORQUE_FLUX_TARGET;
        let mut backend = MockBackend::new();
        backend.tmc_config.current_scale_ma_per_lsb = REAL_SCALE_MA_PER_LSB;
        backend.fail_on_read = Some(target.addr());
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        arm_state_for_hold(&mut state, &mut backend, 425, 2557).await;

        let result = arm_motor_electrical(&mut backend, &mut state).await;

        // The hold is written after the enable pin, so an arm that fails at the readback leaves
        // the stage energized with the target set. The restore machine and the request handler
        // both answer an arm error with `disarm_motor`, which must undo all of it.
        assert!(result.is_err());
        assert!(backend.enable_pin);
        assert_eq!(backend.registers.get(&target.addr()), Some(&472));
        backend.fail_on_read = None;
        disarm_motor(&mut backend, &mut state).await;
        assert!(!backend.enable_pin);
        assert!(!*state.motor_enabled);
        assert_eq!(backend.registers.get(&target.addr()), Some(&0));
        finish_hold_test(&state);
    }

    #[fixture_test]
    async fn disarm_motor_clears_idle_flux_target() {
        let target = foci_tmc4671::registers::PID_TORQUE_FLUX_TARGET;
        let mut backend = MockBackend::new();
        backend.tmc_config.current_scale_ma_per_lsb = REAL_SCALE_MA_PER_LSB;
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        arm_state_for_hold(&mut state, &mut backend, 425, 2557).await;
        arm_motor_electrical(&mut backend, &mut state)
            .await
            .unwrap();
        assert_eq!(backend.registers.get(&target.addr()), Some(&472));

        disarm_motor(&mut backend, &mut state).await;

        assert_eq!(backend.registers.get(&target.addr()), Some(&0));
        finish_hold_test(&state);
    }

    #[fixture_test]
    async fn second_arm_rewrites_idle_flux_target() {
        use core::sync::atomic::Ordering::Relaxed;
        let mut backend = MockBackend::new();
        backend.tmc_config.current_scale_ma_per_lsb = REAL_SCALE_MA_PER_LSB;
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        arm_state_for_hold(&mut state, &mut backend, 425, 2557).await;
        arm_motor_electrical(&mut backend, &mut state)
            .await
            .unwrap();
        disarm_motor(&mut backend, &mut state).await;

        // A real disarm clears `calibrated`, and the restore path sets it again before the next arm.
        *state.calibrated = true;
        state.tmc.arming.motor_sentinel.store(0x0002_0032, Relaxed);
        backend.spi_log.clear();
        arm_motor_electrical(&mut backend, &mut state)
            .await
            .unwrap();

        assert_eq!(flux_target_writes(&backend), std::vec![472]);
        finish_hold_test(&state);
    }

    async fn arm_state_for_hold(
        state: &mut DispatchState<'_>,
        backend: &mut MockBackend,
        hold_ma: u32,
        limit_counts: u16,
    ) {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        state.tmc.arming.motor_sentinel.store(0x0002_0032, Relaxed);
        state.tmc.limits.store_current_limit(
            PidTorqueFluxLimit::new(u32::from(limit_counts)).unwrap(),
            Relaxed,
        );
        state
            .tmc
            .host_config
            .idle_flux_ma_cfg
            .store(hold_ma, Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
    }

    fn finish_hold_test(state: &DispatchState<'_>) {
        use core::sync::atomic::Ordering::Relaxed;
        state.tmc.arming.motor_sentinel.store(0, Relaxed);
        state.tmc.host_config.idle_flux_ma_cfg.store(0, Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_advances_one_op_per_call_in_position_mode() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;

        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MODE_RAMP_MODE_MOTION,
                MOTION_POSITION_ADVANCED_PI,
            )
            .await;
        backend.spi_log.clear();

        let mut step = ArmMotorElectricalStep::start();
        let mut ticks = 0usize;
        loop {
            let before = backend.spi_log.len();
            let result = step.advance(&mut backend, &mut state).await;
            let raw_after = backend.spi_log[before..]
                .iter()
                .filter(|op| matches!(op, SpiOp::Write(_, _) | SpiOp::Read))
                .count();
            assert!(
                raw_after <= 1,
                "tick {ticks}: advance() issued {raw_after} raw register op(s), expected at most 1"
            );
            ticks += 1;
            if result.is_some() {
                break;
            }
        }
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_refuses_when_last_safe_state_pass_failed() {
        use core::sync::atomic::Ordering;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .safe_state_last_pass_failed
            .store(true, Ordering::Relaxed);
        let spi_log_len_before = backend.spi_log.len();

        let mut step = ArmMotorElectricalStep::start();
        let result = loop {
            match step.advance(&mut backend, &mut state).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::SafeStateIncomplete)
        );
        assert_eq!(
            backend.spi_log.len(),
            spi_log_len_before,
            "must not touch the chip at all while the last restore pass failed"
        );
        assert!(!backend.enable_pin);
        tmc_state()
            .arming
            .safe_state_last_pass_failed
            .store(false, Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_refuses_when_the_pending_config_drain_fails() {
        use crate::commissioning::pending_config::PendingConfigItem;
        use core::sync::atomic::Ordering;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        backend.pending_config_result = Err(PendingConfigItem::Current);

        let mut step = ArmMotorElectricalStep::start();
        let result = loop {
            match step.advance(&mut backend, &mut state).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::Spi)
        );
        assert!(!backend.enable_pin);
        assert_eq!(
            backend.spi_log.as_slice(),
            &[SpiOp::DrainPendingConfig],
            "a failed drain must return before the sentinel verify touches the chip"
        );
        let _ = Ordering::Relaxed;
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_refuses_when_sentinel_mismatches() {
        use core::sync::atomic::Ordering;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032 ^ 1,
            )
            .await;

        let mut step = ArmMotorElectricalStep::start();
        let result = loop {
            match step.advance(&mut backend, &mut state).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::ChipResetDetected)
        );
        assert!(!backend.enable_pin);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_refuses_without_run_current() {
        use core::sync::atomic::Ordering;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;

        let mut step = ArmMotorElectricalStep::start();
        let result = loop {
            match step.advance(&mut backend, &mut state).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::InvalidCurrentLimit)
        );
        assert!(!backend.enable_pin);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_refuses_when_pi_representation_not_established() {
        use core::sync::atomic::Ordering;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        tmc_state().arming.clear_pi_representation_established();

        let mut step = ArmMotorElectricalStep::start();
        let result = loop {
            match step.advance(&mut backend, &mut state).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::ChipResetDetected)
        );
        assert!(!backend.enable_pin);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
        tmc_state().arming.mark_pi_representation_established();
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_refuses_when_settle_mode_read_fails() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        backend.fail_on_read = Some(foci_tmc4671::registers::MODE_RAMP_MODE_MOTION.addr());

        let mut step = ArmMotorElectricalStep::start();
        let result = loop {
            match step.advance(&mut backend, &mut state).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::Spi)
        );
        assert!(!backend.enable_pin);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_refuses_when_settle_position_read_fails() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MODE_RAMP_MODE_MOTION,
                MOTION_POSITION_ADVANCED_PI,
            )
            .await;
        backend.fail_on_read = Some(foci_tmc4671::registers::PID_POSITION_ACTUAL.addr());

        let mut step = ArmMotorElectricalStep::start();
        let result = loop {
            match step.advance(&mut backend, &mut state).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::Spi)
        );
        assert!(!backend.enable_pin);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_refuses_when_settle_position_write_fails() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MODE_RAMP_MODE_MOTION,
                MOTION_POSITION_ADVANCED_PI,
            )
            .await;
        backend.fail_on_write = Some(foci_tmc4671::registers::PID_POSITION_ACTUAL.addr());

        let mut step = ArmMotorElectricalStep::start();
        let result = loop {
            match step.advance(&mut backend, &mut state).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::Spi)
        );
        assert!(!backend.enable_pin);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_refuses_when_an_integrator_write_fails() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MODE_RAMP_MODE_MOTION,
                MOTION_POSITION_ADVANCED_PI,
            )
            .await;
        backend.fail_on_write = Some(
            foci_tmc4671::registers::PID_ERROR_PID_TORQUE_ERROR_SUM
                .data
                .addr(),
        );

        let mut step = ArmMotorElectricalStep::start();
        let result = loop {
            match step.advance(&mut backend, &mut state).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::Spi)
        );
        assert!(!backend.enable_pin);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_refuses_when_status_flags_write_fails() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MODE_RAMP_MODE_MOTION,
                MOTION_POSITION_ADVANCED_PI,
            )
            .await;
        backend.fail_on_write = Some(foci_tmc4671::registers::STATUS_FLAGS.addr());

        let mut step = ArmMotorElectricalStep::start();
        let result = loop {
            match step.advance(&mut backend, &mut state).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::Spi)
        );
        assert!(!backend.enable_pin);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_refuses_when_interlock_tripped_during_status_clear() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MODE_RAMP_MODE_MOTION,
                MOTION_POSITION_ADVANCED_PI,
            )
            .await;
        backend.interlock_tripped = true;

        let mut step = ArmMotorElectricalStep::start();
        let result = loop {
            match step.advance(&mut backend, &mut state).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::FaultInterlock)
        );
        assert!(
            !backend
                .spi_log
                .iter()
                .any(|op| *op == SpiOp::Write(foci_tmc4671::registers::STATUS_FLAGS.addr(), 0)),
            "an interlock-tripped status-clear must not write STATUS_FLAGS"
        );
        assert!(!backend.enable_pin);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_refuses_when_interlock_trips_only_after_status_clear() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MODE_RAMP_MODE_MOTION,
                MOTION_POSITION_ADVANCED_PI,
            )
            .await;

        let mut step = ArmMotorElectricalStep::start();
        loop {
            match step.advance(&mut backend, &mut state).await {
                None if matches!(step, ArmMotorElectricalStep::FinalizeEnable) => break,
                None => continue,
                Some(_) => unreachable!("must not complete before FinalizeEnable"),
            }
        }
        backend.interlock_tripped = true;

        let result = loop {
            match step.advance(&mut backend, &mut state).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::FaultInterlock)
        );
        assert!(!backend.enable_pin);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_refuses_when_config_lands_just_before_the_enable_pin() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;
        backend.pending_config_set_at_interlock_check = crate::state::tmc::PENDING_CURRENT;

        let mut step = ArmMotorElectricalStep::start();
        let result = loop {
            match step.advance(&mut backend, &mut state).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::Spi)
        );
        assert!(
            !backend.enable_pin,
            "the pending check must sit after every awaiting step, not just after the drain"
        );
        assert!(!*state.motor_enabled);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
        tmc_state().host_config.set_pending_for_test(0);
    }

    #[fixture_test]
    async fn arm_motor_electrical_step_refuses_when_config_recorded_between_polls() {
        use core::sync::atomic::Ordering;
        use foci_tmc4671::current_limit::PidTorqueFluxLimit;
        let mut backend = MockBackend::new();
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
        tmc_state()
            .arming
            .motor_sentinel
            .store(0x0002_0032, Ordering::Relaxed);
        tmc_state()
            .limits
            .store_current_limit(PidTorqueFluxLimit::new(0x1234).unwrap(), Ordering::Relaxed);
        let _ = backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                0x0002_0032,
            )
            .await;

        let mut step = ArmMotorElectricalStep::start();
        assert!(
            step.advance(&mut backend, &mut state).await.is_none(),
            "the Drain phase must not complete the arm in a single tick"
        );
        tmc_state()
            .host_config
            .set_pending_for_test(crate::state::tmc::PENDING_FILTERS);

        let result = loop {
            match step.advance(&mut backend, &mut state).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(
            result,
            Err(crate::commissioning::run_types::CommissionError::Spi)
        );
        assert!(
            !backend.enable_pin,
            "configuration recorded between two poll_step calls must still refuse the arm"
        );
        assert!(!*state.motor_enabled);
        assert_eq!(
            tmc_state().host_config.pending_bits(),
            crate::state::tmc::PENDING_FILTERS,
            "the bit recorded between polls stays pending for the next control tick to drain"
        );

        tmc_state()
            .arming
            .motor_sentinel
            .store(0, Ordering::Relaxed);
        tmc_state().host_config.set_pending_for_test(0);
    }

    #[fixture_test]
    async fn drain_pending_config_worst_case_op_count_is_bounded() {
        use crate::commissioning::pending_config::PendingConfigSink;
        use crate::tmc_control::pending_config::drain_pending_config;
        use crate::tmc_control::test_spi::RuntimeMockSpi;
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::ADVANCED_PI_REPRESENT_P_Q8_8_I_Q4_12;
        use foci_tmc4671::spi::Tmc4671Spi;

        const WORST_CASE_OP_COUNT: usize = 59;

        let tmc_state = crate::state::tmc::tmc_channel0();
        tmc_state.host_config.set_pending_for_test(
            crate::state::tmc::PENDING_VOLTAGE_LIMIT
                | crate::state::tmc::PENDING_CURRENT
                | crate::state::tmc::PENDING_ENCODER_DIR
                | crate::state::tmc::PENDING_INNER_GAINS
                | crate::state::tmc::PENDING_OUTER_GAINS
                | crate::state::tmc::PENDING_FILTERS,
        );
        tmc_state.host_config.voltage_limit_cfg.store(
            crate::state::tmc::MIN_OPERATIONAL_PIDOUT_UQ_UD_LIMIT,
            Relaxed,
        );
        tmc_state
            .host_config
            .run_current_ma_cfg
            .store(1500, Relaxed);
        tmc_state
            .host_config
            .encoder_invert_cfg
            .store(Some(false), Relaxed);
        tmc_state.host_config.store_pending_inner_gains(
            crate::pid::InnerLoopGains {
                flux_p: foci_tmc4671::pid::PidPGain::new(100).unwrap(),
                flux_i: foci_tmc4671::pid::PidIGain::new(100).unwrap(),
                torque_p: foci_tmc4671::pid::PidPGain::new(100).unwrap(),
                torque_i: foci_tmc4671::pid::PidIGain::new(100).unwrap(),
            },
            Relaxed,
        );
        tmc_state.host_config.store_pending_outer_gains(
            crate::pid::OuterLoopGains {
                velocity_p: foci_tmc4671::pid::PidPGain::new(100).unwrap(),
                velocity_i: foci_tmc4671::pid::PidIGain::new(100).unwrap(),
                position_p: foci_tmc4671::pid::PidPGain::new(100).unwrap(),
                position_i: foci_tmc4671::pid::PidIGain::new(100).unwrap(),
            },
            Relaxed,
        );
        tmc_state
            .host_config
            .velocity_filter_hz
            .store(Some(200), Relaxed);
        tmc_state
            .host_config
            .torque_filter_hz
            .store(Some(300), Relaxed);
        tmc_state
            .host_config
            .position_filter_hz
            .store(Some(400), Relaxed);
        tmc_state
            .host_config
            .flux_filter_hz
            .store(Some(500), Relaxed);
        tmc_state.arming.mark_pi_representation_established();

        let mut stored_inner_gains = None;
        let raw_spi = RuntimeMockSpi::default()
            .with_read(ADVANCED_PI_REPRESENT_P_Q8_8_I_Q4_12)
            .with_read(ADVANCED_PI_REPRESENT_P_Q8_8_I_Q4_12);
        let mut tmc = Tmc4671Spi::new(raw_spi);
        drain_pending_config(
            &mut tmc,
            tmc_state,
            crate::config::TmcConfig {
                pwm_maxcnt: 3999,
                tmc_clock_hz: 25_000_000,
                bbm_h: 10,
                bbm_l: 10,
                dsadc_mdec_a: 331,
                dsadc_mdec_b: 331,
                adc_i_select: crate::config::ADC_I_SELECT_UX_I0_V_I2_WY_I1,
                excitation_voltage: 512,
                electrical_model_theta_e_us: 160,
                current_validation_flux_max_encoder_delta_counts: 4,
                current_validation_torque_max_encoder_delta_counts: 16,
                resistance_max_expected_current_count: 2000,
                resistance_scale_metadata_validated: true,
                current_scale_ma_per_lsb: 1.155,
                max_run_current_ma: 10_000,
                vm_divider_high_ohms: 71_500,
                vm_divider_low_ohms: 1_500,
                vm_adc_reference_millivolts: 2_500,
                vm_adc_center_counts: 32_767,
            },
            PendingConfigSink {
                stored_inner_gains: &mut stored_inner_gains,
            },
        )
        .await
        .expect("a fully-populated, valid pending config must drain cleanly");

        let raw_spi = tmc.into_inner();
        let op_count = raw_spi.writes.len() + raw_spi.read_requests.len();
        assert_eq!(
            op_count, WORST_CASE_OP_COUNT,
            "drain_pending_config's worst-case op count changed -- if this is \
             an intentional new pending-config item or a wider filter set, \
             update WORST_CASE_OP_COUNT deliberately; if not, this is new, \
             uncapped growth in arm_motor_electrical's single Drain tick"
        );

        tmc_state.host_config.set_pending_for_test(0);
    }
}
