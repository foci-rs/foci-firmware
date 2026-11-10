//! Motor lifecycle entry points for terminal TMC control paths.
//!
//! The arm and disarm helpers live in [`crate::commission_dispatch::lifecycle`] because they
//! operate on `DispatchState`; they are re-exported here so board glue and the arming funnel keep
//! one path. [`apply_shutdown_safe_state`] needs the runtime, so it stays in this module.

pub use crate::commission_dispatch::lifecycle::{
    arm_motor_electrical, arm_motor_for_steps, disarm_motor,
};
pub use crate::commissioning::lifecycle::LifecycleFlag;

use crate::commission_dispatch::lifecycle::disarm_motor as disarm;
use crate::commissioning::types::CommissioningBackend;

/// Apply the shared shutdown safe-state policy for one TMC channel.
///
/// Clears runtime-owned homing state, de-energizes via [`disarm_motor`], then stops any active
/// commissioning engine.
pub async fn apply_shutdown_safe_state<B: CommissioningBackend>(
    runtime: &mut crate::tmc_control::TmcControlRuntime,
    backend: &mut B,
    tmc: &'static crate::state::tmc::TmcChannelState,
    stepper: &'static crate::state::stepper::StepperChannelState,
) {
    if runtime.is_restore_pending() {
        runtime.request_restore_cancel();
    }
    while runtime.restore_cancel_pending() {
        let _ = runtime
            .drive_restore_cancel(
                backend,
                tmc,
                stepper,
                crate::commissioning::run_types::CommissionError::Shutdown,
            )
            .await;
    }
    runtime.clear_homing_runtime();
    tmc.homing
        .homing_clamp_active
        .store(false, core::sync::atomic::Ordering::Relaxed);
    tmc.homing
        .stall_latched
        .store(false, core::sync::atomic::Ordering::Relaxed);
    let mut state = runtime.dispatch_state(tmc, stepper);
    disarm(backend, &mut state).await;
    runtime.take_commission_engine();
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commission_dispatch::test_support::in_flight_commission_engine;
    use crate::commission_dispatch::test_support::{
        MockBackend, SpiOp, dispatch_state, fresh_state_locals,
    };
    use foci_firmware_macros::fixture_test;

    fn tmc_state() -> &'static crate::state::tmc::TmcChannelState {
        crate::state::tmc::tmc_channel0()
    }

    #[fixture_test]
    async fn shutdown_safe_state_disarms() {
        use core::sync::atomic::Ordering;

        let mut runtime = crate::tmc_control::TmcControlRuntime::new_for_channel(0);
        let mut backend = MockBackend::new();
        {
            let state = runtime.dispatch_state(
                crate::state::tmc::tmc_channel0(),
                crate::state::stepper::stepper_channel0(),
            );
            *state.calibrated = true;
            *state.motor_enabled = true;
        }
        tmc_state()
            .arming
            .motor_armed
            .store(true, Ordering::Relaxed);

        apply_shutdown_safe_state(
            &mut runtime,
            &mut backend,
            crate::state::tmc::tmc_channel0(),
            crate::state::stepper::stepper_channel0(),
        )
        .await;

        assert!(!tmc_state().arming.motor_armed.load(Ordering::Relaxed));
        assert!(!runtime.is_calibrated());
        assert!(!runtime.is_motor_enabled());
    }

    #[fixture_test]
    fn shutdown_safe_state_disarms_and_removes_an_engine_in_flight() {
        use core::sync::atomic::Ordering;

        let mut runtime = crate::tmc_control::TmcControlRuntime::new_for_channel(0);
        runtime.set_commission_engine(in_flight_commission_engine());
        let mut backend = MockBackend::new();
        backend.enable_pin = true;
        {
            let state = runtime.dispatch_state(
                crate::state::tmc::tmc_channel0(),
                crate::state::stepper::stepper_channel0(),
            );
            *state.calibrated = true;
            *state.motor_enabled = true;
        }
        tmc_state()
            .arming
            .motor_armed
            .store(true, Ordering::Relaxed);

        pollster::block_on(apply_shutdown_safe_state(
            &mut runtime,
            &mut backend,
            crate::state::tmc::tmc_channel0(),
            crate::state::stepper::stepper_channel0(),
        ));

        assert!(
            !backend.enable_pin,
            "safe disarm must de-energize the motor"
        );
        assert!(!tmc_state().arming.motor_armed.load(Ordering::Relaxed));
        assert!(!runtime.is_commission_active());
    }

    #[test]
    fn apply_shutdown_safe_state_lowers_gpio_before_safe_state_writes() {
        pollster::block_on(async {
            use crate::commission_dispatch::test_support::SpiOp;

            let mut backend = MockBackend::new();
            backend.enable_pin = true;
            let mut runtime = crate::tmc_control::TmcControlRuntime::new_for_channel(0);

            apply_shutdown_safe_state(
                &mut runtime,
                &mut backend,
                tmc_state(),
                crate::state::stepper::stepper_channel0(),
            )
            .await;

            let enable_pin_false_index = backend
                .spi_log
                .iter()
                .position(|op| matches!(op, SpiOp::EnablePin(false)))
                .expect("EnablePin(false) must be logged");
            let first_write_index = backend
                .spi_log
                .iter()
                .position(|op| matches!(op, SpiOp::Write(..)))
                .expect("disarm must write the safe-state registers");
            assert!(
                enable_pin_false_index < first_write_index,
                "GPIO must be lowered before any safe-state SPI write: \
                 enable_pin_false_index={enable_pin_false_index}, \
                 first_write_index={first_write_index}"
            );
        });
    }

    #[test]
    fn apply_shutdown_safe_state_clears_homing_runtime() {
        pollster::block_on(async {
            use core::sync::atomic::Ordering::Relaxed;
            let mut backend = MockBackend::new();
            let mut runtime = crate::tmc_control::TmcControlRuntime::new_for_channel(0);
            let tmc = crate::state::tmc::tmc_channel0();
            let stepper = crate::state::stepper::stepper_channel0();
            runtime.arm_stall_detector_for_test(100, 50, 2);
            tmc.homing.homing_clamp_active.store(true, Relaxed);
            tmc.homing.stall_latched.store(true, Relaxed);

            let () = apply_shutdown_safe_state(&mut runtime, &mut backend, tmc, stepper).await;

            assert!(!runtime.stall_detector_armed_for_test());
            assert!(!tmc.homing.homing_clamp_active.load(Relaxed));
            assert!(!tmc.homing.stall_latched.load(Relaxed));

            tmc.homing.homing_clamp_active.store(false, Relaxed);
            tmc.homing.stall_latched.store(false, Relaxed);
        });
    }

    #[fixture_test]
    async fn arm_after_a_failed_offset_clear_and_queue_flush_zeroes_the_stale_offset_first() {
        use crate::commission_dispatch::test_support::current_limit;
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::{
            MOTOR_TYPE_N_POLE_PAIRS, PID_TORQUE_FLUX_LIMITS, PID_TORQUE_FLUX_OFFSET,
        };
        let limit = current_limit(1_000);
        let held_limit =
            crate::commissioning::current_limit::reserved_limit(limit).register_value();
        let stale_offset = 400u32 << 16;
        let tmc = crate::state::tmc::tmc_channel0();
        let stepper = crate::state::stepper::stepper_channel0();
        tmc.limits.store_current_limit(limit, Relaxed);
        let mut runtime = crate::tmc_control::TmcControlRuntime::new_for_channel(0);
        runtime.hold_offset_headroom_for_test(tmc, stale_offset);
        let mut backend = MockBackend::new();
        backend.fail_on_write = Some(PID_TORQUE_FLUX_OFFSET.addr());

        apply_shutdown_safe_state(&mut runtime, &mut backend, tmc, stepper).await;
        assert!(
            backend
                .spi_log
                .contains(&SpiOp::Write(PID_TORQUE_FLUX_OFFSET.addr(), 0)),
            "safe state attempted the offset clear"
        );
        assert_ne!(
            backend.registers.get(&PID_TORQUE_FLUX_OFFSET.addr()),
            Some(&0),
            "the offset clear never reached the chip"
        );
        backend.fail_on_write = None;
        let flushed_at = backend.spi_log.len();
        runtime.reset_runtime_state();
        crate::tmc_control::TmcControlRuntime::reset_channel_state(tmc, stepper);
        tmc.limits.store_current_limit(limit, Relaxed);
        tmc.arming.motor_sentinel.store(0x0002_0032, Relaxed);
        let _ = backend
            .write_register(MOTOR_TYPE_N_POLE_PAIRS, 0x0002_0032)
            .await;
        let (_, mut en, mut gains) = fresh_state_locals();
        let mut cal = true;
        let mut state = dispatch_state(&mut cal, &mut en, &mut gains);

        arm_motor_electrical(&mut backend, &mut state)
            .await
            .expect("arm succeeds once the offset write succeeds");

        let mut writes = std::vec![
            (PID_TORQUE_FLUX_LIMITS.addr(), held_limit),
            (PID_TORQUE_FLUX_OFFSET.addr(), stale_offset),
        ];
        writes.extend(
            backend
                .spi_log
                .iter()
                .enumerate()
                .filter_map(|(index, op)| match op {
                    SpiOp::Write(addr, _)
                        if index < flushed_at && *addr == PID_TORQUE_FLUX_OFFSET.addr() =>
                    {
                        None
                    }
                    SpiOp::Write(addr, value) => Some((*addr, *value)),
                    _ => None,
                }),
        );
        let limit_write = writes
            .iter()
            .rposition(|(addr, _)| *addr == PID_TORQUE_FLUX_LIMITS.addr())
            .expect("arm writes the operational limit");
        assert_eq!(
            writes[..limit_write]
                .iter()
                .rev()
                .find(|(addr, _)| *addr == PID_TORQUE_FLUX_OFFSET.addr()),
            Some(&(PID_TORQUE_FLUX_OFFSET.addr(), 0)),
            "{writes:?}"
        );
        crate::tmc_control::test_spi::assert_limit_plus_offset_within(
            &writes,
            u32::from(limit.raw()),
        );
        tmc.arming.motor_sentinel.store(0, Relaxed);
    }
}
