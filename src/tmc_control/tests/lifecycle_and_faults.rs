use super::*;

#[test]
fn shutdown_quiesce_clears_safe_state_without_config_reset() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let gains = InnerLoopGains {
        flux_p: crate::pid::p_gain(11),
        flux_i: crate::pid::i_gain(12),
        torque_p: crate::pid::p_gain(13),
        torque_i: crate::pid::i_gain(14),
    };

    runtime.set_calibrated_for_test(true);
    runtime.set_motor_enabled_for_test(true);
    runtime.set_commission_engine(
        crate::commissioning::CommissioningEngine::test_calibrate(0).build(),
    );
    runtime.set_stored_gains(gains);
    runtime.set_planner_velocity_scale_for_test(123_456);
    runtime.set_feedforward_was_active(true);
    runtime.set_pid_error_clear_countdown_ms(9);

    let actions = runtime.prepare_shutdown_quiesce();

    assert_single_stop_now(&actions);
    assert!(!runtime.is_motor_enabled());
    assert!(!runtime.is_calibrated());
    assert!(!runtime.is_commission_active());
    assert!(!runtime.feedforward_was_active());
    assert_eq!(runtime.pid_error_clear_countdown_ms(), 0);
    assert_eq!(runtime.stored_gains(), Some(gains));
    assert_eq!(
        runtime.planner_velocity_scale(),
        Some(crate::motion_scale::PlannerVelocityScale::from_reduced(
            123_456, 1
        ))
    );
}

#[test]
fn shutdown_quiesce_clears_torque_flux_offset_activity() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        runtime.set_motor_enabled_for_test(true);
        runtime.set_planner_velocity_scale_for_test(84_000_000);
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let config = commissioning_runtime_config();
        let refs = TmcControlStateRefs::new(&tmc_state, &stepper_state);
        tmc_state.feedforward.accel_feedforward.store(true, Relaxed);
        tmc_state
            .feedforward
            .accel_feedforward_accel_gain_permille
            .store(1_000, Relaxed);
        tmc_state
            .feedforward
            .accel_feedforward_decel_gain_permille
            .store(1_000, Relaxed);
        tmc_state
            .limits
            .store_current_limit(current_limit(10_000), Relaxed);
        stepper_state.interval.store(2_800, Relaxed);
        stepper_state.interval_add.store(-10, Relaxed);
        let mut active_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        assert_eq!(
            runtime
                .apply_feedforward_tick(&mut active_tmc, refs, &config, false, false, true)
                .await,
            Ok(())
        );
        assert!(
            active_tmc
                .into_inner()
                .attempted_write_to(PID_TORQUE_FLUX_OFFSET)
        );

        assert_single_stop_now(&runtime.prepare_shutdown_quiesce());
        tmc_state
            .feedforward
            .accel_feedforward
            .store(false, Relaxed);
        let mut inactive_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut inactive_tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    true,
                )
                .await,
            Ok(())
        );

        assert_eq!(
            inactive_tmc.into_inner().writes,
            std::vec![
                (PID_TORQUE_FLUX_OFFSET.addr(), 0),
                (PID_TORQUE_FLUX_LIMITS.addr(), 10_000)
            ],
            "the held reservation is released once, offset first"
        );
        let mut idle_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut idle_tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    true,
                )
                .await,
            Ok(())
        );

        assert!(
            !idle_tmc
                .into_inner()
                .attempted_write_to(PID_TORQUE_FLUX_OFFSET),
            "shutdown quiesce should clear the offset-active latch so later inactive ticks do not emit a cleanup write"
        );
    });
}

#[test]
fn feedforward_and_pid_settle_accessors_round_trip() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);

    assert!(!runtime.feedforward_was_active());
    runtime.set_feedforward_was_active(true);
    assert!(runtime.feedforward_was_active());

    assert_eq!(runtime.pid_error_clear_countdown_ms(), 0);
    runtime.set_pid_error_clear_countdown_ms(5);
    assert_eq!(runtime.pid_error_clear_countdown_ms(), 5);
}

#[test]
fn dispatch_state_remains_usable_after_shutdown_quiesce() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let tmc: &'static crate::state::tmc::TmcChannelState = std::boxed::Box::leak(
        std::boxed::Box::new(crate::state::tmc::TmcChannelState::new()),
    );
    let stepper: &'static crate::state::stepper::StepperChannelState = std::boxed::Box::leak(
        std::boxed::Box::new(crate::state::stepper::StepperChannelState::new()),
    );

    runtime.set_calibrated_for_test(true);
    runtime.set_motor_enabled_for_test(true);
    runtime.prepare_shutdown_quiesce();

    {
        let dispatch = runtime.dispatch_state(tmc, stepper);
        *dispatch.calibrated = true;
        *dispatch.motor_enabled = true;
    }

    assert!(runtime.is_calibrated());
    assert!(runtime.is_motor_enabled());
}

#[test]
fn adc_current_clipped_true_when_bit_set() {
    assert!(is_adc_current_clipped(Ok(1 << 26)));
}

#[test]
fn adc_current_clipped_false_for_clean_read() {
    assert!(!is_adc_current_clipped(Ok(0)));
}

#[test]
fn adc_current_clipped_false_when_status_read_fails() {
    assert!(!is_adc_current_clipped(Err(())));
}

#[test]
fn classify_emergency_disable_fault_prefers_adc_clipped_over_read_failure() {
    assert_eq!(
        classify_emergency_disable_fault(Ok(1 << 26)),
        EmergencyDisableFault::AdcCurrentClipped
    );
}

#[test]
fn classify_emergency_disable_fault_is_read_failed_on_err() {
    assert_eq!(
        classify_emergency_disable_fault(Err(())),
        EmergencyDisableFault::StatusReadFailed
    );
}

#[test]
fn classify_emergency_disable_fault_is_generic_for_other_fault_bits() {
    assert_eq!(
        classify_emergency_disable_fault(Ok(1 << 3)),
        EmergencyDisableFault::Generic
    );
}

#[test]
fn combine_emergency_disable_fault_clipped_beats_read_failed_either_order() {
    use EmergencyDisableFault::{AdcCurrentClipped, StatusReadFailed};
    assert_eq!(
        combine_emergency_disable_fault(AdcCurrentClipped, StatusReadFailed),
        AdcCurrentClipped
    );
    assert_eq!(
        combine_emergency_disable_fault(StatusReadFailed, AdcCurrentClipped),
        AdcCurrentClipped
    );
}

#[test]
fn combine_emergency_disable_fault_read_failed_beats_generic_either_order() {
    use EmergencyDisableFault::{Generic, StatusReadFailed};
    assert_eq!(
        combine_emergency_disable_fault(StatusReadFailed, Generic),
        StatusReadFailed
    );
    assert_eq!(
        combine_emergency_disable_fault(Generic, StatusReadFailed),
        StatusReadFailed
    );
}

#[test]
fn multi_channel_fold_retains_earlier_channel_failure_after_later_channel_succeeds() {
    let mut fault = EmergencyDisableFault::Generic;
    fault = combine_emergency_disable_fault(fault, classify_emergency_disable_fault(Err(())));
    fault = combine_emergency_disable_fault(fault, classify_emergency_disable_fault(Ok(0)));
    assert_eq!(fault, EmergencyDisableFault::StatusReadFailed);
}

#[test]
fn multi_channel_fold_retains_earlier_channel_clip_after_later_channel_read_fails() {
    let mut fault = EmergencyDisableFault::Generic;
    fault = combine_emergency_disable_fault(fault, classify_emergency_disable_fault(Ok(1 << 26)));
    fault = combine_emergency_disable_fault(fault, classify_emergency_disable_fault(Err(())));
    assert_eq!(fault, EmergencyDisableFault::AdcCurrentClipped);
}

#[test]
fn commission_tick_without_engine_is_empty() {
    let runtime = TmcControlRuntime::new_for_channel(0);
    assert!(runtime.pending_commission_kind().is_none());
    assert!(!runtime.is_commission_active());
}

#[test]
fn take_commission_engine_is_none_when_idle() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    assert!(runtime.take_commission_engine().is_none());
    assert!(!runtime.is_commission_active());
}

#[test]
fn clear_calibrated_resets_flag() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    runtime.set_calibrated_for_test(true);
    runtime.clear_calibrated();
    assert!(!runtime.is_calibrated());
}

#[test]
fn enable_before_calibration_without_gate_is_noop() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let tmc = crate::state::tmc::TmcChannelState::new();
    tmc.commissioning
        .auto_calibrate_on_enable_allowed
        .store(false, Relaxed);

    let action = runtime.prepare_enable_request(&tmc);

    assert_eq!(action, None);
    assert!(!runtime.is_motor_enabled());
    assert!(!runtime.is_calibrated());
}

#[test]
fn enable_before_calibration_with_auto_calibrate_gate_still_does_not_energize() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let tmc = crate::state::tmc::TmcChannelState::new();
    tmc.commissioning
        .auto_calibrate_on_enable_allowed
        .store(true, Relaxed);

    let action = runtime.prepare_enable_request(&tmc);

    assert_eq!(action, None);
    assert!(!runtime.is_motor_enabled());
    assert!(!runtime.is_calibrated());
}

#[test]
fn enable_after_calibration_emits_only_arm_preserve_position_check() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let tmc = crate::state::tmc::TmcChannelState::new();
    runtime.set_calibrated_for_test(true);

    let action = runtime.prepare_enable_request(&tmc);

    assert_eq!(action, Some(StepperPostAction::ArmPreservePosition));
    assert!(!runtime.is_motor_enabled());
    assert!(runtime.is_calibrated());
}

#[test]
fn enable_when_already_enabled_is_noop() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let tmc = crate::state::tmc::TmcChannelState::new();
    runtime.set_calibrated_for_test(true);
    runtime.set_motor_enabled_for_test(true);

    let action = runtime.prepare_enable_request(&tmc);

    assert_eq!(action, None);
    assert!(runtime.is_motor_enabled());
    assert!(runtime.is_calibrated());
}

#[test]
fn disable_request_stops_and_clears_runtime_flags() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    runtime.set_calibrated_for_test(true);
    runtime.set_motor_enabled_for_test(true);

    let actions = runtime.prepare_disable_request();

    assert_single_stop_now(&actions);
    assert!(!runtime.is_motor_enabled());
    assert!(!runtime.is_calibrated());
}

#[test]
fn diagnostic_trip_clears_runtime_and_step_acceptance_state() {
    let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let tmc = crate::state::tmc::tmc_channel0();
    let stepper = crate::state::stepper::stepper_channel0();
    tmc.reset();
    stepper.reset();
    runtime.set_calibrated_for_test(true);
    runtime.set_motor_enabled_for_test(true);
    tmc.arming.motor_armed.store(true, Relaxed);
    stepper.timer_active_mirror.store(true, Relaxed);

    runtime.contain_diagnostic_trip();

    assert!(!runtime.is_motor_enabled());
    assert!(!runtime.is_calibrated());
    assert!(!tmc.arming.motor_armed.load(Relaxed));
    assert!(!stepper.timer_active_mirror.load(Relaxed));
    tmc.reset();
    stepper.reset();
}
