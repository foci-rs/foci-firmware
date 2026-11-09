use super::*;

#[test]
fn state_refs_carry_channel_state_without_ownership() {
    let tmc = crate::state::tmc::TmcChannelState::new();
    let stepper = crate::state::stepper::StepperChannelState::new();
    let refs = TmcControlStateRefs::new(&tmc, &stepper);

    assert!(core::ptr::eq(refs.tmc, &raw const tmc));
    assert!(core::ptr::eq(refs.stepper, &raw const stepper));
}

#[test]
fn dispatch_state_view_mutates_runtime_owned_flags() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let tmc: &'static crate::state::tmc::TmcChannelState = std::boxed::Box::leak(
        std::boxed::Box::new(crate::state::tmc::TmcChannelState::new()),
    );
    let stepper: &'static crate::state::stepper::StepperChannelState = std::boxed::Box::leak(
        std::boxed::Box::new(crate::state::stepper::StepperChannelState::new()),
    );

    {
        let dispatch = runtime.dispatch_state(tmc, stepper);
        *dispatch.calibrated = true;
        *dispatch.motor_enabled = true;
    }

    assert!(runtime.is_calibrated());
    assert!(runtime.is_motor_enabled());

    runtime.set_calibrated_for_test(false);
    runtime.set_motor_enabled_for_test(false);
}

#[test]
fn config_reset_runtime_state_clears_owned_flags_and_defaults() {
    let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    runtime.set_calibrated_for_test(true);
    runtime.set_motor_enabled_for_test(true);
    runtime.set_planner_velocity_scale_for_test(1234);

    runtime.reset_runtime_state();

    assert!(!runtime.is_calibrated());
    assert!(!runtime.is_motor_enabled());
    assert_eq!(runtime.planner_velocity_scale(), None);
    assert_eq!(runtime.planner_rpm_scale(), None);
}

#[test]
fn reset_runtime_state_releases_the_offset_headroom_reservation() {
    let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
    let tmc_state = crate::state::tmc::tmc_channel0();
    tmc_state
        .limits
        .store_current_limit(current_limit(2_557), Relaxed);
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    runtime.hold_offset_headroom_for_test(tmc_state, 0x0400_0000);
    assert!(tmc_state.limits.offset_headroom_reserved(Relaxed));

    runtime.reset_runtime_state();

    assert!(!tmc_state.limits.offset_headroom_reserved(Relaxed));
    assert!(!runtime.offset_headroom_engaged());
    assert_eq!(
        crate::tmc_control::current_limit::operational_limit_register(tmc_state),
        current_limit(2_557).register_value()
    );
}

#[test]
fn config_reset_channel_state_restores_known_defaults() {
    let tmc = crate::state::tmc::TmcChannelState::new();
    let stepper = crate::state::stepper::StepperChannelState::new();

    tmc.limits.store_current_limit(current_limit(99), Relaxed);
    tmc.host_config.velocity_limit_cfg.store(123, Relaxed);
    stepper.position.store(44, Relaxed);

    TmcControlRuntime::reset_channel_state(&tmc, &stepper);

    assert_eq!(tmc.limits.load_current_limit(Relaxed).raw(), 0);
    assert_eq!(tmc.host_config.velocity_limit_cfg.load(Relaxed), 500_000);
    assert_eq!(stepper.position.load(Relaxed), 0);
}

#[test]
fn queue_flush_without_signal_does_not_mutate_state() {
    let shutdown_active = AtomicBool::new(false);
    let queue_flush = AtomicBool::new(false);
    let fault_active = AtomicBool::new(true);
    let disable_signal = Signal::<CriticalSectionRawMutex, ()>::new();
    let signals = TmcControlSignals::new(
        &shutdown_active,
        &queue_flush,
        &fault_active,
        &disable_signal,
    );
    let tmc = crate::state::tmc::TmcChannelState::new();
    let stepper = crate::state::stepper::StepperChannelState::new();
    let mut runtime = TmcControlRuntime::new_for_channel(0);

    runtime.set_calibrated_for_test(true);
    runtime.set_motor_enabled_for_test(true);
    tmc.limits.store_current_limit(current_limit(88), Relaxed);
    stepper.position.store(55, Relaxed);

    let actions = runtime.poll_queue_flush(&signals, &tmc, &stepper);

    assert_no_actions(&actions);
    assert!(!queue_flush.load(Relaxed));
    assert!(runtime.is_calibrated());
    assert!(runtime.is_motor_enabled());
    assert_eq!(tmc.limits.load_current_limit(Relaxed).raw(), 88);
    assert_eq!(stepper.position.load(Relaxed), 55);
    assert!(fault_active.load(Relaxed));
}

#[test]
fn queue_flush_signal_resets_runtime_and_channel_state() {
    let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
    let shutdown_active = AtomicBool::new(false);
    let queue_flush = AtomicBool::new(false);
    let fault_active = AtomicBool::new(true);
    let disable_signal = Signal::<CriticalSectionRawMutex, ()>::new();
    let signals = TmcControlSignals::new(
        &shutdown_active,
        &queue_flush,
        &fault_active,
        &disable_signal,
    );
    let tmc = crate::state::tmc::TmcChannelState::new();
    let stepper = crate::state::stepper::StepperChannelState::new();
    let mut runtime = TmcControlRuntime::new_for_channel(0);

    runtime.set_calibrated_for_test(true);
    runtime.set_motor_enabled_for_test(true);
    tmc.limits.store_current_limit(current_limit(88), Relaxed);
    stepper.position.store(55, Relaxed);
    queue_flush.store(true, Relaxed);

    let actions = runtime.poll_queue_flush(&signals, &tmc, &stepper);

    assert!(!queue_flush.load(Relaxed));
    assert!(!runtime.is_calibrated());
    assert!(!runtime.is_motor_enabled());
    assert_eq!(tmc.limits.load_current_limit(Relaxed).raw(), 0);
    assert_eq!(stepper.position.load(Relaxed), 0);
    assert!(!fault_active.load(Relaxed));
    assert_single_stop_now(&actions);
}

#[test]
fn queue_flush_keeps_the_fault_latch_while_the_status_pin_is_asserted() {
    let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
    let shutdown_active = AtomicBool::new(false);
    let queue_flush = AtomicBool::new(false);
    let fault_active = AtomicBool::new(true);
    let disable_signal = Signal::<CriticalSectionRawMutex, ()>::new();
    let signals = TmcControlSignals::new(
        &shutdown_active,
        &queue_flush,
        &fault_active,
        &disable_signal,
    );
    let tmc = crate::state::tmc::TmcChannelState::new();
    let stepper = crate::state::stepper::StepperChannelState::new();
    let mut runtime = TmcControlRuntime::new_for_channel(0);

    stepper.position.store(55, Relaxed);
    tmc.arming.status_pin_asserted.store(true, Relaxed);
    queue_flush.store(true, Relaxed);

    let actions = runtime.poll_queue_flush(&signals, &tmc, &stepper);

    assert!(
        fault_active.load(Relaxed),
        "a flush must not retire a latch the STATUS pin still reports"
    );
    assert_eq!(stepper.position.load(Relaxed), 0);
    assert_single_stop_now(&actions);
}

#[test]
fn queue_flush_keeps_the_fault_latch_while_the_disable_signal_is_pending() {
    let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
    let shutdown_active = AtomicBool::new(false);
    let queue_flush = AtomicBool::new(false);
    let fault_active = AtomicBool::new(true);
    let disable_signal = Signal::<CriticalSectionRawMutex, ()>::new();
    disable_signal.signal(());
    let signals = TmcControlSignals::new(
        &shutdown_active,
        &queue_flush,
        &fault_active,
        &disable_signal,
    );
    let tmc = crate::state::tmc::TmcChannelState::new();
    let stepper = crate::state::stepper::StepperChannelState::new();
    let mut runtime = TmcControlRuntime::new_for_channel(0);

    stepper.position.store(55, Relaxed);
    queue_flush.store(true, Relaxed);

    let actions = runtime.poll_queue_flush(&signals, &tmc, &stepper);

    assert!(
        fault_active.load(Relaxed),
        "a flush must not retire a latch while an emergency disable is pending"
    );
    assert!(
        disable_signal.signaled(),
        "the pending disable must survive for the board's containment check"
    );
    assert_eq!(stepper.position.load(Relaxed), 0);
    assert_single_stop_now(&actions);
}

#[test]
fn pid_error_clear_request_loads_hold_settle_countdown() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let tmc = crate::state::tmc::TmcChannelState::new();

    tmc.pid_error_sums_clear.store(true, Relaxed);
    runtime.poll_pid_error_clear_request(&tmc);

    assert_eq!(
        runtime.pid_error_clear_countdown_for_test(),
        crate::tmc_control::HOLD_SETTLE_DELAY_MS
    );
}

#[test]
fn pid_error_settle_tick_waits_for_inactive_timer_then_clears() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        runtime.set_motor_enabled_for_test(true);
        tmc_state
            .motion_scale
            .configure(&stepper_state, 1_000, 3_200)
            .expect("motion scale should configure");
        tmc_state.pid_error_sums_clear.store(true, Relaxed);
        stepper_state.timer_active_mirror.store(true, Relaxed);

        let mut busy_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        runtime
            .apply_pid_error_settle_tick(
                &mut busy_tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
            )
            .await;

        assert!(!tmc_state.pid_error_sums_clear.load(Relaxed));
        assert_eq!(
            runtime.pid_error_clear_countdown_for_test(),
            crate::tmc_control::HOLD_SETTLE_DELAY_MS
        );
        assert!(busy_tmc.into_inner().writes.is_empty());

        stepper_state.timer_active_mirror.store(false, Relaxed);
        runtime.set_pid_error_clear_countdown_ms(1);
        let mut settle_tmc =
            Tmc4671Spi::new(RuntimeMockSpi::default().with_read(1_000).with_read(1_000));

        runtime
            .apply_pid_error_settle_tick(
                &mut settle_tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
            )
            .await;

        assert_eq!(runtime.pid_error_clear_countdown_for_test(), 0);
        let raw_spi = settle_tmc.into_inner();
        assert_eq!(
            raw_spi.write_attempts,
            std::vec![
                (PID_POSITION_ACTUAL.addr(), 1_000),
                (
                    PID_ERROR_PID_TORQUE_ERROR_SUM.addr.addr(),
                    u32::from(PID_ERROR_PID_TORQUE_ERROR_SUM.sub_addr),
                ),
                (PID_ERROR_PID_TORQUE_ERROR_SUM.data.addr(), 0),
                (
                    PID_ERROR_PID_FLUX_ERROR_SUM.addr.addr(),
                    u32::from(PID_ERROR_PID_FLUX_ERROR_SUM.sub_addr),
                ),
                (PID_ERROR_PID_FLUX_ERROR_SUM.data.addr(), 0),
                (
                    PID_ERROR_PID_VELOCITY_ERROR_SUM.addr.addr(),
                    u32::from(PID_ERROR_PID_VELOCITY_ERROR_SUM.sub_addr),
                ),
                (PID_ERROR_PID_VELOCITY_ERROR_SUM.data.addr(), 0),
                (
                    PID_ERROR_PID_POSITION_ERROR_SUM.addr.addr(),
                    u32::from(PID_ERROR_PID_POSITION_ERROR_SUM.sub_addr),
                ),
                (PID_ERROR_PID_POSITION_ERROR_SUM.data.addr(), 0),
                (STATUS_FLAGS.addr(), 0),
            ]
        );
    });
}
