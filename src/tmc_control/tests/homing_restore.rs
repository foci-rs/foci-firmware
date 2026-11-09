use super::*;

#[test]
fn homing_detect_sets_latch_after_persistence() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let mut tmc = Tmc4671Spi::new(
            RuntimeMockSpi::default()
                .with_read(1000)
                .with_read(950)
                .with_read(1000)
                .with_read(850)
                .with_read(1000)
                .with_read(850),
        );
        let refs = TmcControlStateRefs::new(&tmc_state, &stepper_state);
        runtime
            .apply_homing_channel_tick(
                &mut tmc,
                refs,
                &homing_runtime_config(),
                1,
                due_homing_window(),
            )
            .await;

        assert_eq!(
            runtime
                .apply_homing_channel_tick(
                    &mut tmc,
                    refs,
                    &homing_runtime_config(),
                    2,
                    due_homing_window()
                )
                .await,
            HomingMaintenanceResult::ReadyToAdvance
        );
        assert!(!tmc_state.homing.stall_latched.load(Relaxed));
        runtime
            .apply_homing_channel_tick(
                &mut tmc,
                refs,
                &homing_runtime_config(),
                2,
                due_homing_window(),
            )
            .await;
        assert!(!tmc_state.homing.stall_latched.load(Relaxed));
        runtime
            .apply_homing_channel_tick(
                &mut tmc,
                refs,
                &homing_runtime_config(),
                2,
                due_homing_window(),
            )
            .await;
        assert!(tmc_state.homing.stall_latched.load(Relaxed));

        let spi = tmc.into_inner();
        assert!(spi.read_requested(PID_POSITION_TARGET));
        assert!(spi.read_requested(PID_POSITION_ACTUAL));
    });
}

#[test]
fn homing_restore_writes_run_current_and_publishes_result() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let mut tmc = Tmc4671Spi::new(
            RuntimeMockSpi::default()
                .with_read(1000)
                .with_read(0)
                .with_read(1000)
                .with_read(0),
        );
        let refs = TmcControlStateRefs::new(&tmc_state, &stepper_state);
        runtime
            .apply_homing_channel_tick(
                &mut tmc,
                refs,
                &homing_runtime_config(),
                1,
                due_homing_window(),
            )
            .await;
        runtime
            .apply_homing_channel_tick(
                &mut tmc,
                refs,
                &homing_runtime_config(),
                2,
                due_homing_window(),
            )
            .await;
        runtime
            .apply_homing_channel_tick(
                &mut tmc,
                refs,
                &homing_runtime_config(),
                2,
                due_homing_window(),
            )
            .await;

        let result = runtime
            .apply_homing_channel_tick(
                &mut tmc,
                refs,
                &homing_runtime_config(),
                3,
                due_homing_window(),
            )
            .await;

        assert_eq!(result, HomingMaintenanceResult::ReadyToAdvance);
        let run_limit = tmc_state
            .limits
            .load_current_limit(Relaxed)
            .register_value();
        assert_eq!(
            tmc.into_inner().writes.last(),
            Some(&(PID_TORQUE_FLUX_LIMITS.addr(), run_limit))
        );
        assert!(!tmc_state.homing.homing_clamp_active.load(Relaxed));
        assert!(!tmc_state.homing.stall_latched.load(Relaxed));
        assert!(tmc_state.homing.stall_result_latched.load(Relaxed));
        assert_eq!(tmc_state.homing.stall_peak_error_units.load(Relaxed), 1000);
        assert_eq!(tmc_state.homing.stall_trigger_tick.load(Relaxed), 2);
        assert_eq!(tmc_state.homing.stall_trigger_path.load(Relaxed), 1);
        assert!(!runtime.stall_detector_armed_for_test());
        assert_eq!(
            tmc_state.homing.stall_peak_margin_delta_units.load(Relaxed),
            0
        );
    });
}

#[test]
fn homing_restore_failure_retries_then_fails_closed() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let refs = TmcControlStateRefs::new(&tmc_state, &stepper_state);
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        runtime
            .apply_homing_channel_tick(
                &mut tmc,
                refs,
                &homing_runtime_config(),
                1,
                due_homing_window(),
            )
            .await;
        let mut tmc = Tmc4671Spi::new(
            RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_LIMITS.addr()),
        );

        let first = runtime
            .apply_homing_channel_tick(
                &mut tmc,
                refs,
                &homing_runtime_config(),
                3,
                due_homing_window(),
            )
            .await;
        let second = runtime
            .apply_homing_channel_tick(
                &mut tmc,
                refs,
                &homing_runtime_config(),
                3,
                due_homing_window(),
            )
            .await;

        assert_eq!(first, HomingMaintenanceResult::RetryCurrentState);
        assert_eq!(second, HomingMaintenanceResult::FailClosed);
        assert!(
            tmc_state.homing.homing_clamp_active.load(Relaxed),
            "clamp stays flagged until a successful restore or the board disable path"
        );
    });
}

#[test]
fn advance_homing_state_after_channels_waits_for_all_channels() {
    let homing_state = core::sync::atomic::AtomicU8::new(1);
    let homing_triggered = core::sync::atomic::AtomicU8::new(0xFF);
    let homing_reenter = core::sync::atomic::AtomicBool::new(false);
    let homing = TmcControlHomingRefs::new(&homing_state, &homing_triggered, &homing_reenter);

    TmcControlRuntime::advance_homing_state_after_channels_ref(&homing, 1, false);
    assert_eq!(homing_state.load(Relaxed), 1);

    let homing = TmcControlHomingRefs::new(&homing_state, &homing_triggered, &homing_reenter);
    TmcControlRuntime::advance_homing_state_after_channels_ref(&homing, 1, true);
    assert_eq!(homing_state.load(Relaxed), 2);

    let homing = TmcControlHomingRefs::new(&homing_state, &homing_triggered, &homing_reenter);
    TmcControlRuntime::advance_homing_state_after_channels_ref(&homing, 2, true);
    assert_eq!(homing_state.load(Relaxed), 2);

    homing_triggered.store(0, Relaxed);
    let homing = TmcControlHomingRefs::new(&homing_state, &homing_triggered, &homing_reenter);
    TmcControlRuntime::advance_homing_state_after_channels_ref(&homing, 2, true);
    assert_eq!(homing_state.load(Relaxed), 3);

    let homing = TmcControlHomingRefs::new(&homing_state, &homing_triggered, &homing_reenter);
    TmcControlRuntime::advance_homing_state_after_channels_ref(&homing, 3, true);
    assert_eq!(homing_state.load(Relaxed), 0);
}

#[test]
fn advance_homing_state_does_not_regress_a_move_the_host_already_ended() {
    // The group opened while state 1 was preparing; before it finalized, the
    // endstop fired and the host's trsync_trigger handed the move to restore.
    let homing_state = core::sync::atomic::AtomicU8::new(3);
    let homing_triggered = core::sync::atomic::AtomicU8::new(0xFF);
    let homing_reenter = core::sync::atomic::AtomicBool::new(false);

    let homing = TmcControlHomingRefs::new(&homing_state, &homing_triggered, &homing_reenter);
    TmcControlRuntime::advance_homing_state_after_channels_ref(&homing, 1, true);
    assert_eq!(
        homing_state.load(Relaxed),
        3,
        "a stale state-1 snapshot must not pull a finished move back to 2"
    );

    // Same for a stale state-2 snapshot whose trigger latch is still set.
    homing_triggered.store(5, Relaxed);
    let homing = TmcControlHomingRefs::new(&homing_state, &homing_triggered, &homing_reenter);
    TmcControlRuntime::advance_homing_state_after_channels_ref(&homing, 2, true);
    assert_eq!(homing_state.load(Relaxed), 3);
}

#[test]
fn advance_homing_state_re_enters_preparation_after_a_restore_with_a_queued_pass() {
    let homing_state = core::sync::atomic::AtomicU8::new(3);
    let homing_triggered = core::sync::atomic::AtomicU8::new(0xFF);
    let homing_reenter = core::sync::atomic::AtomicBool::new(true);

    let homing = TmcControlHomingRefs::new(&homing_state, &homing_triggered, &homing_reenter);
    TmcControlRuntime::advance_homing_state_after_channels_ref(&homing, 3, false);
    assert_eq!(
        homing_state.load(Relaxed),
        3,
        "an unfinished restore keeps waiting"
    );
    assert!(homing_reenter.load(Relaxed));

    let homing = TmcControlHomingRefs::new(&homing_state, &homing_triggered, &homing_reenter);
    TmcControlRuntime::advance_homing_state_after_channels_ref(&homing, 3, true);
    assert_eq!(
        homing_state.load(Relaxed),
        1,
        "the pass that registered during the restore gets its own preparation"
    );
    assert!(!homing_reenter.load(Relaxed));
}

#[test]
fn restore_leaves_state_3_before_consuming_the_re_entry_flag() {
    let homing_state = core::sync::atomic::AtomicU8::new(3);
    let homing_triggered = core::sync::atomic::AtomicU8::new(0xFF);
    let homing_reenter = core::sync::atomic::AtomicBool::new(false);

    let homing = TmcControlHomingRefs::new(&homing_state, &homing_triggered, &homing_reenter);
    TmcControlRuntime::advance_homing_state_after_channels_ref(&homing, 3, true);
    assert_eq!(homing_state.load(Relaxed), 0);

    let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
    crate::state::trsync::HOMING_STATE.store(0, Relaxed);
    crate::state::trsync::HOMING_REENTER_PENDING.store(false, Relaxed);
    assert!(
        crate::state::trsync::begin_homing_preparation(900),
        "a registration that arrives once state 3 is gone takes the idle path directly"
    );
    assert!(!crate::state::trsync::HOMING_REENTER_PENDING.load(Relaxed));
    crate::state::trsync::HOMING_STATE.store(0, Relaxed);

    homing_state.store(3, Relaxed);
    homing_reenter.store(true, Relaxed);
    let homing = TmcControlHomingRefs::new(&homing_state, &homing_triggered, &homing_reenter);
    TmcControlRuntime::advance_homing_state_after_channels_ref(&homing, 3, true);
    assert_eq!(
        homing_state.load(Relaxed),
        1,
        "a registration that arrived while state 3 was still held is promoted after the exchange"
    );
    assert!(!homing_reenter.load(Relaxed));

    homing_state.store(0, Relaxed);
    homing_reenter.store(true, Relaxed);
    let homing = TmcControlHomingRefs::new(&homing_state, &homing_triggered, &homing_reenter);
    TmcControlRuntime::advance_homing_state_after_channels_ref(&homing, 3, true);
    assert_eq!(
        homing_state.load(Relaxed),
        0,
        "a stale snapshot never re-enters from idle"
    );
    assert!(
        homing_reenter.load(Relaxed),
        "the flag is left for the path that owns the state"
    );
}
