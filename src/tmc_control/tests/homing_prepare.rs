use super::*;

#[test]
fn homing_prepare_fails_closed_without_a_motion_scale() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        tmc_state.motion_scale.clear(&stepper_state);
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = runtime
            .apply_homing_channel_tick(
                &mut tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
                &homing_runtime_config(),
                1,
                due_homing_window(),
            )
            .await;

        assert_eq!(result, HomingMaintenanceResult::FailClosed);
        let writes = tmc.into_inner().writes;
        assert!(
            !writes
                .iter()
                .any(|(addr, _)| *addr == PID_TORQUE_FLUX_LIMITS.addr())
        );
        assert!(!tmc_state.homing.homing_clamp_active.load(Relaxed));
        assert!(!runtime.stall_detector_armed_for_test());
    });
}

#[test]
fn homing_prepare_clamps_torque_limit_and_arms_detector() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = runtime
            .apply_homing_channel_tick(
                &mut tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
                &homing_runtime_config(),
                1,
                due_homing_window(),
            )
            .await;

        assert_eq!(result, HomingMaintenanceResult::ReadyToAdvance);
        let expected_limit = homing_limit_for(700).register_value();
        let writes = tmc.into_inner().writes;
        assert!(writes.contains(&(PID_TORQUE_FLUX_LIMITS.addr(), expected_limit)));
        assert!(tmc_state.homing.homing_clamp_active.load(Relaxed));
        assert!(!tmc_state.homing.stall_latched.load(Relaxed));
        assert!(runtime.stall_detector_armed_for_test());
        assert_eq!(
            tmc_state.limits.load_current_limit(Relaxed).raw(),
            homing_limit_for(2300).raw(),
            "clamp must not overwrite the stored run current"
        );
    });
}

#[test]
fn homing_clamp_due_opens_a_fixed_lead_before_the_start_clock() {
    let clock_freq = 84_000_000;
    let lead = homing_clamp_lead_ticks(clock_freq);
    assert_eq!(lead, 336_000, "4 ms lead at 84 MHz");
    let start = 10_000_000;
    let window = |now| HomingClockWindow { now, start };
    assert!(!homing_clamp_due(window(start - lead - 1), clock_freq));
    assert!(homing_clamp_due(window(start - lead), clock_freq));
    assert!(homing_clamp_due(window(start + 5), clock_freq));
    let wrapped = HomingClockWindow {
        now: u32::MAX - 100,
        start: lead + 50,
    };
    assert!(!homing_clamp_due(wrapped, clock_freq));
}

#[test]
fn homing_state_1_defers_the_clamp_until_the_start_window_opens() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        let refs = TmcControlStateRefs::new(&tmc_state, &stepper_state);
        let config = homing_runtime_config();
        let lead = homing_clamp_lead_ticks(config.clock_freq);
        let start = 50_000_000;

        let early = HomingClockWindow {
            now: start - lead - 1_000,
            start,
        };
        let deferred = runtime
            .apply_homing_channel_tick(&mut tmc, refs, &config, 1, early)
            .await;

        assert_eq!(deferred, HomingMaintenanceResult::Deferred);
        assert!(
            tmc.inner().writes.is_empty(),
            "no register may change while the previous move is still running"
        );
        assert!(!tmc_state.homing.homing_clamp_active.load(Relaxed));
        assert!(!runtime.stall_detector_armed_for_test());

        let due = HomingClockWindow {
            now: start - lead,
            start,
        };
        let applied = runtime
            .apply_homing_channel_tick(&mut tmc, refs, &config, 1, due)
            .await;

        assert_eq!(applied, HomingMaintenanceResult::ReadyToAdvance);
        assert!(tmc_state.homing.homing_clamp_active.load(Relaxed));
        assert!(runtime.stall_detector_armed_for_test());
    });
}

#[test]
fn homing_state_1_deferral_does_not_consume_the_retry_budget() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        let refs = TmcControlStateRefs::new(&tmc_state, &stepper_state);
        let config = homing_runtime_config();
        let start = 50_000_000;
        let early = HomingClockWindow {
            now: start - homing_clamp_lead_ticks(config.clock_freq) - 1,
            start,
        };

        for _ in 0..(HOMING_CLAMP_MAX_RETRIES + 2) {
            let result = runtime
                .apply_homing_channel_tick(&mut tmc, refs, &config, 1, early)
                .await;
            assert_eq!(result, HomingMaintenanceResult::Deferred);
        }
        assert_eq!(runtime.homing_state_1_retries_for_test(), 0);
    });
}

#[test]
fn homing_prepare_without_homing_current_leaves_limit_alone() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        tmc_state.homing.homing_current_ma.store(0, Relaxed);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = runtime
            .apply_homing_channel_tick(
                &mut tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
                &homing_runtime_config(),
                1,
                due_homing_window(),
            )
            .await;

        assert_eq!(result, HomingMaintenanceResult::ReadyToAdvance);
        assert!(!tmc.into_inner().attempted_write_to(PID_TORQUE_FLUX_LIMITS));
        assert!(!tmc_state.homing.homing_clamp_active.load(Relaxed));
        assert!(!runtime.stall_detector_armed_for_test());
    });
}

#[test]
fn homing_prepare_fails_closed_for_stall_endstop_without_current() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        tmc_state.homing.homing_current_ma.store(0, Relaxed);
        tmc_state
            .homing
            .stall_endstop_configured
            .store(true, Relaxed);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = runtime
            .apply_homing_channel_tick(
                &mut tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
                &homing_runtime_config(),
                1,
                due_homing_window(),
            )
            .await;

        assert_eq!(result, HomingMaintenanceResult::FailClosed);
        assert!(!tmc_state.homing.homing_clamp_active.load(Relaxed));
    });
}

#[test]
fn homing_prepare_fails_closed_when_not_armed_for_steps() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        runtime.seed().calibrated(false).apply();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = runtime
            .apply_homing_channel_tick(
                &mut tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
                &homing_runtime_config(),
                1,
                due_homing_window(),
            )
            .await;

        assert_eq!(result, HomingMaintenanceResult::FailClosed);
        assert!(!tmc.into_inner().attempted_write_to(PID_TORQUE_FLUX_LIMITS));
        assert!(!tmc_state.homing.homing_clamp_active.load(Relaxed));
    });
}

#[test]
fn homing_prepare_fails_closed_when_homing_current_not_below_run_current() {
    pollster::block_on(async {
        for homing_ma in [2300u32, 3000] {
            let mut runtime = TmcControlRuntime::new_for_channel(0);
            let tmc_state = homing_state(&mut runtime);
            tmc_state.homing.homing_current_ma.store(homing_ma, Relaxed);
            let stepper_state = crate::state::stepper::StepperChannelState::new();
            let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

            let result = runtime
                .apply_homing_channel_tick(
                    &mut tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &homing_runtime_config(),
                    1,
                    due_homing_window(),
                )
                .await;

            assert_eq!(result, HomingMaintenanceResult::FailClosed);
            assert!(!tmc.into_inner().attempted_write_to(PID_TORQUE_FLUX_LIMITS));
            assert!(!tmc_state.homing.homing_clamp_active.load(Relaxed));
        }
    });
}

#[test]
fn homing_shutdown_quiesce_drops_detector_and_retry_state() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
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
        assert!(runtime.stall_detector_armed_for_test());

        let _ = runtime.prepare_shutdown_quiesce();

        assert!(!runtime.stall_detector_armed_for_test());
    });
}

#[test]
fn homing_state_forced_idle_drops_detector_and_clamp_flag() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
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
        tmc_state.homing.stall_latched.store(true, Relaxed);
        assert!(tmc_state.homing.homing_clamp_active.load(Relaxed));

        let result = runtime
            .apply_homing_channel_tick(
                &mut tmc,
                refs,
                &homing_runtime_config(),
                0,
                due_homing_window(),
            )
            .await;

        assert_eq!(result, HomingMaintenanceResult::ReadyToAdvance);
        assert!(!runtime.stall_detector_armed_for_test());
        assert!(!tmc_state.homing.homing_clamp_active.load(Relaxed));
        assert!(!tmc_state.homing.stall_latched.load(Relaxed));
    });
}

#[test]
fn homing_state_1_clamp_write_failure_retries_twice_then_fails_closed() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let refs = TmcControlStateRefs::new(&tmc_state, &stepper_state);
        let mut tmc = Tmc4671Spi::new(
            RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_LIMITS.addr()),
        );

        assert_eq!(
            three_homing_state_1_attempts(&mut runtime, &mut tmc, refs).await,
            expected_exhausted_homing_state_1_budget()
        );
        assert!(!tmc_state.homing.homing_clamp_active.load(Relaxed));
        assert!(!runtime.stall_detector_armed_for_test());
    });
}

#[test]
fn homing_state_1_mixed_failure_causes_share_one_retry_budget() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let refs = TmcControlStateRefs::new(&tmc_state, &stepper_state);
        tmc_state.host_config.corrupt_outer_gain_for_test(0x8000);
        let mut outer_gain_failure = Tmc4671Spi::new(RuntimeMockSpi::default());
        let first = homing_tick(&mut runtime, &mut outer_gain_failure, refs, 1).await;

        tmc_state
            .host_config
            .store_outer_gains(crate::pid::test_outer_gains(123, 0, 1152, 0), Relaxed);
        let mut clamp_write_failure = Tmc4671Spi::new(
            RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_LIMITS.addr()),
        );
        let second = homing_tick(&mut runtime, &mut clamp_write_failure, refs, 1).await;

        tmc_state.host_config.corrupt_outer_gain_for_test(0x8000);
        let third = homing_tick(&mut runtime, &mut outer_gain_failure, refs, 1).await;

        assert_eq!(first, HomingMaintenanceResult::RetryCurrentState);
        assert_eq!(second, HomingMaintenanceResult::RetryCurrentState);
        assert_eq!(third, HomingMaintenanceResult::FailClosed);
    });
}

#[test]
fn homing_state_1_success_resets_its_retry_budget() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let refs = TmcControlStateRefs::new(&tmc_state, &stepper_state);
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        tmc_state.host_config.corrupt_outer_gain_for_test(0x8000);

        for _ in 0..2 {
            assert_eq!(
                homing_tick(&mut runtime, &mut tmc, refs, 1).await,
                HomingMaintenanceResult::RetryCurrentState
            );
        }

        tmc_state
            .host_config
            .store_outer_gains(crate::pid::test_outer_gains(123, 0, 1152, 0), Relaxed);
        assert_eq!(
            homing_tick(&mut runtime, &mut tmc, refs, 1).await,
            HomingMaintenanceResult::ReadyToAdvance
        );

        tmc_state.host_config.corrupt_outer_gain_for_test(0x8000);
        assert_eq!(
            three_homing_state_1_attempts(&mut runtime, &mut tmc, refs).await,
            expected_exhausted_homing_state_1_budget()
        );
    });
}

#[test]
fn homing_state_1_attempts_preserve_state_3_retry_budget() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = homing_state(&mut runtime);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let refs = TmcControlStateRefs::new(&tmc_state, &stepper_state);
        let mut successful_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        assert_eq!(
            homing_tick(&mut runtime, &mut successful_tmc, refs, 1).await,
            HomingMaintenanceResult::ReadyToAdvance
        );

        let mut restore_failure = Tmc4671Spi::new(
            RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_LIMITS.addr()),
        );
        assert_eq!(
            homing_tick(&mut runtime, &mut restore_failure, refs, 1).await,
            HomingMaintenanceResult::RetryCurrentState
        );

        assert_eq!(
            homing_tick(&mut runtime, &mut restore_failure, refs, 3).await,
            HomingMaintenanceResult::RetryCurrentState
        );

        let mut successful_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        assert_eq!(
            homing_tick(&mut runtime, &mut successful_tmc, refs, 1).await,
            HomingMaintenanceResult::ReadyToAdvance
        );

        assert_eq!(
            homing_tick(&mut runtime, &mut restore_failure, refs, 3).await,
            HomingMaintenanceResult::FailClosed
        );
    });
}
