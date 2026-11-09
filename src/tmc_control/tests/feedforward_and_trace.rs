use super::*;

#[test]
fn feedforward_tick_writes_velocity_offset_and_marks_active() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        runtime
            .seed()
            .motor_enabled(true)
            .planner_velocity_scale(84_000_000)
            .apply();
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let config = commissioning_runtime_config();
        tmc_state
            .feedforward
            .velocity_feedforward
            .store(true, Relaxed);
        tmc_state
            .feedforward
            .velocity_feedforward_gain_permille
            .store(1_000, Relaxed);
        stepper_state.interval.store(2_800, Relaxed);
        stepper_state.direction.store(false, Relaxed);
        let expected = crate::tmc::compute_planner_command_rpm_reference(
            crate::motion_scale::PlannerRpmScale::from_reduced(84_000_000, 1),
            2_800,
            false,
        ) as u32;
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut tmc,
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
            tmc.into_inner().writes,
            std::vec![(PID_VELOCITY_OFFSET.addr(), expected)]
        );
        assert!(runtime.feedforward_was_active());
        assert!(!tmc_state.feedforward.velocity_clamp_latched());
    });
}

#[test]
fn feedforward_tick_stays_suppressed_while_commissioning() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        runtime
            .seed()
            .motor_enabled(true)
            .planner_velocity_scale(84_000_000)
            .apply();
        runtime.set_commission_engine(in_flight_commission_engine());
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let config = commissioning_runtime_config();
        tmc_state
            .feedforward
            .velocity_feedforward
            .store(true, Relaxed);
        tmc_state
            .feedforward
            .velocity_feedforward_gain_permille
            .store(1_000, Relaxed);
        stepper_state.interval.store(2_800, Relaxed);
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    true,
                )
                .await,
            Ok(())
        );

        assert!(tmc.into_inner().writes.is_empty());
        assert!(!runtime.feedforward_was_active());
        assert!(
            tmc_state
                .feedforward
                .feedforward_surfaces_idle
                .load(Relaxed)
        );
    });
}

#[test]
fn feedforward_tick_clamps_velocity_offset_to_command_multiple_and_latches() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        runtime
            .seed()
            .motor_enabled(true)
            .planner_velocity_scale(84_000_000)
            .apply();
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let config = commissioning_runtime_config();
        tmc_state
            .feedforward
            .velocity_feedforward
            .store(true, Relaxed);
        tmc_state
            .feedforward
            .velocity_feedforward_gain_permille
            .store(60_000, Relaxed);
        stepper_state.interval.store(8_400_000, Relaxed);
        stepper_state.direction.store(false, Relaxed);
        let command = crate::tmc::compute_planner_command_rpm_reference(
            crate::motion_scale::PlannerRpmScale::from_reduced(84_000_000, 1),
            8_400_000,
            false,
        );
        let expected = command * i32::from(crate::tmc::VELOCITY_FF_CLAMP_K);
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    true,
                )
                .await,
            Ok(())
        );

        assert_eq!(command, 10);
        assert_eq!(
            tmc.into_inner().writes,
            std::vec![(PID_VELOCITY_OFFSET.addr(), expected as u32)]
        );
        assert!(tmc_state.feedforward.velocity_clamp_latched());
        assert_eq!(tmc_state.feedforward.velocity_clamp_count(), 1);
    });
}

#[test]
fn feedforward_tick_clears_velocity_offset_once_after_deactivation() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        runtime
            .seed()
            .motor_enabled(true)
            .planner_velocity_scale(84_000_000)
            .feedforward_was_active(true)
            .apply();
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let config = commissioning_runtime_config();
        let mut first_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut first_tmc,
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
            first_tmc.into_inner().writes,
            std::vec![(PID_VELOCITY_OFFSET.addr(), 0)]
        );
        assert!(!runtime.feedforward_was_active());

        let mut second_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut second_tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    true,
                )
                .await,
            Ok(())
        );
        assert!(second_tmc.into_inner().writes.is_empty());
    });
}

#[test]
fn feedforward_tick_retries_failed_velocity_offset_clear() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        runtime
            .seed()
            .motor_enabled(true)
            .planner_velocity_scale(84_000_000)
            .apply();
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let config = commissioning_runtime_config();
        tmc_state
            .feedforward
            .velocity_feedforward
            .store(true, Relaxed);
        tmc_state
            .feedforward
            .velocity_feedforward_gain_permille
            .store(1_000, Relaxed);
        stepper_state.interval.store(2_800, Relaxed);
        stepper_state.interval_add.store(-10, Relaxed);
        stepper_state.direction.store(false, Relaxed);
        let mut active_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut active_tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    false,
                )
                .await,
            Ok(())
        );
        let active_writes = active_tmc.into_inner().writes;
        assert_eq!(active_writes.len(), 1);
        let active_offset = active_writes[0].1.cast_signed();
        assert_ne!(active_offset, 0);
        assert!(runtime.feedforward_was_active());
        assert_eq!(runtime.trace_state().cached_velocity_offset, active_offset);

        tmc_state
            .feedforward
            .velocity_feedforward
            .store(false, Relaxed);
        let mut failed_tmc =
            Tmc4671Spi::new(RuntimeMockSpi::default().fail_writes_to(PID_VELOCITY_OFFSET.addr()));

        let failed_tick = runtime
            .apply_feedforward_tick(
                &mut failed_tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
                &config,
                false,
                false,
                false,
            )
            .await;

        assert_eq!(failed_tick, Err(()));
        assert!(runtime.feedforward_was_active());
        assert_eq!(runtime.trace_state().cached_velocity_offset, active_offset);

        let mut retry_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut retry_tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    false,
                )
                .await,
            Ok(())
        );
        assert_eq!(
            retry_tmc.into_inner().writes,
            std::vec![(PID_VELOCITY_OFFSET.addr(), 0)]
        );
        assert!(!runtime.feedforward_was_active());
        assert_eq!(runtime.trace_state().cached_velocity_offset, 0);

        let mut inactive_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut inactive_tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    false,
                )
                .await,
            Ok(())
        );
        assert!(inactive_tmc.into_inner().writes.is_empty());
    });
}

#[test]
fn feedforward_tick_retries_failed_torque_flux_offset_clear() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        runtime
            .seed()
            .motor_enabled(true)
            .planner_velocity_scale(84_000_000)
            .apply();
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let config = commissioning_runtime_config();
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
                .apply_feedforward_tick(
                    &mut active_tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    true,
                )
                .await,
            Ok(())
        );
        let active_writes = active_tmc.into_inner().writes;
        assert_eq!(active_writes.len(), 2);
        assert_eq!(active_writes[0].0, PID_TORQUE_FLUX_LIMITS.addr());
        assert_eq!(active_writes[1].0, PID_TORQUE_FLUX_OFFSET.addr());
        let active_offset = i32::from(((active_writes[1].1 >> 16) as u16).cast_signed());
        assert_ne!(active_offset, 0);
        assert!(runtime.torque_flux_offset_was_active_for_test());
        let (active_gain, active_flags) = {
            let trace = runtime.trace_state();
            assert_eq!(trace.cached_accel_torque_offset, active_offset);
            assert_ne!(trace.cached_accel_gain_permille, 0);
            assert_ne!(trace.cached_accel_flags, 0);
            (trace.cached_accel_gain_permille, trace.cached_accel_flags)
        };

        tmc_state
            .feedforward
            .accel_feedforward
            .store(false, Relaxed);
        let mut failed_tmc = Tmc4671Spi::new(
            RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_OFFSET.addr()),
        );

        let failed_tick = runtime
            .apply_feedforward_tick(
                &mut failed_tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
                &config,
                false,
                false,
                true,
            )
            .await;

        assert_eq!(failed_tick, Err(()));
        assert!(runtime.torque_flux_offset_was_active_for_test());
        assert_eq!(
            runtime.trace_state().cached_accel_torque_offset,
            active_offset
        );
        assert_eq!(
            runtime.trace_state().cached_accel_gain_permille,
            active_gain
        );
        assert_eq!(runtime.trace_state().cached_accel_flags, active_flags);

        let mut retry_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut retry_tmc,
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
            retry_tmc.into_inner().writes,
            std::vec![
                (PID_TORQUE_FLUX_OFFSET.addr(), 0),
                (PID_TORQUE_FLUX_LIMITS.addr(), 10_000)
            ]
        );
        assert!(!runtime.torque_flux_offset_was_active_for_test());
        assert_eq!(runtime.trace_state().cached_accel_torque_offset, 0);
        assert_eq!(runtime.trace_state().cached_accel_gain_permille, 0);
        assert_eq!(runtime.trace_state().cached_accel_flags, 0);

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
        assert!(
            !inactive_tmc
                .into_inner()
                .attempted_write_to(PID_TORQUE_FLUX_OFFSET)
        );
    });
}

#[test]
fn feedforward_tick_skips_unchanged_velocity_offset_write() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        runtime
            .seed()
            .motor_enabled(true)
            .planner_velocity_scale(84_000_000)
            .apply();
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let config = commissioning_runtime_config();
        tmc_state
            .feedforward
            .velocity_feedforward
            .store(true, Relaxed);
        tmc_state
            .feedforward
            .velocity_feedforward_gain_permille
            .store(1_000, Relaxed);
        stepper_state.interval.store(2_800, Relaxed);
        stepper_state.direction.store(false, Relaxed);
        let mut first_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut first_tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    true,
                )
                .await,
            Ok(())
        );
        assert_eq!(first_tmc.into_inner().writes.len(), 1);

        let mut second_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut second_tmc,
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
            second_tmc.into_inner().writes.is_empty(),
            "constant cruise must not rewrite an unchanged velocity offset"
        );
    });
}

#[test]
fn feedforward_tick_retries_velocity_offset_after_a_failed_change() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        runtime
            .seed()
            .motor_enabled(true)
            .planner_velocity_scale(84_000_000)
            .apply();
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let config = commissioning_runtime_config();
        tmc_state
            .feedforward
            .velocity_feedforward
            .store(true, Relaxed);
        tmc_state
            .feedforward
            .velocity_feedforward_gain_permille
            .store(1_000, Relaxed);
        stepper_state.interval.store(2_800, Relaxed);
        stepper_state.direction.store(false, Relaxed);
        let mut first_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        runtime
            .apply_feedforward_tick(
                &mut first_tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
                &config,
                false,
                false,
                true,
            )
            .await
            .expect("first tick applies the initial offset");
        let first_offset = first_tmc.into_inner().writes[0].1;

        stepper_state.interval.store(1_400, Relaxed);
        let mut failed_tmc =
            Tmc4671Spi::new(RuntimeMockSpi::default().fail_writes_to(PID_VELOCITY_OFFSET.addr()));
        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut failed_tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    true,
                )
                .await,
            Ok(()),
            "active-tick writes stay best-effort; only inactive-transition clears propagate errors"
        );
        assert_eq!(failed_tmc.into_inner().write_attempts.len(), 1);

        let mut retry_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut retry_tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    true,
                )
                .await,
            Ok(())
        );
        let retry_writes = retry_tmc.into_inner().writes;
        assert_eq!(
            retry_writes.len(),
            1,
            "a failed write must leave the cache invalid so the changed value is retried"
        );
        assert_ne!(retry_writes[0].1, first_offset);
    });
}

#[test]
fn feedforward_tick_skips_unchanged_torque_flux_offset_write() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        runtime
            .seed()
            .motor_enabled(true)
            .planner_velocity_scale(84_000_000)
            .apply();
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let config = commissioning_runtime_config();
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
        let mut first_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut first_tmc,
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
            first_tmc
                .into_inner()
                .writes
                .iter()
                .filter(|(addr, _)| *addr == PID_TORQUE_FLUX_OFFSET.addr())
                .count(),
            1
        );

        let mut second_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut second_tmc,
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
            second_tmc.into_inner().writes.is_empty(),
            "steady acceleration must not rewrite an unchanged torque/flux offset"
        );
    });
}

#[test]
fn feedforward_tick_retries_torque_flux_offset_after_a_failed_change() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        runtime
            .seed()
            .motor_enabled(true)
            .planner_velocity_scale(84_000_000)
            .apply();
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let config = commissioning_runtime_config();
        tmc_state.feedforward.accel_feedforward.store(true, Relaxed);
        tmc_state
            .feedforward
            .accel_feedforward_accel_gain_permille
            .store(1_000, Relaxed);
        tmc_state
            .feedforward
            .accel_feedforward_decel_gain_permille
            .store(200, Relaxed);
        tmc_state
            .limits
            .store_current_limit(current_limit(10_000), Relaxed);
        stepper_state.interval.store(2_800, Relaxed);
        stepper_state.interval_add.store(-10, Relaxed);
        let mut first_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        runtime
            .apply_feedforward_tick(
                &mut first_tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
                &config,
                false,
                false,
                true,
            )
            .await
            .expect("first tick applies the initial offset");
        let first_offset = first_tmc
            .into_inner()
            .writes
            .iter()
            .find(|(addr, _)| *addr == PID_TORQUE_FLUX_OFFSET.addr())
            .expect("the first tick writes an offset")
            .1;

        stepper_state.interval_add.store(10, Relaxed);
        let mut failed_tmc = Tmc4671Spi::new(
            RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_OFFSET.addr()),
        );
        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut failed_tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    true,
                )
                .await,
            Ok(()),
            "active-tick writes stay best-effort; only inactive-transition clears propagate errors"
        );
        assert_eq!(failed_tmc.into_inner().write_attempts.len(), 1);

        let mut retry_tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut retry_tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    true,
                )
                .await,
            Ok(())
        );
        let retry_writes = retry_tmc.into_inner().writes;
        assert_eq!(
            retry_writes.len(),
            1,
            "a failed write must leave the cache invalid so the changed value is retried"
        );
        assert_ne!(retry_writes[0].1, first_offset);
    });
}

#[test]
fn feedforward_fast_tick_skips_torque_flux_offset_slow_work() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        runtime
            .seed()
            .motor_enabled(true)
            .planner_velocity_scale(84_000_000)
            .apply();
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let config = commissioning_runtime_config();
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
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        assert_eq!(
            runtime
                .apply_feedforward_tick(
                    &mut tmc,
                    TmcControlStateRefs::new(&tmc_state, &stepper_state),
                    &config,
                    false,
                    false,
                    false,
                )
                .await,
            Ok(())
        );

        assert!(!tmc.into_inner().attempted_write_to(PID_TORQUE_FLUX_OFFSET));
    });
}

#[test]
fn command_velocity_reference_zeroes_when_reset_is_requested() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let tmc = crate::state::tmc::TmcChannelState::new();
    let stepper = crate::state::stepper::StepperChannelState::new();
    runtime
        .seed()
        .motor_enabled(true)
        .planner_velocity_scale(84_000_000)
        .apply();
    stepper.interval.store(2_800, Relaxed);
    stepper.direction.store(false, Relaxed);

    let reference =
        runtime.command_velocity_reference(TmcControlStateRefs::new(&tmc, &stepper), false, true);

    assert_eq!(reference, 0);
}

#[test]
fn command_velocity_reference_can_use_single_consumed_reset_latch() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let tmc = crate::state::tmc::TmcChannelState::new();
    let stepper = crate::state::stepper::StepperChannelState::new();
    runtime
        .seed()
        .motor_enabled(true)
        .planner_velocity_scale(84_000_000)
        .apply();
    tmc.feedforward.feedforward_reset.store(true, Relaxed);
    stepper.interval.store(2_800, Relaxed);
    stepper.direction.store(false, Relaxed);

    let reset = tmc.feedforward.feedforward_reset.swap(false, Relaxed);
    let reference =
        runtime.command_velocity_reference(TmcControlStateRefs::new(&tmc, &stepper), false, reset);

    assert!(reset);
    assert_eq!(reference, 0);
    assert!(!tmc.feedforward.feedforward_reset.load(Relaxed));
}

#[test]
fn command_velocity_reference_uses_motion_when_reset_false() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let tmc = crate::state::tmc::TmcChannelState::new();
    let stepper = crate::state::stepper::StepperChannelState::new();
    runtime
        .seed()
        .motor_enabled(true)
        .planner_velocity_scale(84_000_000)
        .apply();
    stepper.interval.store(2_800, Relaxed);
    stepper.direction.store(false, Relaxed);

    let reference =
        runtime.command_velocity_reference(TmcControlStateRefs::new(&tmc, &stepper), false, false);

    assert_eq!(
        reference,
        crate::tmc::compute_planner_command_velocity_reference(
            crate::motion_scale::PlannerVelocityScale::from_reduced(84_000_000, 1),
            2_800,
            false,
        )
    );
}

#[test]
fn command_velocity_reference_zeroes_when_runtime_inactive() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let tmc = crate::state::tmc::TmcChannelState::new();
    let stepper = crate::state::stepper::StepperChannelState::new();
    runtime.seed().planner_velocity_scale(84_000_000).apply();
    stepper.interval.store(2_800, Relaxed);
    stepper.direction.store(false, Relaxed);

    let reference =
        runtime.command_velocity_reference(TmcControlStateRefs::new(&tmc, &stepper), false, false);

    assert_eq!(reference, 0);
}

#[test]
fn planner_velocity_scale_accessors_round_trip() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    assert_eq!(runtime.planner_velocity_scale(), None);
    assert_eq!(runtime.planner_rpm_scale(), None);
    runtime.seed().planner_velocity_scale(123_456).apply();
    assert_eq!(
        runtime.planner_velocity_scale(),
        Some(crate::motion_scale::PlannerVelocityScale::from_reduced(
            123_456, 1
        ))
    );
    assert_eq!(
        runtime.planner_rpm_scale(),
        Some(crate::motion_scale::PlannerRpmScale::from_reduced(
            123_456, 1
        ))
    );
}

#[test]
fn trace_tick_returns_sample_before_incremented_control_tick() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);

    let tick = runtime.advance_trace_tick();

    assert_eq!(tick.sample_tick, 0);
    assert_eq!(tick.control_tick, 1);
    assert!(!tick.status_detail_due);
    assert!(!tick.metadata_due);
}

#[test]
fn trace_tick_marks_status_detail_due_at_100() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    runtime.seed().trace_control_tick(99).apply();

    let tick = runtime.advance_trace_tick();

    assert_eq!(tick.sample_tick, 99);
    assert_eq!(tick.control_tick, 100);
    assert!(tick.status_detail_due);
    assert!(!tick.metadata_due);
}

#[test]
fn trace_tick_marks_metadata_due_at_1000() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    runtime.seed().trace_control_tick(999).apply();

    let tick = runtime.advance_trace_tick();

    assert_eq!(tick.sample_tick, 999);
    assert_eq!(tick.control_tick, 1000);
    assert!(tick.status_detail_due);
    assert!(tick.metadata_due);
}
