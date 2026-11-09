use super::*;

#[test]
fn homing_channel_tick_suppresses_position_i_without_global_advance() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        tmc_state
            .host_config
            .store_outer_gains(crate::pid::test_outer_gains(123, 0, 1152, 0), Relaxed);
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = runtime
            .apply_homing_channel_tick(
                &mut tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
                &commissioning_runtime_config(),
                1,
                due_homing_window(),
            )
            .await;

        assert_eq!(result, HomingMaintenanceResult::ReadyToAdvance);
        assert_eq!(
            tmc.into_inner().writes,
            std::vec![(PID_POSITION_P_POSITION_I.addr(), 123u32 << 16)]
        );
    });
}

#[test]
fn homing_channel_tick_preserves_openffboard_ungated_suppression() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        tmc_state
            .host_config
            .store_outer_gains(crate::pid::test_outer_gains(77, 0, 1152, 0), Relaxed);
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = runtime
            .apply_homing_channel_tick(
                &mut tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
                &commissioning_runtime_config(),
                1,
                due_homing_window(),
            )
            .await;

        assert_eq!(result, HomingMaintenanceResult::ReadyToAdvance);
        assert_eq!(
            tmc.into_inner().writes,
            std::vec![(PID_POSITION_P_POSITION_I.addr(), 77u32 << 16)]
        );
    });
}

#[test]
fn homing_channel_tick_restores_position_i_and_clears_integrator() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        tmc_state
            .host_config
            .store_outer_gains(crate::pid::test_outer_gains(12, 34, 1152, 0), Relaxed);
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = runtime
            .apply_homing_channel_tick(
                &mut tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
                &commissioning_runtime_config(),
                3,
                due_homing_window(),
            )
            .await;

        assert_eq!(result, HomingMaintenanceResult::ReadyToAdvance);
        assert_eq!(
            tmc.into_inner().writes,
            std::vec![
                (PID_POSITION_P_POSITION_I.addr(), (12u32 << 16) | 34),
                (
                    PID_ERROR_PID_POSITION_ERROR_SUM.addr.addr(),
                    u32::from(PID_ERROR_PID_POSITION_ERROR_SUM.sub_addr),
                ),
                (PID_ERROR_PID_POSITION_ERROR_SUM.data.addr(), 0),
            ]
        );
    });
}

#[test]
fn homing_channel_tick_preserves_openffboard_ungated_restore() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        tmc_state
            .host_config
            .store_outer_gains(crate::pid::test_outer_gains(7, 9, 1152, 0), Relaxed);
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = runtime
            .apply_homing_channel_tick(
                &mut tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
                &commissioning_runtime_config(),
                3,
                due_homing_window(),
            )
            .await;

        assert_eq!(result, HomingMaintenanceResult::ReadyToAdvance);
        assert_eq!(
            tmc.into_inner().writes,
            std::vec![
                (PID_POSITION_P_POSITION_I.addr(), (7u32 << 16) | 9),
                (
                    PID_ERROR_PID_POSITION_ERROR_SUM.addr.addr(),
                    u32::from(PID_ERROR_PID_POSITION_ERROR_SUM.sub_addr),
                ),
                (PID_ERROR_PID_POSITION_ERROR_SUM.data.addr(), 0),
            ]
        );
    });
}

fn post_homing_restore_limit_writes(reserved: bool) -> std::vec::Vec<u32> {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        tmc_state
            .host_config
            .store_outer_gains(crate::pid::test_outer_gains(7, 9, 1152, 0), Relaxed);
        tmc_state
            .limits
            .store_current_limit(current_limit(2557), Relaxed);
        tmc_state.homing.homing_clamp_active.store(true, Relaxed);
        tmc_state
            .limits
            .set_offset_headroom_reserved(reserved, Relaxed);
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = runtime
            .apply_homing_channel_tick(
                &mut tmc,
                TmcControlStateRefs::new(&tmc_state, &stepper_state),
                &commissioning_runtime_config(),
                3,
                due_homing_window(),
            )
            .await;

        assert_eq!(result, HomingMaintenanceResult::ReadyToAdvance);
        assert!(!tmc_state.homing.homing_clamp_active.load(Relaxed));
        tmc.into_inner()
            .writes
            .iter()
            .filter(|(addr, _)| *addr == PID_TORQUE_FLUX_LIMITS.addr())
            .map(|(_, value)| *value)
            .collect()
    })
}

#[test]
fn post_homing_restore_writes_the_reserved_limit_while_the_reservation_is_set() {
    assert_eq!(
        post_homing_restore_limit_writes(true),
        std::vec![2557 - 1278]
    );
}

#[test]
fn post_homing_restore_writes_the_committed_limit_while_the_reservation_is_clear() {
    assert_eq!(post_homing_restore_limit_writes(false), std::vec![2557]);
}

#[test]
fn homing_state_1_outer_gain_failure_retries_twice_then_fails_closed() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        tmc_state.host_config.corrupt_outer_gain_for_test(0x8000);
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let refs = TmcControlStateRefs::new(&tmc_state, &stepper_state);
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        assert_eq!(
            three_homing_state_1_attempts(&mut runtime, &mut tmc, refs).await,
            expected_exhausted_homing_state_1_budget()
        );
    });
}
