use super::*;

#[test]
fn runtime_starts_disarmed_and_uncalibrated() {
    let runtime = TmcControlRuntime::new_for_channel(0);

    assert_eq!(runtime.channel(), 0);
    assert!(!runtime.is_motor_enabled());
    assert!(!runtime.is_calibrated());
    assert_eq!(runtime.stored_gains(), None);
    assert_eq!(runtime.pending_commission_kind(), None);
}

#[test]
fn channel_runtime_size_stays_bounded() {
    // Includes tail padding from the nested evidence groups in `InnerResult`.
    assert_eq!(core::mem::size_of::<TmcControlRuntime>(), 5_840);
}

#[test]
fn runtime_stores_inner_gains_without_spi_side_effects() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let gains = InnerLoopGains {
        flux_p: crate::pid::p_gain(11),
        flux_i: crate::pid::i_gain(12),
        torque_p: crate::pid::p_gain(13),
        torque_i: crate::pid::i_gain(14),
    };

    runtime.seed().stored_gains(gains).apply();

    assert_eq!(runtime.stored_gains(), Some(gains));
}

#[test]
fn refresh_velocity_scale_caches_exact_planner_scale() {
    let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let tmc_state = crate::state::tmc::tmc_channel0();
    let stepper_state = crate::state::stepper::stepper_channel0();
    tmc_state.reset();
    stepper_state.reset();
    let scale = tmc_state
        .motion_scale
        .configure(stepper_state, 1000, 3200)
        .unwrap();

    refresh_velocity_scale_from_state(&mut runtime, tmc_state, 84_000_000, 25_000);

    assert_eq!(
        runtime.planner_velocity_scale(),
        scale.planner_velocity_scale(84_000_000, 25_000)
    );
    tmc_state.reset();
    stepper_state.reset();
}

#[test]
fn apply_live_inner_gains_publishes_only_after_both_writes_succeed() {
    pollster::block_on(async {
        let previous = InnerLoopGains {
            flux_p: crate::pid::p_gain(1),
            flux_i: crate::pid::i_gain(2),
            torque_p: crate::pid::p_gain(3),
            torque_i: crate::pid::i_gain(4),
        };
        let requested = InnerLoopGains {
            flux_p: crate::pid::p_gain(11),
            flux_i: crate::pid::i_gain(12),
            torque_p: crate::pid::p_gain(13),
            torque_i: crate::pid::i_gain(14),
        };
        let cases = [
            (false, false, true, true),
            (true, false, false, true),
            (false, true, true, false),
            (true, true, false, false),
        ];

        for (fail_flux, fail_torque, expected_first_ok, expected_second_ok) in cases {
            let mut runtime = TmcControlRuntime::new_for_channel(0);
            runtime.seed().stored_gains(previous).apply();
            let tmc_state = crate::state::tmc::TmcChannelState::new();
            tmc_state.arming.mark_pi_representation_established();
            let mut spi = RuntimeMockSpi::default()
                .with_read(foci_tmc4671::registers::ADVANCED_PI_REPRESENT_P_Q8_8_I_Q4_12);
            if fail_flux {
                spi = spi.fail_writes_to(PID_FLUX_P_FLUX_I.addr());
            }
            if fail_torque {
                spi = spi.fail_writes_to(PID_TORQUE_P_TORQUE_I.addr());
            }
            let mut tmc = Tmc4671Spi::new(spi);

            let status =
                apply_live_inner_gains(runtime.stored_gains_mut(), &tmc_state, &mut tmc, requested)
                    .await;
            let spi = tmc.into_inner();

            assert_eq!(status.first_write_ok, expected_first_ok);
            assert_eq!(status.second_write_ok, expected_second_ok);
            assert_eq!(spi.write_attempts.len(), 3);
            assert_eq!(
                spi.write_attempts,
                std::vec![
                    (
                        foci_tmc4671::registers::CONFIG_ADVANCED_PI_REPRESENT
                            .addr
                            .addr(),
                        u32::from(foci_tmc4671::registers::CONFIG_ADVANCED_PI_REPRESENT.sub_addr,),
                    ),
                    (PID_FLUX_P_FLUX_I.addr(), (11u32 << 16) | 12,),
                    (PID_TORQUE_P_TORQUE_I.addr(), (13u32 << 16) | 14,),
                ],
            );
            assert_eq!(
                runtime.stored_gains(),
                if status.all_ok() {
                    Some(requested)
                } else {
                    Some(previous)
                },
            );
        }
    });
}

#[test]
fn apply_live_outer_gains_publishes_only_after_both_writes_succeed() {
    pollster::block_on(async {
        let previous = crate::pid::test_outer_gains(101, 102, 103, 104);
        let requested = crate::pid::test_outer_gains(201, 202, 203, 204);
        let cases = [
            (false, false, true, true),
            (true, false, false, true),
            (false, true, true, false),
            (true, true, false, false),
        ];

        for (fail_velocity, fail_position, expected_first_ok, expected_second_ok) in cases {
            let tmc_state = crate::state::tmc::TmcChannelState::new();
            tmc_state.host_config.store_outer_gains(previous, Relaxed);
            tmc_state.arming.mark_pi_representation_established();
            let mut spi = RuntimeMockSpi::default()
                .with_read(foci_tmc4671::registers::ADVANCED_PI_REPRESENT_P_Q8_8_I_Q4_12);
            if fail_velocity {
                spi = spi.fail_writes_to(PID_VELOCITY_P_VELOCITY_I.addr());
            }
            if fail_position {
                spi = spi.fail_writes_to(PID_POSITION_P_POSITION_I.addr());
            }
            let mut tmc = Tmc4671Spi::new(spi);

            let status = apply_live_outer_gains(&tmc_state, &mut tmc, requested).await;
            let spi = tmc.into_inner();
            let published = tmc_state.host_config.load_outer_gains(Relaxed).unwrap();

            assert_eq!(status.first_write_ok, expected_first_ok);
            assert_eq!(status.second_write_ok, expected_second_ok);
            assert_eq!(spi.write_attempts.len(), 3);
            assert_eq!(
                spi.write_attempts,
                std::vec![
                    (
                        foci_tmc4671::registers::CONFIG_ADVANCED_PI_REPRESENT
                            .addr
                            .addr(),
                        u32::from(foci_tmc4671::registers::CONFIG_ADVANCED_PI_REPRESENT.sub_addr,),
                    ),
                    (PID_VELOCITY_P_VELOCITY_I.addr(), (203u32 << 16) | 204,),
                    (PID_POSITION_P_POSITION_I.addr(), (201u32 << 16) | 202,),
                ],
            );
            assert_eq!(
                published,
                if status.all_ok() { requested } else { previous },
            );
        }
    });
}

#[test]
fn live_gain_write_refuses_before_pi_representation_establishment() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let requested = InnerLoopGains {
            flux_p: crate::pid::p_gain(11),
            flux_i: crate::pid::i_gain(12),
            torque_p: crate::pid::p_gain(13),
            torque_i: crate::pid::i_gain(14),
        };
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let status =
            apply_live_inner_gains(runtime.stored_gains_mut(), &tmc_state, &mut tmc, requested)
                .await;
        let spi = tmc.into_inner();

        assert!(!status.all_ok());
        assert!(spi.write_attempts.is_empty());
        assert!(spi.read_requests.is_empty());
    });
}

#[test]
fn live_gain_write_refuses_mismatching_pi_representation_before_pid_write() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        tmc_state.arming.mark_pi_representation_established();
        let requested = InnerLoopGains {
            flux_p: crate::pid::p_gain(11),
            flux_i: crate::pid::i_gain(12),
            torque_p: crate::pid::p_gain(13),
            torque_i: crate::pid::i_gain(14),
        };
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default().with_read(0));

        let status =
            apply_live_inner_gains(runtime.stored_gains_mut(), &tmc_state, &mut tmc, requested)
                .await;
        let spi = tmc.into_inner();

        assert!(!status.all_ok());
        assert!(!spi.attempted_write_to(PID_FLUX_P_FLUX_I));
        assert!(!spi.attempted_write_to(PID_TORQUE_P_TORQUE_I));
        assert!(!tmc_state.arming.pi_representation_established());
    });
}

#[test]
fn live_gain_failure_outcome_maps_incomplete_pairs_to_shutdown() {
    let cases = [
        (true, true, None),
        (
            false,
            true,
            Some(TmcControlRequestOutcome::shutdown(
                ShutdownReason::LiveGainApplyFailed,
                TmcControlRequestTail::SkipTickTail,
            )),
        ),
        (
            true,
            false,
            Some(TmcControlRequestOutcome::shutdown(
                ShutdownReason::LiveGainApplyFailed,
                TmcControlRequestTail::SkipTickTail,
            )),
        ),
        (
            false,
            false,
            Some(TmcControlRequestOutcome::shutdown(
                ShutdownReason::LiveGainApplyFailed,
                TmcControlRequestTail::SkipTickTail,
            )),
        ),
    ];

    for (first_write_ok, second_write_ok, expected) in cases {
        let status = LiveGainWriteStatus {
            first_write_ok,
            second_write_ok,
        };

        assert_eq!(live_gain_failure_outcome(status), expected);
    }
}
