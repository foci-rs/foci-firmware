use super::*;

#[test]
fn shared_dispatch_set_current_writes_current_limit_and_updates_state() {
    pollster::block_on(async {
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        let expected_limit = ((1155.0_f32 * core::f32::consts::SQRT_2) / 1.155_f32) as u32;

        let result = apply_shared_tmc_request(
            &TmcRequestKind::SetCurrent { run_ma: 1155 },
            &mut tmc,
            &tmc_state,
            1.155,
            3999,
        )
        .await;
        let spi = tmc.into_inner();

        assert_eq!(result, Ok(SharedTmcDispatch::Handled));
        assert_eq!(
            spi.write_attempts,
            std::vec![(PID_TORQUE_FLUX_LIMITS.addr(), expected_limit)]
        );
        assert_eq!(
            u32::from(tmc_state.limits.load_current_limit(Relaxed).raw()),
            expected_limit
        );
    });
}

#[test]
fn shared_dispatch_set_current_rejects_invalid_limit_distinctly() {
    pollster::block_on(async {
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = apply_shared_tmc_request(
            &TmcRequestKind::SetCurrent { run_ma: u32::MAX },
            &mut tmc,
            &tmc_state,
            1.155,
            3999,
        )
        .await;

        assert_eq!(result, Err(RegisterRequestError::CurrentLimitInvalid));
    });
}

#[test]
fn apply_motion_scale_writes_encoder_then_physical_width_and_publishes_state() {
    pollster::block_on(async {
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let stepper_state = crate::state::stepper::StepperChannelState::new();
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
        let scale = crate::motion_scale::MotionScale::new(1000, 3200).unwrap();

        let result = apply_motion_scale(&mut tmc, &tmc_state, &stepper_state, scale, |_| {
            Ok::<(), core::convert::Infallible>(())
        })
        .await;
        let spi = tmc.into_inner();

        assert_eq!(result, Ok(()));
        assert_eq!(
            spi.write_attempts,
            std::vec![(ABN_DECODER_PPR.addr(), 4000), (STEP_WIDTH.addr(), 16)]
        );
        assert_eq!(tmc_state.motion_scale.encoder_counts_per_rev(), Some(4000));
        assert_eq!(stepper_state.planner_steps_per_rev(&tmc_state), Some(3200));
        assert_eq!(tmc_state.motion_scale.physical_step_width(), Some(16));
    });
}

#[test]
fn apply_motion_scale_spi_failures_leave_scale_unconfigured() {
    pollster::block_on(async {
        for failed_register in [ABN_DECODER_PPR.addr(), STEP_WIDTH.addr()] {
            let tmc_state = crate::state::tmc::TmcChannelState::new();
            let stepper_state = crate::state::stepper::StepperChannelState::new();
            let mut tmc =
                Tmc4671Spi::new(RuntimeMockSpi::default().fail_writes_to(failed_register));
            let scale = crate::motion_scale::MotionScale::new(1000, 3200).unwrap();

            let expected = if failed_register == ABN_DECODER_PPR.addr() {
                crate::motion_scale::MotionScaleRejection::EncoderRegisterWriteFailed
            } else {
                crate::motion_scale::MotionScaleRejection::StepWidthRegisterWriteFailed
            };
            assert_eq!(
                apply_motion_scale(&mut tmc, &tmc_state, &stepper_state, scale, |_| {
                    Ok::<(), core::convert::Infallible>(())
                })
                .await,
                Err(expected)
            );
            assert!(!tmc_state.motion_scale.configured());
            assert_eq!(tmc_state.motion_scale.physical_step_width(), None);
        }
    });
}

#[test]
fn shared_dispatch_set_encoder_dir_writes_mode_and_marks_reset() {
    pollster::block_on(async {
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = apply_shared_tmc_request(
            &TmcRequestKind::SetEncoderDir { invert: true },
            &mut tmc,
            &tmc_state,
            1.155,
            3999,
        )
        .await;
        let spi = tmc.into_inner();

        assert_eq!(result, Ok(SharedTmcDispatch::Handled));
        assert_eq!(
            spi.write_attempts,
            std::vec![(ABN_DECODER_MODE.addr(), 1 << 12)]
        );
        assert!(tmc_state.commissioning.encoder_reversed.load(Relaxed));
        assert!(tmc_state.feedforward.feedforward_reset.load(Relaxed));
    });
}

#[test]
fn shared_dispatch_set_voltage_limit_propagates_write_failure() {
    pollster::block_on(async {
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let mut tmc =
            Tmc4671Spi::new(RuntimeMockSpi::default().fail_writes_to(PIDOUT_UQ_UD_LIMITS.addr()));

        let result = apply_shared_tmc_request(
            &TmcRequestKind::SetVoltageLimit {
                voltage_limit: 32_000,
            },
            &mut tmc,
            &tmc_state,
            1.155,
            3999,
        )
        .await;
        let spi = tmc.into_inner();

        assert_eq!(result, Err(RegisterRequestError::Other));
        assert!(spi.attempted_write_to(PIDOUT_UQ_UD_LIMITS));
    });
}

#[test]
fn shared_dispatch_set_torque_filter_writes_biquad_and_updates_state() {
    pollster::block_on(async {
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = apply_shared_tmc_request(
            &TmcRequestKind::SetTorqueFilter { filter_hz: 3000 },
            &mut tmc,
            &tmc_state,
            1.155,
            3999,
        )
        .await;
        let spi = tmc.into_inner();

        assert_eq!(result, Ok(SharedTmcDispatch::Handled));
        assert!(spi.write_attempts.contains(&(
            CONFIG_BIQUAD_T_ENABLE.addr.addr(),
            u32::from(CONFIG_BIQUAD_T_ENABLE.sub_addr),
        )));
        assert!(
            spi.write_attempts
                .contains(&(CONFIG_BIQUAD_T_ENABLE.data.addr(), 1))
        );
        assert_eq!(
            tmc_state.host_config.torque_filter_hz.load(Relaxed),
            Some(3000)
        );
        assert!(spi.read_requests.is_empty());
    });
}

#[test]
fn shared_dispatch_set_torque_filter_zero_disables_filter() {
    pollster::block_on(async {
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        tmc_state
            .host_config
            .torque_filter_hz
            .store(Some(3000), Relaxed);
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = apply_shared_tmc_request(
            &TmcRequestKind::SetTorqueFilter { filter_hz: 0 },
            &mut tmc,
            &tmc_state,
            1.155,
            3999,
        )
        .await;
        let spi = tmc.into_inner();

        assert_eq!(result, Ok(SharedTmcDispatch::Handled));
        assert!(spi.write_attempts.contains(&(
            CONFIG_BIQUAD_T_ENABLE.addr.addr(),
            u32::from(CONFIG_BIQUAD_T_ENABLE.sub_addr),
        )));
        assert!(
            spi.write_attempts
                .contains(&(CONFIG_BIQUAD_T_ENABLE.data.addr(), 0))
        );
        assert_eq!(
            tmc_state.host_config.torque_filter_hz.load(Relaxed),
            Some(0)
        );
        assert!(spi.read_requests.is_empty());
    });
}

#[test]
fn shared_dispatch_main_shell_request_returns_unhandled_without_spi() {
    pollster::block_on(async {
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        let result = apply_shared_tmc_request(
            &TmcRequestKind::Calibrate { oid: 7 },
            &mut tmc,
            &tmc_state,
            1.155,
            3999,
        )
        .await;
        let spi = tmc.into_inner();

        assert_eq!(result, Ok(SharedTmcDispatch::Unhandled));
        assert!(spi.write_attempts.is_empty());
        assert!(spi.read_requests.is_empty());
    });
}
