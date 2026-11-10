use super::*;

#[test]
fn busy_torque_samples_report_their_kind() {
    for (req, kind) in [
        (
            tmc_current_torque_sample_test(0, 4, 22, 0, 3, 444),
            TorqueSampleKind::CurrentTorqueSample,
        ),
        (
            tmc_position_torque_offset_sample_test(0, 4, 22, 3, 444),
            TorqueSampleKind::PositionTorqueOffset,
        ),
    ] {
        let DiagnosticOutcome::Handled(DiagnosticReport::CurrentTorqueSample(report)) =
            busy_diagnostic_report(req, &TEST_TMC_CONFIG)
        else {
            panic!("expected torque sample report");
        };
        assert_eq!(report.kind, kind);
        assert_eq!(report.status, CURRENT_STEP_STATUS_NOT_READY);
    }
}

#[test]
fn torque_sample_not_ready_does_not_emit_detail() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut delay = MockDelay::default();
        let mut tmc = Tmc4671Spi::new(DiagnosticMockSpi::default());

        let outcome = run_current_torque_sample_request(
            tmc_current_torque_sample_test(0, 4, 22, 0, 3, 444),
            DiagnosticContext {
                host_liveness_expired: None,
                tmc: &mut tmc,
                runtime: &mut runtime,
                delay: &mut delay,
                power_stage: &mut MockDiagnosticPowerStage::default(),
                tmc_config: &TEST_TMC_CONFIG,
                feedback_config: crate::config::FeedbackConfig::abn_abn(),
                readiness: DiagnosticReadiness {
                    homing_active: false,
                    stepper_active: false,
                    saved_voltage_limit: 777,
                    adc_vm_offset: None,
                },
            },
        )
        .await;

        let DiagnosticOutcome::Handled(DiagnosticReport::CurrentTorqueSample(report)) = outcome
        else {
            panic!("expected torque sample report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_NOT_READY);
        assert_eq!(report.kind, TorqueSampleKind::CurrentTorqueSample);
    });
}

#[test]
fn current_torque_sample_invalid_ppr_aborts_before_excitation() {
    pollster::block_on(async {
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0)
            .with_read(0xaaaa_bbbb)
            .with_read(100)
            .with_read(0);
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();

        let outcome = run_current_torque_sample_request(
            tmc_current_torque_sample_test(0, 4, 22, 0, 3, 444),
            DiagnosticContext {
                host_liveness_expired: None,
                tmc: &mut tmc,
                runtime: &mut runtime,
                delay: &mut delay,
                power_stage: &mut MockDiagnosticPowerStage::default(),
                tmc_config: &TEST_TMC_CONFIG,
                feedback_config: crate::config::FeedbackConfig::abn_abn(),
                readiness: DiagnosticReadiness {
                    homing_active: false,
                    stepper_active: false,
                    saved_voltage_limit: 777,
                    adc_vm_offset: None,
                },
            },
        )
        .await;

        let DiagnosticOutcome::Handled(DiagnosticReport::CurrentTorqueSample(report)) = outcome
        else {
            panic!("expected torque sample report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_SPI);
        let raw_spi = tmc.into_inner();
        assert!(!raw_spi.write_attempts.contains(&(
            PID_TORQUE_FLUX_TARGET.addr(),
            crate::tmc::pack_torque_flux_target(22, 0),
        )));
    });
}

#[test]
fn current_torque_sample_exact_half_turn_aborts_via_post_measurement_error() {
    pollster::block_on(async {
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0)
            .with_read(0xaaaa_bbbb)
            .with_read(100)
            .with_read(1000)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(600);
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();

        let outcome = run_current_torque_sample_request(
            tmc_current_torque_sample_test(0, 4, 22, 0, 3, 444),
            DiagnosticContext {
                host_liveness_expired: None,
                tmc: &mut tmc,
                runtime: &mut runtime,
                delay: &mut delay,
                power_stage: &mut MockDiagnosticPowerStage::default(),
                tmc_config: &TEST_TMC_CONFIG,
                feedback_config: crate::config::FeedbackConfig::abn_abn(),
                readiness: DiagnosticReadiness {
                    homing_active: false,
                    stepper_active: false,
                    saved_voltage_limit: 777,
                    adc_vm_offset: None,
                },
            },
        )
        .await;

        let DiagnosticOutcome::Handled(DiagnosticReport::CurrentTorqueSample(report)) = outcome
        else {
            panic!("expected torque sample report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_SPI);
    });
}

#[test]
fn current_torque_sample_success_reports_current_torque_sample_kind() {
    pollster::block_on(async {
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0)
            .with_read(0xaaaa_bbbb)
            .with_read(100)
            .with_read(1000)
            .with_read(0x0005_0000)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(110)
            .with_read(0x0009_000a)
            .with_read(0x000b_000c)
            .with_read(0x000d_000e)
            .with_read(0)
            .with_read(0)
            .with_read(0x000f_0010)
            .with_read(0x0000_1234)
            .with_read(120)
            .with_read(0x0006_0000);
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();

        let outcome = run_current_torque_sample_request(
            tmc_current_torque_sample_test(0, 4, 22, 0, 3, 444),
            DiagnosticContext {
                host_liveness_expired: None,
                tmc: &mut tmc,
                runtime: &mut runtime,
                delay: &mut delay,
                power_stage: &mut MockDiagnosticPowerStage::default(),
                tmc_config: &TEST_TMC_CONFIG,
                feedback_config: crate::config::FeedbackConfig::abn_abn(),
                readiness: DiagnosticReadiness {
                    homing_active: false,
                    stepper_active: false,
                    saved_voltage_limit: 777,
                    adc_vm_offset: None,
                },
            },
        )
        .await;

        let DiagnosticOutcome::Handled(DiagnosticReport::CurrentTorqueSample(report)) = outcome
        else {
            panic!("expected torque sample report");
        };
        assert_eq!(report.status, 0);
        assert_eq!(report.kind, TorqueSampleKind::CurrentTorqueSample);
    });
}

#[test]
fn current_torque_sample_signed_register_words_keep_their_sign() {
    pollster::block_on(async {
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0)
            .with_read(0xaaaa_bbbb)
            .with_read(100)
            .with_read(1000)
            .with_read(0x0005_0000)
            .with_read(0x8000_0000)
            .with_read(0xFFFF_FFFF)
            .with_read(0x8000_0000)
            .with_read(0xFFFF_FFFF)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(0)
            .with_read(110)
            .with_read(0x0009_000a)
            .with_read(0x000b_000c)
            .with_read(0x000d_000e)
            .with_read(0)
            .with_read(0)
            .with_read(0x000f_0010)
            .with_read(0x0000_1234)
            .with_read(120)
            .with_read(0x0006_0000);
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();

        let outcome = run_current_torque_sample_request(
            tmc_current_torque_sample_test(0, 4, 22, 0, 3, 444),
            DiagnosticContext {
                host_liveness_expired: None,
                tmc: &mut tmc,
                runtime: &mut runtime,
                delay: &mut delay,
                power_stage: &mut MockDiagnosticPowerStage::default(),
                tmc_config: &TEST_TMC_CONFIG,
                feedback_config: crate::config::FeedbackConfig::abn_abn(),
                readiness: DiagnosticReadiness {
                    homing_active: false,
                    stepper_active: false,
                    saved_voltage_limit: 777,
                    adc_vm_offset: None,
                },
            },
        )
        .await;

        let DiagnosticOutcome::Handled(DiagnosticReport::CurrentTorqueSample(report)) = outcome
        else {
            panic!("expected torque sample report");
        };
        assert_eq!(report.status, 0);
        assert_eq!(report.pidin_target_torque, i32::MIN);
        assert_eq!(report.pidin_target_flux, -1);
        assert_eq!(report.pidout_target_torque, i32::MIN);
        assert_eq!(report.pidout_target_flux, -1);
    });
}

#[test]
fn current_torque_sample_host_liveness_expiry_reports_dedicated_status_and_restores() {
    pollster::block_on(async {
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0x8000_0003)
            .with_read(555)
            .with_read(100)
            .with_read(1000)
            .with_read(0);
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();
        let mut calls = 0u32;
        let mut expire_during_main_delay_final_slice = || {
            calls += 1;
            calls >= 5
        };
        let req = tmc_current_torque_sample_test(0, 7, 100, 50, 150, 500);

        let outcome = run_current_torque_sample_request(
            req,
            DiagnosticContext {
                tmc: &mut tmc,
                runtime: &mut runtime,
                delay: &mut delay,
                power_stage: &mut MockDiagnosticPowerStage::default(),
                tmc_config: &TEST_TMC_CONFIG,
                feedback_config: crate::config::FeedbackConfig::abn_abn(),
                readiness: DiagnosticReadiness {
                    homing_active: false,
                    stepper_active: false,
                    saved_voltage_limit: 777,
                    adc_vm_offset: None,
                },
                host_liveness_expired: Some(&mut expire_during_main_delay_final_slice),
            },
        )
        .await;

        let DiagnosticOutcome::Handled(DiagnosticReport::CurrentTorqueSample(report)) = outcome
        else {
            panic!("expected torque sample report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_HOST_LIVENESS);
        assert_eq!(delay.delays_ms, std::vec![20, 100, 50]);

        let raw_spi = tmc.into_inner();
        let restore_tail = &raw_spi.write_attempts[raw_spi.write_attempts.len() - 4..];
        assert_eq!(
            restore_tail,
            [
                (PID_TORQUE_FLUX_TARGET.addr(), 0),
                (PIDOUT_UQ_UD_LIMITS.addr(), 777),
                (PID_POSITION_TARGET.addr(), 555),
                (MODE_RAMP_MODE_MOTION.addr(), 0x8000_0003),
            ]
        );
    });
}

#[test]
fn current_torque_sample_pre_settle_host_liveness_expiry_reports_dedicated_status() {
    pollster::block_on(async {
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0x8000_0003)
            .with_read(555);
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();
        let mut expire_immediately = || true;
        let req = tmc_current_torque_sample_test(0, 7, 100, 50, 150, 500);

        let outcome = run_current_torque_sample_request(
            req,
            DiagnosticContext {
                tmc: &mut tmc,
                runtime: &mut runtime,
                delay: &mut delay,
                power_stage: &mut MockDiagnosticPowerStage::default(),
                tmc_config: &TEST_TMC_CONFIG,
                feedback_config: crate::config::FeedbackConfig::abn_abn(),
                readiness: DiagnosticReadiness {
                    homing_active: false,
                    stepper_active: false,
                    saved_voltage_limit: 777,
                    adc_vm_offset: None,
                },
                host_liveness_expired: Some(&mut expire_immediately),
            },
        )
        .await;

        let DiagnosticOutcome::Handled(DiagnosticReport::CurrentTorqueSample(report)) = outcome
        else {
            panic!("expected torque sample report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_HOST_LIVENESS);
        assert!(delay.delays_ms.is_empty());
    });
}

#[test]
fn current_torque_sample_post_settle_host_liveness_expiry_reports_dedicated_status() {
    pollster::block_on(async {
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0x8000_0003)
            .with_read(555)
            .with_read(100)
            .with_read(1000)
            .with_read(0);
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();
        let mut calls = 0u32;
        let mut expire_at_post_settle = || {
            calls += 1;
            calls >= 5
        };
        let req = tmc_current_torque_sample_test(0, 7, 100, 50, 20, 500);

        let outcome = run_current_torque_sample_request(
            req,
            DiagnosticContext {
                tmc: &mut tmc,
                runtime: &mut runtime,
                delay: &mut delay,
                power_stage: &mut MockDiagnosticPowerStage::default(),
                tmc_config: &TEST_TMC_CONFIG,
                feedback_config: crate::config::FeedbackConfig::abn_abn(),
                readiness: DiagnosticReadiness {
                    homing_active: false,
                    stepper_active: false,
                    saved_voltage_limit: 777,
                    adc_vm_offset: None,
                },
                host_liveness_expired: Some(&mut expire_at_post_settle),
            },
        )
        .await;

        let DiagnosticOutcome::Handled(DiagnosticReport::CurrentTorqueSample(report)) = outcome
        else {
            panic!("expected torque sample report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_HOST_LIVENESS);
        assert_eq!(delay.delays_ms, std::vec![20, 20]);

        let raw_spi = tmc.into_inner();
        let restore_tail = &raw_spi.write_attempts[raw_spi.write_attempts.len() - 4..];
        assert_eq!(
            restore_tail,
            [
                (PID_TORQUE_FLUX_TARGET.addr(), 0),
                (PIDOUT_UQ_UD_LIMITS.addr(), 777),
                (PID_POSITION_TARGET.addr(), 555),
                (MODE_RAMP_MODE_MOTION.addr(), 0x8000_0003),
            ]
        );
    });
}
