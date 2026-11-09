use super::*;

#[test]
fn voltage_step_rejects_non_position_mode() {
    pollster::block_on(async {
        let raw_spi = DiagnosticMockSpi::default().with_read(0x8000_0001);
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();

        let outcome = run_voltage_step_request(
            tmc_voltage_step_test(0, 3, 44, -55, 6),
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

        let DiagnosticOutcome::Handled(DiagnosticReport::VoltageStep(report)) = outcome else {
            panic!("expected voltage step report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_NOT_READY);
        assert_eq!(report.uq_ext, 44);
        assert_eq!(report.ud_ext, -55);
    });
}

#[test]
fn voltage_step_failure_clears_external_voltage_and_restores_mode() {
    pollster::block_on(async {
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0x8000_0003)
            .with_read(100)
            .with_read(1000)
            .with_read(0x0001_0000)
            .fail_writes_to(UQ_UD_EXT.addr());
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();

        let outcome = run_voltage_step_request(
            tmc_voltage_step_test(0, 3, 44, -55, 6),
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

        let DiagnosticOutcome::Handled(DiagnosticReport::VoltageStep(report)) = outcome else {
            panic!("expected voltage step report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_SPI);
        let raw_spi = tmc.into_inner();
        assert_eq!(
            raw_spi.write_attempts,
            std::vec![
                (STATUS_FLAGS.addr(), 0),
                (UQ_UD_EXT.addr(), pack_voltage_ext(44, -55)),
                (MODE_RAMP_MODE_MOTION.addr(), 0),
                (UQ_UD_EXT.addr(), 0),
                (MODE_RAMP_MODE_MOTION.addr(), 0x8000_0003),
            ]
        );
        assert_eq!(
            raw_spi.writes,
            std::vec![
                (STATUS_FLAGS.addr(), 0),
                (MODE_RAMP_MODE_MOTION.addr(), 0),
                (MODE_RAMP_MODE_MOTION.addr(), 0x8000_0003),
            ]
        );
        assert_eq!(
            raw_spi.read_requests,
            std::vec![
                MODE_RAMP_MODE_MOTION.addr(),
                ABN_DECODER_COUNT.addr(),
                ABN_DECODER_PPR.addr(),
                PID_TORQUE_FLUX_ACTUAL.addr(),
            ]
        );
    });
}

#[test]
fn voltage_step_invalid_ppr_aborts_before_excitation() {
    pollster::block_on(async {
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0x8000_0003)
            .with_read(100)
            .with_read(0);
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();

        let outcome = run_voltage_step_request(
            tmc_voltage_step_test(0, 3, 44, -55, 6),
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

        let DiagnosticOutcome::Handled(DiagnosticReport::VoltageStep(report)) = outcome else {
            panic!("expected voltage step report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_SPI);
        let raw_spi = tmc.into_inner();
        assert!(
            !raw_spi
                .write_attempts
                .contains(&(UQ_UD_EXT.addr(), pack_voltage_ext(44, -55)))
        );
    });
}

#[test]
fn voltage_step_exact_half_turn_aborts_via_post_measurement_error() {
    pollster::block_on(async {
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0x8000_0003)
            .with_read(100)
            .with_read(1000)
            .with_read(0x0001_0000)
            .with_read(600);
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();

        let outcome = run_voltage_step_request(
            tmc_voltage_step_test(0, 3, 44, -55, 6),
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

        let DiagnosticOutcome::Handled(DiagnosticReport::VoltageStep(report)) = outcome else {
            panic!("expected voltage step report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_SPI);
    });
}

#[test]
fn voltage_step_host_liveness_expiry_reports_dedicated_status_and_restores() {
    pollster::block_on(async {
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0x8000_0003)
            .with_read(100)
            .with_read(1000)
            .with_read(0);
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();
        let mut calls = 0u32;
        let mut expire_during_main_delay_final_slice = || {
            calls += 1;
            calls >= 3
        };
        let req = crate::tmc::tmc_voltage_step_test(0, 4, 100, -50, 150);

        let outcome = run_voltage_step_request(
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

        let DiagnosticOutcome::Handled(DiagnosticReport::VoltageStep(report)) = outcome else {
            panic!("expected voltage step report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_HOST_LIVENESS);
        assert_eq!(delay.delays_ms, std::vec![100, 50]);

        let raw_spi = tmc.into_inner();
        let restore_tail = &raw_spi.write_attempts[raw_spi.write_attempts.len() - 3..];
        assert_eq!(
            restore_tail,
            [
                (MODE_RAMP_MODE_MOTION.addr(), 0),
                (UQ_UD_EXT.addr(), 0),
                (MODE_RAMP_MODE_MOTION.addr(), 0x8000_0003),
            ]
        );
    });
}

#[test]
fn voltage_step_post_settle_host_liveness_expiry_reports_dedicated_status() {
    pollster::block_on(async {
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0x8000_0003)
            .with_read(100)
            .with_read(1000)
            .with_read(0);
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();
        let mut calls = 0u32;
        let mut expire_at_post_settle = || {
            calls += 1;
            calls >= 3
        };
        let req = crate::tmc::tmc_voltage_step_test(0, 4, 100, -50, 20);

        let outcome = run_voltage_step_request(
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

        let DiagnosticOutcome::Handled(DiagnosticReport::VoltageStep(report)) = outcome else {
            panic!("expected voltage step report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_HOST_LIVENESS);
        assert_eq!(delay.delays_ms, std::vec![20]);

        let raw_spi = tmc.into_inner();
        let restore_tail = &raw_spi.write_attempts[raw_spi.write_attempts.len() - 3..];
        assert_eq!(
            restore_tail,
            [
                (MODE_RAMP_MODE_MOTION.addr(), 0),
                (UQ_UD_EXT.addr(), 0),
                (MODE_RAMP_MODE_MOTION.addr(), 0x8000_0003),
            ]
        );
    });
}
