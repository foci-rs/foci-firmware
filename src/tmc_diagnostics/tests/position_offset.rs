use super::*;

#[fixture_test]
fn position_offset_rejects_non_position_mode() {
    pollster::block_on(async {
        store_channel0_limit(OFFSET_SAMPLE_LIMIT);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();
        let raw_spi = DiagnosticMockSpi::default().with_read(0x8000_0001);
        let mut tmc = Tmc4671Spi::new(raw_spi);

        let outcome = run_position_torque_offset_sample_request(
            tmc_position_torque_offset_sample_test(0, 4, 33, 3, 444),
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
            panic!("expected position offset report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_NOT_READY);
        assert_eq!(report.kind, TorqueSampleKind::PositionTorqueOffset);
        assert!(
            tmc.into_inner()
                .read_requests
                .contains(&MODE_RAMP_MODE_MOTION.addr())
        );
    });
}

#[fixture_test]
fn position_offset_spi_failure_attempts_offset_restore() {
    pollster::block_on(async {
        store_channel0_limit(OFFSET_SAMPLE_LIMIT);
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0x8000_0003)
            .with_read(0x0000_5678)
            .fail_writes_to(PIDOUT_UQ_UD_LIMITS.addr());
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();

        let outcome = run_position_torque_offset_sample_request(
            tmc_position_torque_offset_sample_test(0, 4, 33, 3, 444),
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
            panic!("expected position offset report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_SPI);
        let raw_spi = tmc.into_inner();
        assert_eq!(
            raw_spi.write_attempts,
            std::vec![
                (PIDOUT_UQ_UD_LIMITS.addr(), 444),
                (PID_TORQUE_FLUX_OFFSET.addr(), 0x0000_5678),
                (PID_TORQUE_FLUX_LIMITS.addr(), OFFSET_SAMPLE_LIMIT),
                (PIDOUT_UQ_UD_LIMITS.addr(), 777),
                (MODE_RAMP_MODE_MOTION.addr(), 0x8000_0003),
            ]
        );
        assert_eq!(
            raw_spi.writes,
            std::vec![
                (PID_TORQUE_FLUX_OFFSET.addr(), 0x0000_5678),
                (PID_TORQUE_FLUX_LIMITS.addr(), OFFSET_SAMPLE_LIMIT),
                (MODE_RAMP_MODE_MOTION.addr(), 0x8000_0003),
            ]
        );
        assert_eq!(
            raw_spi.read_requests,
            std::vec![MODE_RAMP_MODE_MOTION.addr(), PID_TORQUE_FLUX_OFFSET.addr()]
        );
    });
}

#[fixture_test]
fn position_torque_offset_sample_invalid_ppr_aborts_before_excitation() {
    pollster::block_on(async {
        store_channel0_limit(OFFSET_SAMPLE_LIMIT);
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0x8000_0003)
            .with_read(0x0000_5678)
            .with_read(100)
            .with_read(0);
        let mut tmc = Tmc4671Spi::new(raw_spi);
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();

        let outcome = run_position_torque_offset_sample_request(
            tmc_position_torque_offset_sample_test(0, 4, 33, 3, 444),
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
            panic!("expected position offset report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_SPI);
        let raw_spi = tmc.into_inner();
        let offset_reg = u32::from(33i16 as u16) << 16;
        assert!(
            !raw_spi
                .write_attempts
                .contains(&(PID_TORQUE_FLUX_OFFSET.addr(), offset_reg))
        );
    });
}

#[fixture_test]
fn position_torque_offset_sample_exact_half_turn_aborts_via_post_measurement_error() {
    pollster::block_on(async {
        store_channel0_limit(OFFSET_SAMPLE_LIMIT);
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0x8000_0003)
            .with_read(0x0000_5678)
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

        let outcome = run_position_torque_offset_sample_request(
            tmc_position_torque_offset_sample_test(0, 4, 33, 3, 444),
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
            panic!("expected position offset report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_SPI);
    });
}

#[fixture_test]
fn position_torque_offset_sample_success_reports_position_torque_offset_kind() {
    pollster::block_on(async {
        store_channel0_limit(OFFSET_SAMPLE_LIMIT);
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0x8000_0003)
            .with_read(0x0000_5678)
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

        let outcome = run_position_torque_offset_sample_request(
            tmc_position_torque_offset_sample_test(0, 4, 33, 3, 444),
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
            panic!("expected position offset report");
        };
        assert_eq!(report.status, 0);
        assert_eq!(report.kind, TorqueSampleKind::PositionTorqueOffset);
    });
}

#[fixture_test]
fn position_offset_host_liveness_expiry_reports_dedicated_status_and_restores() {
    pollster::block_on(async {
        store_channel0_limit(OFFSET_SAMPLE_LIMIT);
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0x8000_0003)
            .with_read(0x0000_5678)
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

        let outcome = run_position_torque_offset_sample_request(
            tmc_position_torque_offset_sample_test(0, 4, 33, 150, 444),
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
            panic!("expected position offset report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_HOST_LIVENESS);
        assert_eq!(delay.delays_ms, std::vec![100, 50]);

        let raw_spi = tmc.into_inner();
        let restore_tail = &raw_spi.write_attempts[raw_spi.write_attempts.len() - 4..];
        assert_eq!(
            restore_tail,
            [
                (PID_TORQUE_FLUX_OFFSET.addr(), 0x0000_5678),
                (PID_TORQUE_FLUX_LIMITS.addr(), OFFSET_SAMPLE_LIMIT),
                (PIDOUT_UQ_UD_LIMITS.addr(), 777),
                (MODE_RAMP_MODE_MOTION.addr(), 0x8000_0003),
            ]
        );
    });
}

#[fixture_test]
fn position_offset_post_settle_host_liveness_expiry_reports_dedicated_status() {
    pollster::block_on(async {
        store_channel0_limit(OFFSET_SAMPLE_LIMIT);
        let raw_spi = DiagnosticMockSpi::default()
            .with_read(0x8000_0003)
            .with_read(0x0000_5678)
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

        let outcome = run_position_torque_offset_sample_request(
            tmc_position_torque_offset_sample_test(0, 4, 33, 20, 444),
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
            panic!("expected position offset report");
        };
        assert_eq!(report.status, CURRENT_STEP_STATUS_HOST_LIVENESS);
        assert_eq!(delay.delays_ms, std::vec![20]);

        let raw_spi = tmc.into_inner();
        let restore_tail = &raw_spi.write_attempts[raw_spi.write_attempts.len() - 4..];
        assert_eq!(
            restore_tail,
            [
                (PID_TORQUE_FLUX_OFFSET.addr(), 0x0000_5678),
                (PID_TORQUE_FLUX_LIMITS.addr(), OFFSET_SAMPLE_LIMIT),
                (PIDOUT_UQ_UD_LIMITS.addr(), 777),
                (MODE_RAMP_MODE_MOTION.addr(), 0x8000_0003),
            ]
        );
    });
}

fn offset_register(target: i16) -> u32 {
    u32::from(target as u16) << 16
}

fn limit_and_offset_writes(log: &[(u8, u32)]) -> std::vec::Vec<(u8, u32)> {
    log.iter()
        .copied()
        .filter(|(addr, _)| {
            *addr == PID_TORQUE_FLUX_LIMITS.addr() || *addr == PID_TORQUE_FLUX_OFFSET.addr()
        })
        .collect()
}

async fn run_offset_sample(
    tmc: &mut Tmc4671Spi<DiagnosticMockSpi>,
    runtime: &mut TmcControlRuntime,
    target: i16,
) -> CurrentTorqueSampleReport {
    let mut delay = MockDelay::default();
    let outcome = run_position_torque_offset_sample_request(
        tmc_position_torque_offset_sample_test(0, 4, target, 3, 444),
        DiagnosticContext {
            host_liveness_expired: None,
            tmc,
            runtime,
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
    let DiagnosticOutcome::Handled(DiagnosticReport::CurrentTorqueSample(report)) = outcome else {
        panic!("expected position offset report");
    };
    report
}

async fn maintenance_tick(
    tmc: &mut Tmc4671Spi<DiagnosticMockSpi>,
    runtime: &mut TmcControlRuntime,
) -> Result<(), ()> {
    let tmc_config = crate::config::TmcConfig::default_for_test();
    let config = crate::tmc_control::TmcControlConfig::new(
        84_000_000,
        tmc_config.pwm_freq_hz(),
        0.03125,
        tmc_config,
    );
    let refs = crate::tmc_control::TmcControlStateRefs::new(
        crate::state::tmc::tmc_channel0(),
        crate::state::stepper::stepper_channel0(),
    );
    runtime
        .apply_feedforward_tick(tmc, refs, &config, false, false, true)
        .await
}

fn assert_offset_then_limit_restored(log: &[(u8, u32)], saved: u32) {
    let pairs = limit_and_offset_writes(log);
    let last_offset = pairs
        .iter()
        .rposition(|(addr, _)| *addr == PID_TORQUE_FLUX_OFFSET.addr())
        .unwrap_or_else(|| panic!("no offset restore in {pairs:?}"));
    let last_limit = pairs
        .iter()
        .rposition(|(addr, _)| *addr == PID_TORQUE_FLUX_LIMITS.addr())
        .unwrap_or_else(|| panic!("no limit restore in {pairs:?}"));
    assert_eq!(pairs[last_offset].1, saved, "{pairs:?}");
    assert_eq!(pairs[last_limit].1, OFFSET_SAMPLE_LIMIT, "{pairs:?}");
    assert!(last_offset < last_limit, "{pairs:?}");
}

#[fixture_test]
async fn offset_diagnostic_lowers_the_limit_before_writing_the_offset() {
    store_channel0_limit(OFFSET_SAMPLE_LIMIT);
    let mut runtime = ready_runtime();
    let mut tmc = Tmc4671Spi::new(offset_sample_spi());

    let report = run_offset_sample(&mut tmc, &mut runtime, 300).await;

    assert_eq!(report.status, 0);
    let spi = tmc.into_inner();
    assert_eq!(
        limit_and_offset_writes(&spi.write_attempts),
        std::vec![
            (PID_TORQUE_FLUX_LIMITS.addr(), 700),
            (PID_TORQUE_FLUX_OFFSET.addr(), offset_register(300)),
            (PID_TORQUE_FLUX_OFFSET.addr(), 0),
            (PID_TORQUE_FLUX_OFFSET.addr(), 0),
            (PID_TORQUE_FLUX_LIMITS.addr(), OFFSET_SAMPLE_LIMIT),
        ]
    );
    crate::tmc_control::test_spi::assert_limit_plus_offset_within(&spi.writes, OFFSET_SAMPLE_LIMIT);
    assert!(!runtime.offset_headroom_engaged());
}

#[fixture_test]
async fn offset_diagnostic_rejects_targets_above_the_limit() {
    for target in [1_001, -1_001, i16::MIN] {
        store_channel0_limit(OFFSET_SAMPLE_LIMIT);
        let mut runtime = ready_runtime();
        let mut tmc = Tmc4671Spi::new(offset_sample_spi());

        let report = run_offset_sample(&mut tmc, &mut runtime, target).await;

        assert_eq!(
            report.status, CURRENT_STEP_STATUS_NOT_READY,
            "target {target}"
        );
        let spi = tmc.into_inner();
        assert!(
            spi.write_attempts.is_empty(),
            "target {target}: {:?}",
            spi.write_attempts
        );
    }
    for target in [1_000, -1_000] {
        store_channel0_limit(OFFSET_SAMPLE_LIMIT);
        let mut runtime = ready_runtime();
        let mut tmc = Tmc4671Spi::new(offset_sample_spi());

        let report = run_offset_sample(&mut tmc, &mut runtime, target).await;

        assert_eq!(report.status, 0, "target {target}");
        let spi = tmc.into_inner();
        let pairs = limit_and_offset_writes(&spi.writes);
        assert_eq!(
            pairs[..2],
            [
                (PID_TORQUE_FLUX_LIMITS.addr(), 0),
                (PID_TORQUE_FLUX_OFFSET.addr(), offset_register(target)),
            ],
            "target {target}"
        );
        crate::tmc_control::test_spi::assert_limit_plus_offset_within(
            &spi.writes,
            OFFSET_SAMPLE_LIMIT,
        );
        assert_offset_then_limit_restored(&spi.writes, 0);
    }
}

#[fixture_test]
async fn offset_diagnostic_restores_on_every_failure_path() {
    let mut baseline = Tmc4671Spi::new(offset_sample_spi());
    store_channel0_limit(OFFSET_SAMPLE_LIMIT);
    let _ = run_offset_sample(&mut baseline, &mut ready_runtime(), 300).await;
    let baseline_writes = baseline.into_inner().write_attempts;

    let single_failures = (0..baseline_writes.len()).map(|failed| {
        (
            std::format!("write {failed} {:?} fails once", baseline_writes[failed]),
            offset_sample_spi().fail_write_when(move |attempt, _, _| attempt == failed),
        )
    });
    let persistent_failures = baseline_writes.iter().map(|&(addr, _)| {
        (
            std::format!("every write to {addr:#04x} fails"),
            offset_sample_spi().fail_writes_to(addr),
        )
    });
    let read_failure = core::iter::once((
        std::string::String::from("mid-run STATUS_FLAGS read fails"),
        offset_sample_spi().fail_reads_from(STATUS_FLAGS.addr()),
    ));

    for (case, spi) in single_failures
        .chain(persistent_failures)
        .chain(read_failure)
    {
        crate::state::tmc::reset_all_tmc_channels();
        store_channel0_limit(OFFSET_SAMPLE_LIMIT);
        let mut runtime = ready_runtime();
        let mut tmc = Tmc4671Spi::new(spi);

        let _ = run_offset_sample(&mut tmc, &mut runtime, 300).await;

        let spi = tmc.inner();
        crate::tmc_control::test_spi::assert_limit_plus_offset_within(
            &spi.writes,
            OFFSET_SAMPLE_LIMIT,
        );
        let limit_or_offset_blocked =
            [PID_TORQUE_FLUX_LIMITS.addr(), PID_TORQUE_FLUX_OFFSET.addr()]
                .iter()
                .any(|addr| spi.fail_writes_to == Some(*addr));
        if limit_or_offset_blocked {
            assert!(runtime.offset_headroom_engaged(), "{case}");
            continue;
        }
        if runtime.offset_headroom_engaged() {
            maintenance_tick(&mut tmc, &mut runtime)
                .await
                .unwrap_or_else(|()| panic!("{case}: recovery tick failed"));
        }
        let spi = tmc.into_inner();
        assert_offset_then_limit_restored(&spi.writes, 0);
        crate::tmc_control::test_spi::assert_limit_plus_offset_within(
            &spi.writes,
            OFFSET_SAMPLE_LIMIT,
        );
        assert!(!runtime.offset_headroom_engaged(), "{case}");
    }
}

#[fixture_test]
async fn offset_diagnostic_never_restores_the_limit_after_a_failed_offset_clear() {
    let target_offset = offset_register(300);
    let lowered = (PID_TORQUE_FLUX_LIMITS.addr(), 700);
    let target_write = (PID_TORQUE_FLUX_OFFSET.addr(), target_offset);
    let clear = (PID_TORQUE_FLUX_OFFSET.addr(), 0);
    let full_limit = (PID_TORQUE_FLUX_LIMITS.addr(), OFFSET_SAMPLE_LIMIT);

    store_channel0_limit(OFFSET_SAMPLE_LIMIT);
    let mut runtime = ready_runtime();
    let mut clear_failures = 0;
    let transient = offset_sample_spi()
        .fail_reads_from(STATUS_FLAGS.addr())
        .fail_write_when(move |_, addr, value| {
            let fails = addr == PID_TORQUE_FLUX_OFFSET.addr() && value == 0 && clear_failures == 0;
            clear_failures += usize::from(fails);
            fails
        });
    let mut tmc = Tmc4671Spi::new(transient);

    let report = run_offset_sample(&mut tmc, &mut runtime, 300).await;

    assert_eq!(report.status, CURRENT_STEP_STATUS_SPI);
    let spi = tmc.into_inner();
    assert_eq!(
        limit_and_offset_writes(&spi.write_attempts),
        std::vec![lowered, target_write, clear, clear, full_limit]
    );
    assert_eq!(
        limit_and_offset_writes(&spi.writes),
        std::vec![lowered, target_write, clear, full_limit]
    );
    assert!(!runtime.offset_headroom_engaged());

    crate::state::tmc::reset_all_tmc_channels();
    store_channel0_limit(OFFSET_SAMPLE_LIMIT);
    let mut runtime = ready_runtime();
    let clear_blocked = std::rc::Rc::new(core::cell::Cell::new(true));
    let blocked = clear_blocked.clone();
    let persistent = offset_sample_spi()
        .fail_reads_from(STATUS_FLAGS.addr())
        .fail_write_when(move |_, addr, value| {
            blocked.get() && addr == PID_TORQUE_FLUX_OFFSET.addr() && value == 0
        });
    let mut tmc = Tmc4671Spi::new(persistent);

    let report = run_offset_sample(&mut tmc, &mut runtime, 300).await;

    assert_eq!(report.status, CURRENT_STEP_STATUS_SPI);
    let attempts = limit_and_offset_writes(&tmc.inner().write_attempts);
    assert_eq!(attempts[..2], [lowered, target_write]);
    assert!(
        attempts[2..].iter().all(|write| *write == clear),
        "{attempts:?}"
    );
    assert!(attempts.len() > 3, "the clear is retried: {attempts:?}");
    assert_eq!(
        limit_and_offset_writes(&tmc.inner().writes),
        std::vec![lowered, target_write]
    );
    assert!(runtime.offset_headroom_engaged());
    assert!(
        crate::state::tmc::tmc_channel0()
            .limits
            .offset_headroom_reserved(core::sync::atomic::Ordering::Relaxed)
    );

    for _ in 0..3 {
        assert!(maintenance_tick(&mut tmc, &mut runtime).await.is_err());
    }
    assert!(!tmc.inner().write_attempts.contains(&full_limit));
    assert!(runtime.offset_headroom_engaged());

    clear_blocked.set(false);
    maintenance_tick(&mut tmc, &mut runtime).await.unwrap();

    let spi = tmc.into_inner();
    assert_eq!(
        limit_and_offset_writes(&spi.writes),
        std::vec![lowered, target_write, clear, full_limit]
    );
    assert!(!runtime.offset_headroom_engaged());
    assert!(
        !crate::state::tmc::tmc_channel0()
            .limits
            .offset_headroom_reserved(core::sync::atomic::Ordering::Relaxed)
    );
    crate::tmc_control::test_spi::assert_limit_plus_offset_within(&spi.writes, OFFSET_SAMPLE_LIMIT);
}

#[fixture_test]
async fn offset_diagnostic_saves_the_released_offset_not_a_live_one() {
    let live_offset = offset_register(400);
    store_channel0_limit(OFFSET_SAMPLE_LIMIT);
    let tmc_state = crate::state::tmc::tmc_channel0();
    let mut runtime = ready_runtime();
    runtime.hold_offset_headroom_for_test(tmc_state, live_offset);
    let mut tmc = Tmc4671Spi::new(
        offset_sample_spi()
            .with_register(PID_TORQUE_FLUX_OFFSET, live_offset)
            .with_register(PID_TORQUE_FLUX_LIMITS, 500),
    );

    runtime
        .release_offset_headroom(&mut tmc, tmc_state)
        .await
        .expect("request entry releases the reservation");
    let report = run_offset_sample(&mut tmc, &mut runtime, 300).await;

    assert_eq!(report.status, 0);
    let spi = tmc.into_inner();
    let pairs = limit_and_offset_writes(&spi.writes);
    let target_at = pairs
        .iter()
        .position(|write| *write == (PID_TORQUE_FLUX_OFFSET.addr(), offset_register(300)))
        .expect("target offset written");
    assert!(
        pairs[target_at + 1..]
            .iter()
            .filter(|(addr, _)| *addr == PID_TORQUE_FLUX_OFFSET.addr())
            .all(|(_, value)| *value == 0),
        "{pairs:?}"
    );
    assert_offset_then_limit_restored(&spi.writes, 0);
    crate::tmc_control::test_spi::assert_limit_plus_offset_within(&spi.writes, OFFSET_SAMPLE_LIMIT);
}
