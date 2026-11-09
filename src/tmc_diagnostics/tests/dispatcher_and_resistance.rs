use super::*;

#[test]
fn diagnostic_resistance_adapter_derives_the_bus_sense_from_the_readiness_offset() {
    use crate::resistance_identification::ResistanceBackend;

    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let mut delay = MockDelay::default();
    let mut tmc = Tmc4671Spi::new(DiagnosticMockSpi::default());
    let mut power_stage = MockDiagnosticPowerStage::default();
    let mut ctx = DiagnosticContext {
        host_liveness_expired: None,
        tmc: &mut tmc,
        runtime: &mut runtime,
        delay: &mut delay,
        power_stage: &mut power_stage,
        tmc_config: &TEST_TMC_CONFIG,
        feedback_config: crate::config::FeedbackConfig::abn_abn(),
        readiness: DiagnosticReadiness {
            homing_active: false,
            stepper_active: false,
            saved_voltage_limit: 16_000,
            adc_vm_offset: Some(crate::state::tmc::AdcVmOffsetSnapshot {
                offset_raw: 33_671,
                sample_count: 8,
            }),
        },
    };

    let adapter = super::resistance::DiagnosticResistanceBackend::new(&mut ctx);
    let sense = adapter.bus_voltage_sense().expect("offset present");

    assert_eq!(sense.offset_raw, 33_671);
    assert_eq!(sense.counts_per_volt_milli, 269_318);
}

#[test]
fn diagnostic_resistance_adapter_has_no_bus_sense_without_an_offset() {
    use crate::resistance_identification::ResistanceBackend;

    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let mut delay = MockDelay::default();
    let mut tmc = Tmc4671Spi::new(DiagnosticMockSpi::default());
    let mut power_stage = MockDiagnosticPowerStage::default();
    let mut ctx = DiagnosticContext {
        host_liveness_expired: None,
        tmc: &mut tmc,
        runtime: &mut runtime,
        delay: &mut delay,
        power_stage: &mut power_stage,
        tmc_config: &TEST_TMC_CONFIG,
        feedback_config: crate::config::FeedbackConfig::abn_abn(),
        readiness: DiagnosticReadiness {
            homing_active: false,
            stepper_active: false,
            saved_voltage_limit: 16_000,
            adc_vm_offset: None,
        },
    };

    let adapter = super::resistance::DiagnosticResistanceBackend::new(&mut ctx);

    assert_eq!(adapter.bus_voltage_sense(), None);
}

#[test]
fn dispatcher_returns_not_diagnostic_for_normal_request() {
    pollster::block_on(async {
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut delay = MockDelay::default();
        let mut tmc = Tmc4671Spi::new(DiagnosticMockSpi::default());
        let req = crate::tmc::tmc_set_current(0, 1000);

        let outcome = handle_diagnostic_request(
            req.clone(),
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

        let DiagnosticOutcome::NotDiagnostic(returned) = outcome else {
            panic!("expected NotDiagnostic");
        };
        assert_eq!(returned, req);
    });
}

#[test]
fn dispatcher_refuses_every_diagnostic_while_the_limit_reservation_is_engaged() {
    pollster::block_on(async {
        let reservation_state = crate::state::tmc::TmcChannelState::new();
        let requests = [
            tmc_position_torque_offset_sample_test(0, 4, 33, 3, 444),
            tmc_current_step_test(0, 7, CurrentStepAxis::Torque, 123, 4, 500),
        ];
        for req in requests {
            let mut runtime = ready_runtime();
            runtime.hold_offset_headroom_for_test(&reservation_state, 0x0400_0000);
            let mut delay = MockDelay::default();
            let mut tmc = Tmc4671Spi::new(DiagnosticMockSpi::default().with_read(0x8000_0003));

            let outcome = handle_diagnostic_request(
                req.clone(),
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

            let status = match outcome {
                DiagnosticOutcome::Handled(DiagnosticReport::CurrentTorqueSample(report)) => {
                    assert_eq!(report.kind, TorqueSampleKind::PositionTorqueOffset);
                    assert_eq!(report.oid, 4);
                    report.status
                }
                DiagnosticOutcome::Handled(DiagnosticReport::CurrentStep { report, .. }) => {
                    assert_eq!(report.oid, 7);
                    report.status
                }
                _ => panic!("expected a not-ready report for {:?}", req.kind),
            };
            assert_eq!(status, CURRENT_STEP_STATUS_NOT_READY);
            let spi = tmc.into_inner();
            assert!(spi.write_attempts.is_empty(), "{:?}", spi.write_attempts);
            assert!(spi.read_requests.is_empty(), "{:?}", spi.read_requests);
            assert!(delay.delays_ms.is_empty());
            assert!(runtime.offset_headroom_engaged());
        }
    });
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum RecordedResistanceEvent {
    Profile { oid: u8 },
    Axis { oid: u8, electrical_axis: u8 },
    Done { oid: u8, status: u8 },
}

#[derive(Default)]
struct RecordingDiagnosticSink {
    events: std::vec::Vec<RecordedResistanceEvent>,
}

impl DiagnosticReplySink for RecordingDiagnosticSink {
    fn foci_current_step_result(
        &mut self,
        _report_seq: u8,
        _axis: CurrentStepAxis,
        _report: CurrentStepReport,
    ) {
    }
    fn foci_current_vector_step_result(&mut self, _report_seq: u8, _report: CurrentStepReport) {}
    fn foci_current_torque_sample_pid_result(
        &mut self,
        _report_seq: u8,
        _report: &CurrentTorqueSampleReport,
    ) {
    }
    fn foci_current_torque_sample_result(
        &mut self,
        _report_seq: u8,
        _report: CurrentTorqueSampleReport,
    ) {
    }
    fn foci_current_torque_sample_detail_result(
        &mut self,
        _report_seq: u8,
        _report: &CurrentTorqueSampleReport,
    ) {
    }
    fn foci_voltage_step_result(&mut self, _report_seq: u8, _report: VoltageStepReport) {}
    fn foci_voltage_step_detail_result(&mut self, _report_seq: u8, _report: &VoltageStepReport) {}

    fn foci_resistance_profile(&mut self, _report_seq: u8, report: ResistanceProfileReport) {
        self.events
            .push(RecordedResistanceEvent::Profile { oid: report.oid });
    }

    fn foci_resistance_axis(&mut self, _report_seq: u8, report: ResistanceAxisReport) {
        self.events.push(RecordedResistanceEvent::Axis {
            oid: report.oid,
            electrical_axis: report.electrical_axis,
        });
    }

    fn foci_resistance_run(&mut self, _report_seq: u8, report: ResistanceRunReport) {
        self.events.push(RecordedResistanceEvent::Done {
            oid: report.oid,
            status: report.status,
        });
    }
}

#[fixture_test]
async fn resistance_test_request_dispatches_to_shared_runner() {
    let channel_state = crate::state::tmc::tmc_channel(0).unwrap();
    channel_state
        .arming
        .motor_sentinel
        .store(0x0002_0032, core::sync::atomic::Ordering::Relaxed);

    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let mut delay = MockDelay::default();
    let mut tmc = Tmc4671Spi::new(DiagnosticMockSpi::default());
    let req = crate::tmc::tmc_resistance_test(0, 7, 0);

    let outcome = handle_diagnostic_request(
        req,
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

    channel_state
        .arming
        .motor_sentinel
        .store(0, core::sync::atomic::Ordering::Relaxed);

    let DiagnosticOutcome::Handled(report) = outcome else {
        panic!("expected resistance test report");
    };

    let mut sink = RecordingDiagnosticSink::default();
    emit_diagnostic_report_ref(&mut sink, 0, &report);

    assert!(
        sink.events
            .iter()
            .any(|event| matches!(event, RecordedResistanceEvent::Done { oid: 7, .. }))
    );
}

#[fixture_test]
fn resistance_trip_lowers_board_stage_before_clearing_shared_state() {
    let channel_state = crate::state::tmc::tmc_channel0();
    let stepper_state = crate::state::stepper::stepper_channel0();
    channel_state.reset();
    stepper_state.reset();
    channel_state
        .arming
        .motor_armed
        .store(true, core::sync::atomic::Ordering::Relaxed);
    stepper_state
        .timer_active_mirror
        .store(true, core::sync::atomic::Ordering::Relaxed);

    let mut runtime = ready_runtime();
    let mut delay = MockDelay::default();
    let mut tmc = Tmc4671Spi::new(DiagnosticMockSpi::default());
    let mut power_stage = MockDiagnosticPowerStage::default();
    let mut ctx = DiagnosticContext {
        host_liveness_expired: None,
        tmc: &mut tmc,
        runtime: &mut runtime,
        delay: &mut delay,
        power_stage: &mut power_stage,
        tmc_config: &TEST_TMC_CONFIG,
        feedback_config: crate::config::FeedbackConfig::abn_abn(),
        readiness: DiagnosticReadiness {
            homing_active: false,
            stepper_active: false,
            saved_voltage_limit: 777,
            adc_vm_offset: None,
        },
    };

    {
        let mut backend = super::resistance::DiagnosticResistanceBackend::new(&mut ctx);
        crate::resistance_identification::ResistanceBackend::set_enable_pin(&mut backend, true);
        crate::resistance_identification::ResistanceBackend::set_enable_pin(&mut backend, false);
    }
    assert_eq!(power_stage.trip_calls, 0);
    assert!(runtime.is_motor_enabled());
    assert!(runtime.is_calibrated());

    let mut ctx = DiagnosticContext {
        host_liveness_expired: None,
        tmc: &mut tmc,
        runtime: &mut runtime,
        delay: &mut delay,
        power_stage: &mut power_stage,
        tmc_config: &TEST_TMC_CONFIG,
        feedback_config: crate::config::FeedbackConfig::abn_abn(),
        readiness: DiagnosticReadiness {
            homing_active: false,
            stepper_active: false,
            saved_voltage_limit: 777,
            adc_vm_offset: None,
        },
    };
    {
        let mut backend = super::resistance::DiagnosticResistanceBackend::new(&mut ctx);
        crate::resistance_identification::ResistanceBackend::trip_power_stage(&mut backend);
    }

    assert_eq!(power_stage.trip_calls, 1);
    assert!(power_stage.motor_armed_at_trip);
    assert!(!runtime.is_motor_enabled());
    assert!(!runtime.is_calibrated());
    assert!(
        !channel_state
            .arming
            .motor_armed
            .load(core::sync::atomic::Ordering::Relaxed)
    );
    assert!(
        !stepper_state
            .timer_active_mirror
            .load(core::sync::atomic::Ordering::Relaxed)
    );
    channel_state.reset();
    stepper_state.reset();
}

#[fixture_test]
async fn resistance_test_not_armed_reports_no_axes() {
    let channel_state = crate::state::tmc::tmc_channel(0).unwrap();
    channel_state
        .arming
        .motor_sentinel
        .store(0x0002_0032, core::sync::atomic::Ordering::Relaxed);

    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let mut delay = MockDelay::default();
    let mut tmc = Tmc4671Spi::new(DiagnosticMockSpi::default());
    let req = crate::tmc::tmc_resistance_test(0, 9, 0);

    let outcome = handle_diagnostic_request(
        req,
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

    channel_state
        .arming
        .motor_sentinel
        .store(0, core::sync::atomic::Ordering::Relaxed);

    let DiagnosticOutcome::Handled(DiagnosticReport::ResistanceTest { profile, run, axes }) =
        outcome
    else {
        panic!("expected resistance test report");
    };
    assert_eq!(profile.oid, 9);
    assert_eq!(
        run.status,
        crate::resistance_identification::ResistanceError::NotArmed.status_code()
    );
    assert!(axes.is_none());
}

#[fixture_test]
async fn resistance_test_uses_board_monotonic_for_sample_timing() {
    let channel_state = crate::state::tmc::tmc_channel(0).unwrap();
    channel_state
        .arming
        .motor_sentinel
        .store(0x0002_0032, core::sync::atomic::Ordering::Relaxed);
    channel_state
        .motion_scale
        .encoder_ppr
        .store(1_000, core::sync::atomic::Ordering::Relaxed);

    let mut runtime = ready_runtime();
    let mut delay = MockDelay {
        advance_on_delay: true,
        advance_on_now_us: 3_000,
        ..MockDelay::default()
    };
    let raw_spi = DiagnosticMockSpi::default()
        .with_read(2_000)
        .with_read(0x0002_0032)
        .with_read(7)
        .with_read(u32::from(TEST_TMC_CONFIG.pwm_maxcnt))
        .with_read((u32::from(TEST_TMC_CONFIG.bbm_h) << 8) | u32::from(TEST_TMC_CONFIG.bbm_l))
        .with_read(
            (u32::from(TEST_TMC_CONFIG.dsadc_mdec_b) << 16)
                | u32::from(TEST_TMC_CONFIG.dsadc_mdec_a),
        )
        .with_read(0)
        .with_read(0)
        .with_read(0)
        .with_read(0);
    let mut tmc = Tmc4671Spi::new(raw_spi);
    let req = crate::tmc::tmc_resistance_test(0, 10, 0);

    let outcome = handle_diagnostic_request(
        req,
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
                saved_voltage_limit: 2_000,
                adc_vm_offset: None,
            },
        },
    )
    .await;

    channel_state
        .arming
        .motor_sentinel
        .store(0, core::sync::atomic::Ordering::Relaxed);
    channel_state
        .motion_scale
        .encoder_ppr
        .store(0, core::sync::atomic::Ordering::Relaxed);

    let DiagnosticOutcome::Handled(DiagnosticReport::ResistanceTest { run, axes, .. }) = outcome
    else {
        panic!("expected resistance test report");
    };
    assert_eq!(
        run.status,
        crate::resistance_identification::ResistanceError::TimingRejected.status_code()
    );
    assert!(axes.is_none());
    assert!(delay.now_us.get() > 0);
}

#[fixture_test]
async fn resistance_test_rejects_during_homing_without_invoking_runner() {
    let channel_state = crate::state::tmc::tmc_channel(0).unwrap();
    channel_state
        .arming
        .motor_sentinel
        .store(0x0002_0032, core::sync::atomic::Ordering::Relaxed);

    let mut runtime = ready_runtime();
    let mut delay = MockDelay::default();
    let mut tmc = Tmc4671Spi::new(DiagnosticMockSpi::default());
    let req = crate::tmc::tmc_resistance_test(0, 11, 0);

    let outcome = handle_diagnostic_request(
        req,
        DiagnosticContext {
            host_liveness_expired: None,
            tmc: &mut tmc,
            runtime: &mut runtime,
            delay: &mut delay,
            power_stage: &mut MockDiagnosticPowerStage::default(),
            tmc_config: &TEST_TMC_CONFIG,
            feedback_config: crate::config::FeedbackConfig::abn_abn(),
            readiness: DiagnosticReadiness {
                homing_active: true,
                stepper_active: false,
                saved_voltage_limit: 777,
                adc_vm_offset: None,
            },
        },
    )
    .await;

    channel_state
        .arming
        .motor_sentinel
        .store(0, core::sync::atomic::Ordering::Relaxed);

    let DiagnosticOutcome::Handled(DiagnosticReport::ResistanceTest { profile, run, axes }) =
        outcome
    else {
        panic!("expected resistance test report");
    };
    assert_eq!(profile.oid, 11);
    assert_eq!(run.status, CURRENT_STEP_STATUS_NOT_READY);
    assert!(axes.is_none());
    assert!(
        tmc.into_inner().writes.is_empty(),
        "expected no SPI writes (no energizing) while homing is active"
    );
}

#[test]
fn resistance_backend_delay_ms_liveness_expiry_injects_one_shot_error_then_recovers() {
    pollster::block_on(async {
        let mut runtime = ready_runtime();
        let mut delay = MockDelay::default();
        let mut tmc = Tmc4671Spi::new(DiagnosticMockSpi::default());
        let mut power_stage = MockDiagnosticPowerStage::default();
        let mut calls = 0u32;
        let mut expire_after_final_slice = || {
            calls += 1;
            calls >= 3
        };
        let mut ctx = DiagnosticContext {
            tmc: &mut tmc,
            runtime: &mut runtime,
            delay: &mut delay,
            power_stage: &mut power_stage,
            tmc_config: &TEST_TMC_CONFIG,
            feedback_config: crate::config::FeedbackConfig::abn_abn(),
            readiness: DiagnosticReadiness {
                homing_active: false,
                stepper_active: false,
                saved_voltage_limit: 777,
                adc_vm_offset: None,
            },
            host_liveness_expired: Some(&mut expire_after_final_slice),
        };
        let mut backend = super::resistance::DiagnosticResistanceBackend::new(&mut ctx);

        crate::resistance_identification::ResistanceBackend::delay_ms(&mut backend, 150).await;

        let first = crate::resistance_identification::ResistanceBackend::write_register(
            &mut backend,
            0x01,
            0,
        )
        .await;

        let second = crate::resistance_identification::ResistanceBackend::write_register(
            &mut backend,
            0x01,
            5,
        )
        .await;

        let third = crate::resistance_identification::ResistanceBackend::write_register(
            &mut backend,
            0x01,
            9,
        )
        .await;

        let aborted = backend.host_liveness_aborted();

        assert!(aborted);
        assert!(first.is_err());
        assert!(second.is_ok());
        assert!(third.is_ok());
        assert_eq!(delay.delays_ms, std::vec![100, 50]);
    });
}

#[test]
fn resistance_terminal_status_prefers_host_liveness_over_backend_error_status() {
    use crate::resistance_identification::ResistanceError;

    assert_eq!(
        super::resistance::terminal_status(ResistanceError::BackendIo, true),
        crate::commissioning::run_types::CommissionError::HostLivenessExpired.status_code()
    );
}

#[test]
fn resistance_terminal_status_uses_error_status_when_not_liveness_aborted() {
    use crate::resistance_identification::ResistanceError;

    assert_eq!(
        super::resistance::terminal_status(ResistanceError::BackendIo, false),
        ResistanceError::BackendIo.status_code()
    );
}

#[fixture_test]
async fn resistance_test_request_host_liveness_expiry_reports_dedicated_status() {
    let channel_state = crate::state::tmc::tmc_channel(0).unwrap();
    channel_state
        .arming
        .motor_sentinel
        .store(0x0002_0032, core::sync::atomic::Ordering::Relaxed);

    let raw_spi = DiagnosticMockSpi::default()
        .with_read(1600)
        .with_read(0x0002_0032)
        .with_read(7)
        .with_read(3999)
        .with_read(2313)
        .with_read(21_692_747)
        .with_read(0)
        .with_read(0);
    let mut tmc = Tmc4671Spi::new(raw_spi);
    let mut runtime = ready_runtime();
    let mut delay = MockDelay::default();
    let mut power_stage = MockDiagnosticPowerStage::default();
    let mut calls = 0u32;
    let mut expire_during_settle_final_slice = || {
        calls += 1;
        calls >= 4
    };
    let ctx = DiagnosticContext {
        tmc: &mut tmc,
        runtime: &mut runtime,
        delay: &mut delay,
        power_stage: &mut power_stage,
        tmc_config: &TEST_TMC_CONFIG,
        feedback_config: crate::config::FeedbackConfig::abn_abn(),
        readiness: DiagnosticReadiness {
            homing_active: false,
            stepper_active: false,
            saved_voltage_limit: 777,
            adc_vm_offset: None,
        },
        host_liveness_expired: Some(&mut expire_during_settle_final_slice),
    };

    let outcome = super::resistance::run_resistance_test_request(
        crate::tmc::tmc_resistance_test(0, 7, 0),
        ctx,
    )
    .await;

    channel_state
        .arming
        .motor_sentinel
        .store(0, core::sync::atomic::Ordering::Relaxed);

    let DiagnosticOutcome::Handled(DiagnosticReport::ResistanceTest { run, .. }) = outcome else {
        panic!("expected resistance test report");
    };

    assert_eq!(
        run.status,
        crate::commissioning::run_types::CommissionError::HostLivenessExpired.status_code()
    );
    assert_eq!(delay.delays_ms, std::vec![100, 100, 50]);
    let raw_spi = tmc.into_inner();
    let restore_tail = &raw_spi.write_attempts[raw_spi.write_attempts.len() - 4..];
    assert_eq!(
        restore_tail,
        [
            (
                foci_tmc4671::registers::MODE_RAMP_MODE_MOTION.addr(),
                foci_tmc4671::registers::MotionMode::Stopped as u32
            ),
            (foci_tmc4671::registers::UQ_UD_EXT.addr(), 0),
            (foci_tmc4671::registers::PWM_SV_CHOP.addr(), 0),
            (foci_tmc4671::registers::PIDOUT_UQ_UD_LIMITS.addr(), 1600),
        ]
    );
}

#[fixture_test]
async fn resistance_test_request_genuine_spi_failure_reports_generic_status() {
    let channel_state = crate::state::tmc::tmc_channel(0).unwrap();
    channel_state
        .arming
        .motor_sentinel
        .store(0x0002_0032, core::sync::atomic::Ordering::Relaxed);

    let raw_spi = DiagnosticMockSpi::default()
        .with_read(1600)
        .with_read(0x0002_0032)
        .with_read(7)
        .with_read(3999)
        .with_read(2313)
        .with_read(21_692_747)
        .with_read(0)
        .with_read(0)
        .fail_writes_to(foci_tmc4671::registers::PHI_E_EXT.addr());
    let mut tmc = Tmc4671Spi::new(raw_spi);
    let mut runtime = ready_runtime();
    let mut delay = MockDelay::default();
    let mut power_stage = MockDiagnosticPowerStage::default();
    let ctx = DiagnosticContext {
        tmc: &mut tmc,
        runtime: &mut runtime,
        delay: &mut delay,
        power_stage: &mut power_stage,
        tmc_config: &TEST_TMC_CONFIG,
        feedback_config: crate::config::FeedbackConfig::abn_abn(),
        readiness: DiagnosticReadiness {
            homing_active: false,
            stepper_active: false,
            saved_voltage_limit: 777,
            adc_vm_offset: None,
        },
        host_liveness_expired: None,
    };

    let outcome = super::resistance::run_resistance_test_request(
        crate::tmc::tmc_resistance_test(0, 7, 0),
        ctx,
    )
    .await;

    channel_state
        .arming
        .motor_sentinel
        .store(0, core::sync::atomic::Ordering::Relaxed);

    let DiagnosticOutcome::Handled(DiagnosticReport::ResistanceTest { run, .. }) = outcome else {
        panic!("expected resistance test report");
    };

    assert_eq!(
        run.status,
        crate::resistance_identification::ResistanceError::BackendIo.status_code()
    );
    assert_ne!(
        run.status,
        crate::commissioning::run_types::CommissionError::HostLivenessExpired.status_code()
    );
    let raw_spi = tmc.into_inner();
    let restore_tail = &raw_spi.write_attempts[raw_spi.write_attempts.len() - 4..];
    assert_eq!(
        restore_tail,
        [
            (
                foci_tmc4671::registers::MODE_RAMP_MODE_MOTION.addr(),
                foci_tmc4671::registers::MotionMode::Stopped as u32
            ),
            (foci_tmc4671::registers::UQ_UD_EXT.addr(), 0),
            (foci_tmc4671::registers::PWM_SV_CHOP.addr(), 0),
            (foci_tmc4671::registers::PIDOUT_UQ_UD_LIMITS.addr(), 1600),
        ]
    );
}
