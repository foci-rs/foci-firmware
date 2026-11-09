//! Characterization pins for the four active-diagnostic runners.
//!
//! Each test passes on the unchanged runners and guards a gate, refusal or cleanup contract
//! that a refactor could otherwise change without any other test noticing.

use super::*;
use crate::tmc::{TmcRequest, TmcRequestKind};

#[derive(Clone, Copy, Debug)]
enum Runner {
    Voltage,
    CurrentStep,
    CurrentTorque,
    PositionOffset,
}

const ALL_RUNNERS: [Runner; 4] = [
    Runner::Voltage,
    Runner::CurrentStep,
    Runner::CurrentTorque,
    Runner::PositionOffset,
];

impl Runner {
    fn request(self) -> TmcRequest {
        match self {
            Runner::Voltage => tmc_voltage_step_test(0, 3, 44, -55, 6),
            Runner::CurrentStep => tmc_current_step_test(0, 7, CurrentStepAxis::Torque, 20, 3, 555),
            Runner::CurrentTorque => tmc_current_torque_sample_test(0, 5, 20, 0, 3, 555),
            Runner::PositionOffset => tmc_position_torque_offset_sample_test(0, 5, 20, 3, 555),
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum Unmet {
    NotEnabled,
    NotCalibrated,
    HomingActive,
    StepperActive,
}

const ALL_UNMET: [Unmet; 4] = [
    Unmet::NotEnabled,
    Unmet::NotCalibrated,
    Unmet::HomingActive,
    Unmet::StepperActive,
];

impl Unmet {
    fn label(self) -> &'static str {
        match self {
            Unmet::NotEnabled => "motor not enabled",
            Unmet::NotCalibrated => "not calibrated",
            Unmet::HomingActive => "homing active",
            Unmet::StepperActive => "stepper active",
        }
    }

    /// Exactly one readiness predicate is unmet; the other three are satisfied.
    fn runtime(self) -> TmcControlRuntime {
        match self {
            Unmet::NotEnabled => runtime_with(false, true),
            Unmet::NotCalibrated => runtime_with(true, false),
            Unmet::HomingActive | Unmet::StepperActive => runtime_with(true, true),
        }
    }

    fn readiness(self) -> DiagnosticReadiness {
        readiness(
            matches!(self, Unmet::HomingActive),
            matches!(self, Unmet::StepperActive),
        )
    }
}

struct Run {
    status: u8,
    spi: DiagnosticMockSpi,
    delays_ms: std::vec::Vec<u64>,
    delays_us: std::vec::Vec<u32>,
}

fn readiness(homing_active: bool, stepper_active: bool) -> DiagnosticReadiness {
    DiagnosticReadiness {
        homing_active,
        stepper_active,
        saved_voltage_limit: 777,
        adc_vm_offset: None,
    }
}

fn runtime_with(enabled: bool, calibrated: bool) -> TmcControlRuntime {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    runtime
        .seed()
        .motor_enabled(enabled)
        .calibrated(calibrated)
        .apply();
    runtime
}

/// An SPI mock that reports the position-advanced-PI saved mode and a valid encoder resolution,
/// which every runner needs before it will excite the motor.
fn position_mode_spi() -> DiagnosticMockSpi {
    offset_sample_spi()
}

async fn run_request_with<L: FnMut() -> bool>(
    request: TmcRequest,
    runner: Runner,
    spi: DiagnosticMockSpi,
    mut runtime: TmcControlRuntime,
    readiness: DiagnosticReadiness,
    mut liveness: Option<L>,
) -> (DiagnosticOutcome, DiagnosticMockSpi, MockDelay) {
    let mut tmc = Tmc4671Spi::new(spi);
    let mut delay = MockDelay::default();
    let mut power_stage = MockDiagnosticPowerStage::default();
    let context = DiagnosticContext {
        host_liveness_expired: liveness
            .as_mut()
            .map(|check| check as &mut dyn FnMut() -> bool),
        tmc: &mut tmc,
        runtime: &mut runtime,
        delay: &mut delay,
        power_stage: &mut power_stage,
        tmc_config: &TEST_TMC_CONFIG,
        feedback_config: crate::config::FeedbackConfig::abn_abn(),
        readiness,
    };
    let outcome = match runner {
        Runner::Voltage => run_voltage_step_request(request, context).await,
        Runner::CurrentStep => run_current_step_request(request, context).await,
        Runner::CurrentTorque => run_current_torque_sample_request(request, context).await,
        Runner::PositionOffset => run_position_torque_offset_sample_request(request, context).await,
    };
    (outcome, tmc.into_inner(), delay)
}

async fn run_request(
    request: TmcRequest,
    runner: Runner,
    spi: DiagnosticMockSpi,
    runtime: TmcControlRuntime,
    readiness: DiagnosticReadiness,
) -> (DiagnosticOutcome, DiagnosticMockSpi, MockDelay) {
    run_request_with(
        request,
        runner,
        spi,
        runtime,
        readiness,
        None::<fn() -> bool>,
    )
    .await
}

async fn run(
    runner: Runner,
    spi: DiagnosticMockSpi,
    runtime: TmcControlRuntime,
    readiness: DiagnosticReadiness,
) -> Run {
    let (outcome, spi, delay) = std::boxed::Box::pin(run_request(
        runner.request(),
        runner,
        spi,
        runtime,
        readiness,
    ))
    .await;
    let status = match outcome {
        DiagnosticOutcome::Handled(DiagnosticReport::VoltageStep(report)) => report.status,
        DiagnosticOutcome::Handled(DiagnosticReport::CurrentStep { report, .. }) => report.status,
        DiagnosticOutcome::Handled(DiagnosticReport::CurrentTorqueSample(report)) => report.status,
        _ => panic!("{runner:?}: expected a handled diagnostic report"),
    };
    Run {
        status,
        spi,
        delays_ms: delay.delays_ms,
        delays_us: delay.delays_us,
    }
}

fn assert_no_hardware_activity(label: &str, run: &Run) {
    assert!(
        run.spi.read_requests.is_empty(),
        "{label}: SPI reads: {:?}",
        run.spi.read_requests
    );
    assert!(
        run.spi.write_attempts.is_empty(),
        "{label}: SPI writes: {:?}",
        run.spi.write_attempts
    );
    assert!(
        run.delays_ms.is_empty() && run.delays_us.is_empty(),
        "{label}: delays"
    );
}

#[fixture_test]
fn every_runner_refuses_each_unmet_readiness_predicate_on_its_own() {
    pollster::block_on(async {
        store_channel0_limit(OFFSET_SAMPLE_LIMIT);
        for runner in ALL_RUNNERS {
            for unmet in ALL_UNMET {
                let label = std::format!("{runner:?} / {}", unmet.label());
                let run = std::boxed::Box::pin(run(
                    runner,
                    position_mode_spi(),
                    unmet.runtime(),
                    unmet.readiness(),
                ))
                .await;
                assert_eq!(run.status, CURRENT_STEP_STATUS_NOT_READY, "{label}");
                assert_no_hardware_activity(&label, &run);
            }
        }
    });
}

#[fixture_test]
fn every_runner_reports_spi_status_when_the_saved_mode_read_fails() {
    pollster::block_on(async {
        store_channel0_limit(OFFSET_SAMPLE_LIMIT);
        for runner in ALL_RUNNERS {
            let spi = position_mode_spi().fail_reads_from(MODE_RAMP_MODE_MOTION.addr());
            let run =
                std::boxed::Box::pin(run(runner, spi, ready_runtime(), readiness(false, false)))
                    .await;
            assert_eq!(run.status, CURRENT_STEP_STATUS_SPI, "{runner:?}");
            assert!(
                run.spi.write_attempts.is_empty(),
                "{runner:?}: wrote after a failed mode read"
            );
            assert!(
                run.delays_ms.is_empty() && run.delays_us.is_empty(),
                "{runner:?}"
            );
        }
    });
}

#[fixture_test]
fn runners_report_spi_status_when_the_second_setup_read_fails() {
    pollster::block_on(async {
        store_channel0_limit(OFFSET_SAMPLE_LIMIT);
        let cases = [
            (Runner::CurrentStep, PID_POSITION_ACTUAL.addr()),
            (Runner::CurrentTorque, PID_POSITION_ACTUAL.addr()),
            (Runner::PositionOffset, PID_TORQUE_FLUX_OFFSET.addr()),
        ];
        for (runner, addr) in cases {
            let spi = position_mode_spi().fail_reads_from(addr);
            let run =
                std::boxed::Box::pin(run(runner, spi, ready_runtime(), readiness(false, false)))
                    .await;
            assert_eq!(
                run.status, CURRENT_STEP_STATUS_SPI,
                "{runner:?} / read {addr:#04x}"
            );
            assert!(
                run.spi.write_attempts.is_empty(),
                "{runner:?}: wrote after a failed setup read"
            );
            assert!(
                run.delays_ms.is_empty() && run.delays_us.is_empty(),
                "{runner:?}"
            );
        }
    });
}

#[fixture_test]
fn every_runner_hands_a_non_diagnostic_request_back_untouched() {
    pollster::block_on(async {
        for runner in ALL_RUNNERS {
            let request = TmcRequest::new(0, TmcRequestKind::SetEnable(true));
            let (outcome, spi, delay) = std::boxed::Box::pin(run_request(
                request,
                runner,
                position_mode_spi(),
                ready_runtime(),
                readiness(false, false),
            ))
            .await;
            match outcome {
                DiagnosticOutcome::NotDiagnostic(TmcRequest {
                    channel: 0,
                    kind: TmcRequestKind::SetEnable(true),
                }) => {}
                _ => panic!("{runner:?}: expected the request back unchanged"),
            }
            assert!(
                spi.read_requests.is_empty() && spi.write_attempts.is_empty(),
                "{runner:?}"
            );
            assert!(
                delay.delays_ms.is_empty() && delay.delays_us.is_empty(),
                "{runner:?}"
            );
        }
    });
}

const SAVED_MODE: u32 = crate::tmc_register_values::MOTION_POSITION_ADVANCED_PI;
const POSITION_ACTUAL: u32 = 0x1234;

fn restoring_spi() -> DiagnosticMockSpi {
    position_mode_spi().with_register(PID_POSITION_ACTUAL, POSITION_ACTUAL)
}

/// The four writes the current-step and current-torque-sample runners always attempt last.
fn current_runner_cleanup() -> std::vec::Vec<(u8, u32)> {
    std::vec![
        (PID_TORQUE_FLUX_TARGET.addr(), 0),
        (PIDOUT_UQ_UD_LIMITS.addr(), 777),
        (PID_POSITION_TARGET.addr(), POSITION_ACTUAL),
        (MODE_RAMP_MODE_MOTION.addr(), SAVED_MODE),
    ]
}

#[fixture_test]
fn voltage_step_success_clears_the_external_voltage_and_restores_the_saved_mode() {
    pollster::block_on(async {
        let run = std::boxed::Box::pin(run(
            Runner::Voltage,
            position_mode_spi(),
            ready_runtime(),
            readiness(false, false),
        ))
        .await;

        assert_eq!(run.status, 0);
        let writes = &run.spi.write_attempts;
        assert!(writes.contains(&(UQ_UD_EXT.addr(), pack_voltage_ext(44, -55))));
        assert_eq!(
            writes[writes.len() - 3..],
            [
                (
                    MODE_RAMP_MODE_MOTION.addr(),
                    crate::tmc_register_values::MOTION_STOPPED
                ),
                (UQ_UD_EXT.addr(), 0),
                (MODE_RAMP_MODE_MOTION.addr(), SAVED_MODE),
            ]
        );
        assert_eq!(
            run.delays_ms,
            std::vec![6, 20],
            "sample delay, then the settle after the restore"
        );
    });
}

#[fixture_test]
fn voltage_step_attempts_every_cleanup_write_when_the_mode_writes_fail() {
    pollster::block_on(async {
        let spi = position_mode_spi().fail_writes_to(MODE_RAMP_MODE_MOTION.addr());
        let run = std::boxed::Box::pin(run(
            Runner::Voltage,
            spi,
            ready_runtime(),
            readiness(false, false),
        ))
        .await;

        assert_eq!(run.status, CURRENT_STEP_STATUS_SPI);
        let writes = &run.spi.write_attempts;
        assert_eq!(
            writes[writes.len() - 3..],
            [
                (
                    MODE_RAMP_MODE_MOTION.addr(),
                    crate::tmc_register_values::MOTION_STOPPED
                ),
                (UQ_UD_EXT.addr(), 0),
                (MODE_RAMP_MODE_MOTION.addr(), SAVED_MODE),
            ],
            "a failed mode write must not stop the external voltage clear or the mode restore"
        );
        assert!(run.spi.writes.contains(&(UQ_UD_EXT.addr(), 0)));
    });
}

#[fixture_test]
fn current_runners_still_restore_when_the_first_excitation_write_fails() {
    pollster::block_on(async {
        for runner in [Runner::CurrentStep, Runner::CurrentTorque] {
            let spi = restoring_spi().fail_writes_to(PID_TORQUE_FLUX_TARGET.addr());
            let run =
                std::boxed::Box::pin(run(runner, spi, ready_runtime(), readiness(false, false)))
                    .await;

            assert_eq!(run.status, CURRENT_STEP_STATUS_SPI, "{runner:?}");
            let mut expected = std::vec![(PID_TORQUE_FLUX_TARGET.addr(), 0)];
            expected.extend(current_runner_cleanup());
            assert_eq!(
                run.spi.write_attempts, expected,
                "{runner:?}: the failed cleanup write to the torque target must not stop the \
                 voltage limit, position target and mode restores"
            );
            assert!(
                run.delays_ms.is_empty(),
                "{runner:?}: no delay before the first write"
            );
        }
    });
}

#[fixture_test]
fn current_runners_still_restore_when_a_work_read_fails_after_the_first_settle() {
    pollster::block_on(async {
        for runner in [Runner::CurrentStep, Runner::CurrentTorque] {
            let spi = restoring_spi().fail_reads_from(ABN_DECODER_COUNT.addr());
            let run =
                std::boxed::Box::pin(run(runner, spi, ready_runtime(), readiness(false, false)))
                    .await;

            assert_eq!(run.status, CURRENT_STEP_STATUS_SPI, "{runner:?}");
            let writes = &run.spi.write_attempts;
            assert_eq!(
                writes[writes.len() - 4..],
                current_runner_cleanup()[..],
                "{runner:?}: cleanup after a failed work read"
            );
            assert_eq!(
                run.delays_ms.len(),
                1,
                "{runner:?}: only the first settle delay ran"
            );
        }
    });
}

#[fixture_test]
fn current_torque_sample_restores_the_position_advanced_mode_when_the_saved_mode_is_zero() {
    pollster::block_on(async {
        let spi = DiagnosticMockSpi::default()
            .with_register(ABN_DECODER_PPR, 1_000)
            .with_register(PID_POSITION_ACTUAL, POSITION_ACTUAL);
        let run = std::boxed::Box::pin(run(
            Runner::CurrentTorque,
            spi,
            ready_runtime(),
            readiness(false, false),
        ))
        .await;

        let writes = &run.spi.write_attempts;
        assert_eq!(
            writes[writes.len() - 4..],
            current_runner_cleanup()[..],
            "a saved mode of zero is restored as position-advanced-PI"
        );
    });
}

#[fixture_test]
fn offset_restore_failure_overrides_a_host_liveness_status_with_spi() {
    pollster::block_on(async {
        store_channel0_limit(OFFSET_SAMPLE_LIMIT);
        let spi = offset_sample_spi()
            .fail_write_when(|_, addr, value| addr == PID_TORQUE_FLUX_OFFSET.addr() && value == 0);
        let mut calls = 0u32;
        let expire_in_the_main_delay = || {
            calls += 1;
            calls >= 3
        };
        let (outcome, spi, delay) = std::boxed::Box::pin(run_request_with(
            tmc_position_torque_offset_sample_test(0, 4, 33, 150, 444),
            Runner::PositionOffset,
            spi,
            ready_runtime(),
            readiness(false, false),
            Some(expire_in_the_main_delay),
        ))
        .await;

        let DiagnosticOutcome::Handled(DiagnosticReport::CurrentTorqueSample(report)) = outcome
        else {
            panic!("expected position offset report");
        };
        assert_eq!(
            delay.delays_ms,
            std::vec![100, 50],
            "the work block ended on the expiry"
        );
        assert_eq!(
            report.status, CURRENT_STEP_STATUS_SPI,
            "a failed offset restore overrides the host-liveness status"
        );
        let offset_clears = spi
            .write_attempts
            .iter()
            .filter(|write| **write == (PID_TORQUE_FLUX_OFFSET.addr(), 0))
            .count();
        assert_eq!(offset_clears, 4, "the first attempt and the three retries");
        assert!(
            !spi.writes
                .contains(&(PID_TORQUE_FLUX_LIMITS.addr(), OFFSET_SAMPLE_LIMIT)),
            "the committed limit is not restored after a failed offset clear"
        );
    });
}
