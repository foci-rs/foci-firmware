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
    runtime.set_motor_enabled_for_test(enabled);
    runtime.set_calibrated_for_test(calibrated);
    runtime
}

/// An SPI mock that reports the position-advanced-PI saved mode and a valid encoder resolution,
/// which every runner needs before it will excite the motor.
fn position_mode_spi() -> DiagnosticMockSpi {
    offset_sample_spi()
}

async fn run_request(
    request: TmcRequest,
    runner: Runner,
    spi: DiagnosticMockSpi,
    mut runtime: TmcControlRuntime,
    readiness: DiagnosticReadiness,
) -> (DiagnosticOutcome, DiagnosticMockSpi, MockDelay) {
    let mut tmc = Tmc4671Spi::new(spi);
    let mut delay = MockDelay::default();
    let mut power_stage = MockDiagnosticPowerStage::default();
    let context = DiagnosticContext {
        host_liveness_expired: None,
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

async fn run(
    runner: Runner,
    spi: DiagnosticMockSpi,
    runtime: TmcControlRuntime,
    readiness: DiagnosticReadiness,
) -> Run {
    let (outcome, spi, delay) =
        run_request(runner.request(), runner, spi, runtime, readiness).await;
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
            let (outcome, spi, delay) = run_request(
                request,
                runner,
                position_mode_spi(),
                ready_runtime(),
                readiness(false, false),
            )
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
