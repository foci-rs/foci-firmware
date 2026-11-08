//! Pins for `step_electrical_identification`, driven from the start of the inductance capture.
//!
//! The resistance states hand the poll to the resistance runner, which has its own tests; the pins
//! here start at `InductanceSetup` with a resistance result in place and drive the setup, the
//! velocity wait, the capture, the evaluation, the restore, the cooldown and the model assembly
//! for both sequences that reach this function. Runs of polls that differ only in their numbers
//! are merged in the golden traces.

use super::support::{self, MAX_POLLS};
use crate::commission_dispatch::test_support::{MockBackend, SHARED_STATE_MUTEX};
use crate::commissioning::inner::electrical_identification::step_electrical_identification;
use crate::commissioning::inner::electrical_identification::tests::representative_data;
use crate::commissioning::inner::{ElectricalIdentificationState, InnerPhase};
use crate::commissioning::run_types::InnerSequence;
use crate::commissioning::types::StepResult;
use crate::selftest::{CommissionDiagnostics, SelftestResults, SelftestStage};
use foci_tmc4671::registers::{OPENLOOP_VELOCITY_ACTUAL, STATUS_FLAGS};

const GOLDEN_TRACE: &str = include_str!("golden/electrical_id.txt");
const GOLDEN_SWEEP: &str = include_str!("golden/electrical_id_sweep.txt");
const GOLDEN_RESISTANCE: &str = include_str!("golden/electrical_id_resistance.txt");
const GOLDEN_RESISTANCE_SWEEP: &str = include_str!("golden/electrical_id_resistance_sweep.txt");

const TARGET_PHI_DELTA: u32 = 20 * 65_536;
const CURRENT: u32 = (((-84i16) as u16 as u32) << 16) | 20;
const VELOCITY_TARGET_RPM: u32 = 1_200;

#[derive(Clone, Copy)]
struct Knobs {
    name: &'static str,
    current: u32,
    encoder_after: u32,
    reject_pre_status: bool,
    reject_capture_status: bool,
    velocity: u32,
    samples: u32,
    pre_status: u32,
}

const GOOD: Knobs = Knobs {
    name: "accepted",
    current: CURRENT,
    encoder_after: 2,
    reject_pre_status: false,
    reject_capture_status: false,
    velocity: VELOCITY_TARGET_RPM,
    samples: 100,
    pre_status: 0,
};

fn phi_for(index: u32, count: u32) -> u32 {
    (index * TARGET_PHI_DELTA / count) & 0xffff
}

fn fixture(knobs: Knobs) -> MockBackend {
    let mut backend = MockBackend::new();
    let phis: std::vec::Vec<u32> = core::iter::once(0)
        .chain((1..=knobs.samples).map(|i| phi_for(i, knobs.samples)))
        .collect();
    backend.set_openloop_phi_sequence(&phis, 0);
    backend.set_pid_torque_flux_actual_sequence(&[knobs.current; 128]);
    backend.set_abn_decoder_count_sequence(&[0, knobs.encoder_after]);
    let _ = backend
        .registers
        .insert(OPENLOOP_VELOCITY_ACTUAL.addr(), knobs.velocity);
    let _ = backend.registers.insert(STATUS_FLAGS.addr(), 0);
    backend
}

fn start_phase() -> InnerPhase {
    InnerPhase::ElectricalIdentification {
        state: ElectricalIdentificationState::InductanceSetup,
        data: representative_data(),
    }
}

fn evidence_summary(phase: &InnerPhase) -> std::string::String {
    match phase {
        InnerPhase::CurrentTune { inductance, .. } => std::format!(
            "evidence(warn {} status_or {} freq {} elapsed {} enc_delta {})",
            inductance.run.warning_flags,
            inductance.run.status_flags_or,
            inductance.run.realized_frequency_millihz,
            inductance.run.elapsed_us,
            inductance.run.encoder_delta_counts,
        ),
        _ => std::string::String::new(),
    }
}

fn selftest_stages(results: &SelftestResults) -> std::string::String {
    std::format!(
        "r={:?} l={:?}",
        results
            .stage(SelftestStage::RModelEvidence)
            .map(|v| (v.status, v.value)),
        results
            .stage(SelftestStage::LModelEvidence)
            .map(|v| (v.status, v.value)),
    )
}

fn diagnostics_summary(diagnostics: &CommissionDiagnostics, detail: bool) -> std::string::String {
    diagnostics
        .iter()
        .map(|e| {
            if detail {
                std::format!(
                    "[{} {} {} {} {} {}]",
                    e.phase,
                    e.code,
                    e.status,
                    e.value0,
                    e.value1,
                    e.value2
                )
            } else {
                std::format!("[{} {} {}]", e.phase, e.code, e.status)
            }
        })
        .collect::<std::string::String>()
}

struct Run {
    lines: std::vec::Vec<std::string::String>,
    end: std::string::String,
    raw_ops: usize,
}

async fn run(
    knobs: Knobs,
    sequence: InnerSequence,
    fail_raw_op: Option<(usize, bool)>,
    trace: bool,
) -> Run {
    let _guard = SHARED_STATE_MUTEX.lock().await;
    let mut backend = fixture(knobs);
    backend.fail_raw_op = fail_raw_op;
    let mut phase = start_phase();
    let mut results = SelftestResults::default();
    let mut diagnostics = CommissionDiagnostics::default();
    let name = std::format!("{}/{:?}", knobs.name, sequence);
    let mut lines = std::vec::Vec::new();
    for _ in 0..MAX_POLLS {
        if let InnerPhase::ElectricalIdentification { state, .. } = &phase {
            let reject = match state {
                ElectricalIdentificationState::InductanceReadPreStatus { .. } => {
                    knobs.reject_pre_status
                }
                ElectricalIdentificationState::InductanceReadStatus { .. } => {
                    knobs.reject_capture_status
                }
                _ => false,
            };
            if reject {
                let _ = backend.registers.insert(STATUS_FLAGS.addr(), u32::MAX);
            } else if matches!(
                state,
                ElectricalIdentificationState::InductanceReadPreStatus { .. }
            ) {
                let _ = backend
                    .registers
                    .insert(STATUS_FLAGS.addr(), knobs.pre_status);
            } else if matches!(
                state,
                ElectricalIdentificationState::InductanceReadStatus { .. }
            ) {
                let _ = backend.registers.insert(STATUS_FLAGS.addr(), 0);
            }
        }
        let result = if trace {
            traced_poll!(
                lines,
                name,
                phase,
                backend,
                step_electrical_identification(
                    &mut phase,
                    sequence,
                    &mut results,
                    &mut diagnostics,
                    &mut backend,
                )
            )
        } else {
            step_electrical_identification(
                &mut phase,
                sequence,
                &mut results,
                &mut diagnostics,
                &mut backend,
            )
            .await
        };
        match result {
            StepResult::At(deadline) => backend.elapsed_us_value = deadline,
            StepResult::ReadyNow => {}
            other => {
                let end = std::format!(
                    "{} {} {} selftest[{}] diag {} en={}",
                    support::render_result(&other),
                    support::phase_label(&phase),
                    evidence_summary(&phase),
                    selftest_stages(&results),
                    diagnostics_summary(&diagnostics, trace),
                    u8::from(backend.enable_pin),
                );
                return Run {
                    lines,
                    end,
                    raw_ops: backend.raw_op_count,
                };
            }
        }
    }
    Run {
        lines,
        end: std::string::String::from("STUCK"),
        raw_ops: backend.raw_op_count,
    }
}

const REJECTS: [Knobs; 8] = [
    Knobs {
        name: "encoder-motion",
        encoder_after: 1_600,
        ..GOOD
    },
    Knobs {
        name: "pre-status-rejected",
        reject_pre_status: true,
        ..GOOD
    },
    Knobs {
        name: "capture-status-rejected",
        reject_capture_status: true,
        ..GOOD
    },
    Knobs {
        name: "no-velocity",
        velocity: 0,
        ..GOOD
    },
    Knobs {
        name: "no-quadrature-signal",
        current: 0,
        ..GOOD
    },
    Knobs {
        name: "frequency-out-of-range",
        samples: 90,
        ..GOOD
    },
    Knobs {
        name: "ramp-overshoots-velocity",
        velocity: 1_300,
        ..GOOD
    },
    Knobs {
        name: "tolerated-status-bit",
        pre_status: 1 << 17,
        ..GOOD
    },
];

const SEQUENCES: [InnerSequence; 2] = [InnerSequence::Selftest, InnerSequence::Commission];

async fn record_traces() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    for sequence in SEQUENCES {
        let run = run(GOOD, sequence, None, true).await;
        lines.extend(support::collapse_runs(&run.lines));
        lines.push(std::format!("end {}/{sequence:?}: {}", GOOD.name, run.end));
    }
    for knobs in REJECTS {
        let run = run(knobs, InnerSequence::Commission, None, true).await;
        lines.extend(support::collapse_runs(&run.lines));
        lines.push(std::format!("end {}: {}", knobs.name, run.end));
    }
    lines
}

async fn record_sweep() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    for sequence in SEQUENCES {
        let clean = run(GOOD, sequence, None, false).await;
        for (mode, permanent) in [("once", false), ("from", true)] {
            let mut group: Option<(usize, usize, std::string::String)> = None;
            for n in 1..=clean.raw_ops {
                let end = run(GOOD, sequence, Some((n, permanent)), false).await.end;
                match &mut group {
                    Some((_, last, current)) if *current == end => *last = n,
                    _ => {
                        if let Some((first, last, current)) = group.take() {
                            lines.push(std::format!(
                                "{sequence:?} {mode} ops {first}-{last} | {current}"
                            ));
                        }
                        group = Some((n, n, end));
                    }
                }
            }
            if let Some((first, last, current)) = group {
                lines.push(std::format!(
                    "{sequence:?} {mode} ops {first}-{last} | {current}"
                ));
            }
        }
    }
    lines
}

#[test]
fn electrical_id_per_poll_trace_matches_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden("electrical_id", &record_traces().await, GOLDEN_TRACE);
    });
}

#[test]
fn electrical_id_failed_operation_table_matches_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden("electrical_id sweep", &record_sweep().await, GOLDEN_SWEEP);
    });
}

#[ignore = "regenerates the golden records; run by hand"]
#[test]
fn regenerate_electrical_id_golden() {
    pollster::block_on(async {
        support::write_golden("electrical_id.txt", &record_traces().await);
        support::write_golden("electrical_id_sweep.txt", &record_sweep().await);
    });
}

fn phase_with(state: ElectricalIdentificationState) -> InnerPhase {
    InnerPhase::ElectricalIdentification {
        state,
        data: representative_data(),
    }
}

async fn poll_phase(
    phase: &mut InnerPhase,
    sequence: InnerSequence,
    backend: &mut MockBackend,
) -> std::string::String {
    let mut results = SelftestResults::default();
    let mut diagnostics = CommissionDiagnostics::default();
    let result =
        step_electrical_identification(phase, sequence, &mut results, &mut diagnostics, backend)
            .await;
    support::render_result(&result)
}

#[test]
fn a_poll_outside_the_electrical_identification_phase_does_nothing() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut phase = InnerPhase::AdcCalibrate(crate::commissioning::inner::AdcCalState::Setup);
        let mut backend = fixture(GOOD);
        let result = poll_phase(&mut phase, InnerSequence::Commission, &mut backend).await;
        assert_eq!(result, "ReadyNow");
        assert!(backend.spi_log.is_empty());
    });
}

#[test]
fn resistance_start_refuses_an_unusable_encoder_or_an_unschedulable_run_before_any_io() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;

        let mut backend = fixture(GOOD);
        backend.mechanical_encoder_quadrature_counts_per_rev_value = 0;
        let mut phase = phase_with(ElectricalIdentificationState::ResistanceStart);
        let encoder = poll_phase(&mut phase, InnerSequence::Commission, &mut backend).await;
        assert_eq!(encoder, "InnerFailed(EncoderFault)");
        assert!(backend.spi_log.is_empty());

        let mut backend = fixture(GOOD);
        backend.elapsed_us_value = u64::MAX;
        let mut phase = phase_with(ElectricalIdentificationState::ResistanceStart);
        let schedule = poll_phase(&mut phase, InnerSequence::Commission, &mut backend).await;
        assert!(schedule.starts_with("InnerFailed("), "{schedule}");
        assert!(backend.spi_log.is_empty());

        let mut backend = fixture(GOOD);
        let mut phase = phase_with(ElectricalIdentificationState::ResistanceStart);
        let started = poll_phase(&mut phase, InnerSequence::Commission, &mut backend).await;
        assert_eq!(started, "ReadyNow");
        assert_eq!(
            support::phase_label(&phase),
            "ElectricalIdentification/ResistanceIdentify"
        );
    });
}

fn setup_operation(operation: u8) -> ElectricalIdentificationState {
    ElectricalIdentificationState::InductanceSetupOperation { operation }
}

#[test]
fn an_interlock_that_trips_during_the_last_setup_write_fails_before_the_enable_pin_is_raised() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(GOOD);
        backend.trip_interlock_on_write = Some(STATUS_FLAGS.addr());
        let mut phase = phase_with(setup_operation(9));

        let first = poll_phase(&mut phase, InnerSequence::Commission, &mut backend).await;

        assert_eq!(first, "ReadyNow");
        assert_eq!(
            support::phase_label(&phase),
            "ElectricalIdentification/InductanceRestore"
        );
        assert!(!backend.enable_pin);
        assert!(!backend.spi_log.iter().any(|op| matches!(
            op,
            crate::commission_dispatch::test_support::SpiOp::EnablePin(true)
        )));
    });
}

#[test]
fn schedule_overflow_in_the_drive_and_start_phi_states_starts_the_restore() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let domain = crate::commissioning::encoder_domain::EncoderDomain::new(4000).unwrap();
        for state in [
            ElectricalIdentificationState::InductanceApplyDrive { encoder_start: 0 },
            ElectricalIdentificationState::InductanceReadStartPhi {
                encoder_start: 0,
                encoder_domain: domain,
                status_flags_or: 0,
            },
        ] {
            let mut backend = fixture(GOOD);
            backend.elapsed_us_value = u64::MAX;
            let mut phase = phase_with(state);
            let result = poll_phase(&mut phase, InnerSequence::Commission, &mut backend).await;
            assert_eq!(result, "ReadyNow");
            assert_eq!(
                support::phase_label(&phase),
                "ElectricalIdentification/InductanceRestore"
            );
        }
    });
}

#[test]
fn the_wait_states_return_their_deadline_without_register_io_until_it_passes() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let domain = crate::commissioning::encoder_domain::EncoderDomain::new(4000).unwrap();
        for (state, label) in [
            (
                ElectricalIdentificationState::InductanceDriveSettle {
                    deadline_us: 500,
                    encoder_start: 0,
                    encoder_domain: domain,
                },
                "ElectricalIdentification/InductanceDriveSettle",
            ),
            (
                ElectricalIdentificationState::InductanceDisable { deadline_us: 500 },
                "ElectricalIdentification/InductanceDisable",
            ),
        ] {
            let mut backend = fixture(GOOD);
            backend.elapsed_us_value = 499;
            let mut phase = phase_with(state);
            let early = poll_phase(&mut phase, InnerSequence::Commission, &mut backend).await;
            assert_eq!(early, "At(500)");
            assert!(backend.spi_log.is_empty());
            assert_eq!(support::phase_label(&phase), label);
        }
    });
}

fn restore_at_last_operation(
    primary_error: Option<crate::commissioning::run_types::CommissionError>,
    evidence: Option<crate::commissioning::types::InductanceEvidence>,
) -> ElectricalIdentificationState {
    ElectricalIdentificationState::InductanceRestore {
        operation: crate::commissioning::inner::InductanceRestoreOperation::PositionErrorClear,
        primary_error,
        evidence,
        timing: None,
        timing_accepted: false,
    }
}

#[test]
fn the_last_restore_step_ends_in_the_cooldown_or_in_the_failure_that_started_it() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let evidence = crate::commissioning::types::InductanceEvidence::test_fixture();

        let mut backend = fixture(GOOD);
        let mut phase = phase_with(restore_at_last_operation(None, Some(evidence)));
        let done = poll_phase(&mut phase, InnerSequence::Commission, &mut backend).await;
        assert!(done.starts_with("At("), "{done}");
        assert_eq!(
            support::phase_label(&phase),
            "ElectricalIdentification/InductanceDisable"
        );

        let mut backend = fixture(GOOD);
        backend.elapsed_us_value = u64::MAX;
        let mut phase = phase_with(restore_at_last_operation(None, Some(evidence)));
        let overflow = poll_phase(&mut phase, InnerSequence::Commission, &mut backend).await;
        assert_eq!(overflow, "InnerFailed(InvalidSchedule)");

        let mut backend = fixture(GOOD);
        let mut phase = phase_with(restore_at_last_operation(None, None));
        let missing = poll_phase(&mut phase, InnerSequence::Commission, &mut backend).await;
        assert_eq!(missing, "InnerFailed(InductanceCaptureRejected)");

        let mut backend = fixture(GOOD);
        let mut phase = phase_with(restore_at_last_operation(
            Some(crate::commissioning::run_types::CommissionError::InductanceVelocityTimeout),
            Some(evidence),
        ));
        let primary = poll_phase(&mut phase, InnerSequence::Commission, &mut backend).await;
        assert_eq!(primary, "InnerFailed(InductanceVelocityTimeout)");
    });
}

#[test]
fn validate_fails_without_the_measurements_the_model_needs() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(GOOD);
        let mut data = representative_data();
        data.inductance = None;
        let mut phase = InnerPhase::ElectricalIdentification {
            state: ElectricalIdentificationState::Validate,
            data,
        };

        let result = poll_phase(&mut phase, InnerSequence::Commission, &mut backend).await;

        assert!(result.starts_with("InnerFailed("), "{result}");
        assert_eq!(
            support::phase_label(&phase).split('/').next(),
            Some("Failed")
        );
    });
}

#[test]
fn the_setup_voltage_limit_is_the_smaller_of_the_run_voltage_and_the_ac_drive() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        for (voltage, expected) in [(100u32, 100u32), (30_000, 768)] {
            let mut backend = fixture(GOOD);
            let mut data = representative_data();
            data.voltage = voltage;
            let mut phase = InnerPhase::ElectricalIdentification {
                state: setup_operation(0),
                data,
            };
            let result = poll_phase(&mut phase, InnerSequence::Commission, &mut backend).await;
            assert_eq!(result, "ReadyNow");
            assert!(
                backend.spi_log.iter().any(|op| matches!(
                    op,
                    crate::commission_dispatch::test_support::SpiOp::Write(addr, value)
                        if *addr == foci_tmc4671::registers::PIDOUT_UQ_UD_LIMITS.addr()
                            && *value == expected
                )),
                "voltage {voltage}: {:?}",
                backend.spi_log
            );
        }
    });
}

/// The resistance states against the mock chip as it is: the runner starts, reads the chip and
/// rejects the power stage. A complete resistance sweep needs a plant model that answers with
/// currents and is covered by the runner's own tests; these runs pin how this function starts the
/// runner, hands it each poll, stores its timing evidence and maps its failure.
async fn run_resistance(
    sequence: InnerSequence,
    fail_raw_op: Option<(usize, bool)>,
    trace: bool,
) -> Run {
    let _guard = SHARED_STATE_MUTEX.lock().await;
    let mut backend = fixture(GOOD);
    crate::commissioning::inner::closed_loop_activation::tests::seed_armed_state_registers(
        &mut backend,
    );
    backend.fail_raw_op = fail_raw_op;
    let mut data = representative_data();
    data.resistance_result = None;
    let mut phase = InnerPhase::ElectricalIdentification {
        state: ElectricalIdentificationState::ResistanceStart,
        data,
    };
    let mut results = SelftestResults::default();
    let mut diagnostics = CommissionDiagnostics::default();
    let name = std::format!("resistance/{sequence:?}");
    let mut lines = std::vec::Vec::new();
    for _ in 0..MAX_POLLS {
        let result = if trace {
            traced_poll!(
                lines,
                name,
                phase,
                backend,
                step_electrical_identification(
                    &mut phase,
                    sequence,
                    &mut results,
                    &mut diagnostics,
                    &mut backend,
                )
            )
        } else {
            step_electrical_identification(
                &mut phase,
                sequence,
                &mut results,
                &mut diagnostics,
                &mut backend,
            )
            .await
        };
        match result {
            StepResult::At(deadline) => backend.elapsed_us_value = deadline,
            StepResult::ReadyNow => {}
            other => {
                let end = std::format!(
                    "{} {} diag {} en={}",
                    support::render_result(&other),
                    support::phase_label(&phase),
                    diagnostics_summary(&diagnostics, trace),
                    u8::from(backend.enable_pin),
                );
                return Run {
                    lines,
                    end,
                    raw_ops: backend.raw_op_count,
                };
            }
        }
        if matches!(
            phase,
            InnerPhase::ElectricalIdentification {
                state: ElectricalIdentificationState::InductanceSetup,
                ..
            }
        ) {
            return Run {
                lines,
                end: std::string::String::from("reached InductanceSetup"),
                raw_ops: backend.raw_op_count,
            };
        }
    }
    Run {
        lines,
        end: std::string::String::from("STUCK"),
        raw_ops: backend.raw_op_count,
    }
}

async fn record_resistance_trace() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    for sequence in SEQUENCES {
        let run = run_resistance(sequence, None, true).await;
        lines.extend(support::collapse_runs(&run.lines));
        lines.push(std::format!("end resistance/{sequence:?}: {}", run.end));
    }
    lines
}

async fn record_resistance_sweep() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    for sequence in SEQUENCES {
        let clean = run_resistance(sequence, None, false).await;
        for (mode, permanent) in [("once", false), ("from", true)] {
            for n in 1..=clean.raw_ops {
                let end = run_resistance(sequence, Some((n, permanent)), false)
                    .await
                    .end;
                lines.push(std::format!("{sequence:?} {mode} op {n} | {end}"));
            }
        }
    }
    lines
}

#[test]
fn electrical_id_resistance_trace_matches_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden(
            "electrical_id resistance",
            &record_resistance_trace().await,
            GOLDEN_RESISTANCE,
        );
    });
}

#[test]
fn electrical_id_resistance_failed_operation_table_matches_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden(
            "electrical_id resistance sweep",
            &record_resistance_sweep().await,
            GOLDEN_RESISTANCE_SWEEP,
        );
    });
}

#[ignore = "regenerates the golden records; run by hand"]
#[test]
fn regenerate_electrical_id_resistance_golden() {
    pollster::block_on(async {
        support::write_golden(
            "electrical_id_resistance.txt",
            &record_resistance_trace().await,
        );
        support::write_golden(
            "electrical_id_resistance_sweep.txt",
            &record_resistance_sweep().await,
        );
    });
}
