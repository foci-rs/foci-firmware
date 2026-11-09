//! Pins for `step_closed_loop_activation`: golden per-poll traces for the sequences that reach it
//! and for each way the entry stability check and the sustained hold can end, the
//! failed-operation table, and the branches those do not reach.
//!
//! Runs of polls that differ only in their numbers, such as the hold samples, are merged in the
//! golden traces.

use super::support::{self, MAX_POLLS};
use crate::commission_dispatch::test_support::{MockBackend, SHARED_STATE_MUTEX};
use crate::commissioning::inner::InnerPhase;
use crate::commissioning::inner::closed_loop_activation::step_closed_loop_activation;
use crate::commissioning::inner::closed_loop_activation::tests::{
    closed_loop_phase_at, seed_armed_state_registers,
};
use crate::commissioning::run_types::{ClosedLoopActivationState, InnerSequence};
use crate::commissioning::types::{AdcCalResult, AdcResidualEvidence, StepResult};
use crate::selftest::CommissionDiagnostics;
use foci_tmc4671::registers::{
    PID_POSITION_ACTUAL, PID_TORQUE_FLUX_ACTUAL, PID_VELOCITY_ACTUAL, STATUS_FLAGS,
};

const GOLDEN_TRACE: &str = include_str!("golden/closed_loop.txt");
const GOLDEN_SWEEP: &str = include_str!("golden/closed_loop_sweep.txt");

/// The values the mock chip reports, set before each poll from the state about to run.
#[derive(Clone, Copy)]
struct Knobs {
    name: &'static str,
    /// Velocities reported in turn while the entry waits for the meter to settle.
    velocity: &'static [i32],
    /// Extra microseconds each hold poll arrives after its slot.
    hold_late_us: u64,
    /// Position at the first and second stability reads on the first attempt.
    pos1: i32,
    pos2: i32,
    /// Position at the second stability read on a retry, when it differs.
    retry_pos2: Option<i32>,
    /// Position added per hold sample, torque and status the hold reports.
    hold_step: i32,
    hold_torque: i16,
    hold_status: u32,
}

const STABLE: Knobs = Knobs {
    name: "stable",
    velocity: &[0],
    hold_late_us: 0,
    pos1: 0,
    pos2: 0,
    retry_pos2: None,
    hold_step: 0,
    hold_torque: 20,
    hold_status: 0,
};

const KNOBS: [Knobs; 16] = [
    STABLE,
    Knobs {
        name: "velocity-never-settles-enables-at-the-cap",
        velocity: &[500],
        ..STABLE
    },
    Knobs {
        name: "velocity-at-quiet-band-edge",
        velocity: &[4],
        ..STABLE
    },
    Knobs {
        name: "velocity-just-outside-quiet-band",
        velocity: &[5],
        ..STABLE
    },
    Knobs {
        name: "velocity-alternates",
        velocity: &[0, 0, 500],
        ..STABLE
    },
    Knobs {
        name: "drift-at-bounded-limit",
        pos2: 64,
        ..STABLE
    },
    Knobs {
        name: "drift-just-past-bounded-limit",
        pos2: 65,
        ..STABLE
    },
    Knobs {
        name: "large-position-shrinking",
        pos1: 40_000,
        pos2: 33_000,
        ..STABLE
    },
    Knobs {
        name: "hold-polls-late",
        hold_late_us: 300,
        ..STABLE
    },
    Knobs {
        name: "bounded-drift",
        pos2: 10,
        ..STABLE
    },
    Knobs {
        name: "drift-recovers-on-retry",
        pos2: 400,
        retry_pos2: Some(0),
        ..STABLE
    },
    Knobs {
        name: "drift-exhausts-retries",
        pos2: 400,
        ..STABLE
    },
    Knobs {
        name: "runaway",
        pos1: 100,
        pos2: 40_000,
        ..STABLE
    },
    Knobs {
        name: "hold-position-creep-only-warns",
        hold_step: 1,
        ..STABLE
    },
    Knobs {
        name: "hold-large-torque-is-accepted",
        hold_torque: 20_000,
        ..STABLE
    },
    Knobs {
        name: "hold-status-flagged",
        hold_status: u32::MAX,
        ..STABLE
    },
];

fn adc_result() -> AdcCalResult {
    AdcCalResult {
        adc_i0: 32_100,
        adc_i1: 32_200,
        encoder_count: 123,
        encoder_alignment: crate::commissioning::types::EncoderAlignmentEvidence {
            electrical_residual_counts: 3,
            stability_counts: 1,
            movement_counts: 40,
            min_movement_counts: 4,
            counts_per_electrical_rev: 80,
            adc_residual_chop0: AdcResidualEvidence::EMPTY,
            adc_residual_chop7: AdcResidualEvidence::EMPTY,
        },
    }
}

fn fixture() -> MockBackend {
    let mut backend = MockBackend::new();
    seed_armed_state_registers(&mut backend);
    let _ = backend.registers.insert(PID_POSITION_ACTUAL.addr(), 0);
    let _ = backend.registers.insert(PID_VELOCITY_ACTUAL.addr(), 0);
    backend.seed_status_flags(0);
    let _ = backend.registers.insert(PID_TORQUE_FLUX_ACTUAL.addr(), 0);
    backend
}

fn pack(torque: i16, flux: i16) -> u32 {
    (u32::from(torque as u16) << 16) | u32::from(flux as u16)
}

/// Set the registers the next poll will read, from the state about to run.
fn seed_for_next_poll(
    backend: &mut MockBackend,
    phase: &InnerPhase,
    knobs: Knobs,
    counters: &mut (i32, i32),
) {
    let InnerPhase::ClosedLoopActivation { state, attempt, .. } = phase else {
        return;
    };
    match state {
        ClosedLoopActivationState::VelocitySettle { .. } => {
            let velocity = knobs.velocity[(counters.0 as usize) % knobs.velocity.len()];
            counters.0 += 1;
            let _ = backend
                .registers
                .insert(PID_VELOCITY_ACTUAL.addr(), velocity as u32);
        }
        ClosedLoopActivationState::StabilityCheck1 { .. } => {
            let _ = backend
                .registers
                .insert(PID_POSITION_ACTUAL.addr(), knobs.pos1 as u32);
        }
        ClosedLoopActivationState::StabilityCheck2 { .. } => {
            let pos2 = match (*attempt, knobs.retry_pos2) {
                (1.., Some(retry)) => retry,
                _ => knobs.pos2,
            };
            let _ = backend
                .registers
                .insert(PID_POSITION_ACTUAL.addr(), pos2 as u32);
        }
        ClosedLoopActivationState::SustainedHoldSample { .. } => {
            counters.1 += 1;
            let _ = backend.registers.insert(
                PID_POSITION_ACTUAL.addr(),
                (knobs.hold_step * counters.1) as u32,
            );
            let _ = backend
                .registers
                .insert(PID_TORQUE_FLUX_ACTUAL.addr(), pack(knobs.hold_torque, -3));
            let _ = backend
                .registers
                .insert(STATUS_FLAGS.addr(), knobs.hold_status);
        }
        _ => {}
    }
}

fn start_phase() -> InnerPhase {
    let mut phase = closed_loop_phase_at(ClosedLoopActivationState::WriteGains);
    if let InnerPhase::ClosedLoopActivation {
        flux_p,
        flux_i,
        torque_p,
        torque_i,
        velocity_p,
        velocity_i,
        position_p,
        position_i,
        velocity_filter_hz,
        torque_filter_hz,
        position_filter_hz,
        flux_filter_hz,
        ..
    } = &mut phase
    {
        *flux_p = crate::pid::p_gain(711);
        *flux_i = crate::pid::i_gain(2_544);
        *torque_p = crate::pid::p_gain(712);
        *torque_i = crate::pid::i_gain(2_560);
        *velocity_p = crate::pid::p_gain(627);
        *velocity_i = crate::pid::i_gain(1);
        *position_p = crate::pid::p_gain(1_434);
        *position_i = crate::pid::i_gain(2);
        *velocity_filter_hz = 11;
        *torque_filter_hz = 13;
        *position_filter_hz = 17;
        *flux_filter_hz = 19;
    }
    phase
}

fn result_summary(result: &StepResult) -> std::string::String {
    match result {
        StepResult::CommissionDone(done) => {
            let inner = &done.inner;
            std::format!(
                "CommissionDone status={:?} activation=(status {} pos {} {} drift {} runaway {}) \
                 hold=(status {} samples {} span {} drift {} torque {} {} flux {} status_or {} \
                 warn {}) reason={} outer=({} {} {} {} lim {} f {} {} {} {})",
                inner.status,
                inner.closed_loop_activation_status,
                inner.closed_loop_activation_position_1,
                inner.closed_loop_activation_position_2,
                inner.closed_loop_activation_drift_count,
                inner.closed_loop_activation_runaway,
                inner.current_hold_status,
                inner.current_hold_sample_count,
                inner.current_hold_position_span_count,
                inner.current_hold_position_drift_count,
                inner.current_hold_torque_mean_count,
                inner.current_hold_torque_peak_to_peak_count,
                inner.current_hold_flux_mean_count,
                inner.current_hold_status_flags_or,
                inner.current_hold_warning_flags,
                inner.current_loop_failure_reason,
                done.velocity_p,
                done.velocity_i,
                done.position_p,
                done.position_i,
                done.velocity_limit,
                done.velocity_filter_hz,
                done.torque_filter_hz,
                done.position_filter_hz,
                done.flux_filter_hz,
            )
        }
        StepResult::CalibrateDone(adc) => std::format!(
            "CalibrateDone adc=(i0 {} i1 {} enc {} resid {})",
            adc.adc_i0,
            adc.adc_i1,
            adc.encoder_count,
            adc.encoder_alignment.electrical_residual_counts
        ),
        other => support::render_result(other),
    }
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
    let mut backend = fixture();
    backend.fail_raw_op = fail_raw_op;
    let mut phase = start_phase();
    let mut adc = Some(adc_result());
    let mut diagnostics = CommissionDiagnostics::default();
    let name = std::format!("{}/{:?}", knobs.name, sequence);
    let mut lines = std::vec::Vec::new();
    let mut counters = (0, 0);
    for _ in 0..MAX_POLLS {
        seed_for_next_poll(&mut backend, &phase, knobs, &mut counters);
        let result = if trace {
            traced_poll!(
                lines,
                name,
                phase,
                backend,
                step_closed_loop_activation(
                    &mut phase,
                    sequence,
                    &mut adc,
                    &mut diagnostics,
                    &mut backend,
                )
            )
        } else {
            step_closed_loop_activation(
                &mut phase,
                sequence,
                &mut adc,
                &mut diagnostics,
                &mut backend,
            )
            .await
        };
        match result {
            StepResult::At(deadline) => {
                let hold = matches!(
                    phase,
                    InnerPhase::ClosedLoopActivation {
                        state: ClosedLoopActivationState::SustainedHoldSample { .. },
                        ..
                    }
                );
                backend.elapsed_us_value = deadline + if hold { knobs.hold_late_us } else { 0 };
            }
            StepResult::ReadyNow => {}
            other => {
                let mut diag = std::string::String::new();
                for e in diagnostics.iter() {
                    let _ = core::fmt::Write::write_fmt(
                        &mut diag,
                        format_args!("[{} {} {}]", e.code, e.status, e.value0),
                    );
                }
                let end = std::format!(
                    "{} {} diag {} en={}",
                    result_summary(&other),
                    support::phase_label(&phase),
                    diag,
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

async fn record_traces() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    let calibrate = run(STABLE, InnerSequence::Calibrate, None, true).await;
    lines.extend(support::collapse_runs(&calibrate.lines));
    lines.push(std::format!("end stable/Calibrate: {}", calibrate.end));
    for knobs in KNOBS {
        let run = run(knobs, InnerSequence::Commission, None, true).await;
        lines.extend(support::collapse_runs(&run.lines));
        lines.push(std::format!("end {}: {}", knobs.name, run.end));
    }
    lines
}

async fn record_sweep() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    for (name, sequence) in [
        ("calibrate", InnerSequence::Calibrate),
        ("commission", InnerSequence::Commission),
    ] {
        let clean = run(STABLE, sequence, None, false).await;
        for (mode, permanent) in [("once", false), ("from", true)] {
            let mut group: Option<(usize, usize, std::string::String)> = None;
            for n in 1..=clean.raw_ops {
                let end = run(STABLE, sequence, Some((n, permanent)), false).await.end;
                match &mut group {
                    Some((_, last, current)) if *current == end => *last = n,
                    _ => {
                        if let Some((first, last, current)) = group.take() {
                            lines
                                .push(std::format!("{name} {mode} ops {first}-{last} | {current}"));
                        }
                        group = Some((n, n, end));
                    }
                }
            }
            if let Some((first, last, current)) = group {
                lines.push(std::format!("{name} {mode} ops {first}-{last} | {current}"));
            }
        }
    }
    lines
}

#[test]
fn closed_loop_per_poll_traces_match_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden("closed_loop", &record_traces().await, GOLDEN_TRACE);
    });
}

#[test]
fn closed_loop_failed_operation_table_matches_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden("closed_loop sweep", &record_sweep().await, GOLDEN_SWEEP);
    });
}

#[ignore = "regenerates the golden records; run by hand"]
#[test]
fn regenerate_closed_loop_golden() {
    pollster::block_on(async {
        support::write_golden("closed_loop.txt", &record_traces().await);
        support::write_golden("closed_loop_sweep.txt", &record_sweep().await);
    });
}

async fn poll_state(
    state: ClosedLoopActivationState,
    sequence: InnerSequence,
    backend: &mut MockBackend,
) -> (std::string::String, InnerPhase) {
    let mut phase = closed_loop_phase_at(state);
    let result = step_closed_loop_activation(
        &mut phase,
        sequence,
        &mut None,
        &mut CommissionDiagnostics::default(),
        backend,
    )
    .await;
    (result_summary(&result), phase)
}

#[test]
fn a_poll_outside_the_closed_loop_phase_does_nothing() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut phase = InnerPhase::AdcCalibrate(crate::commissioning::inner::AdcCalState::Setup);
        let mut backend = fixture();
        let result = step_closed_loop_activation(
            &mut phase,
            InnerSequence::Commission,
            &mut None,
            &mut CommissionDiagnostics::default(),
            &mut backend,
        )
        .await;
        assert_eq!(support::render_result(&result), "ReadyNow");
        assert!(backend.spi_log.is_empty());
    });
}

#[test]
fn a_phi_selection_that_reads_back_wrong_fails_with_spi() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture();
        backend.read_override = Some((foci_tmc4671::registers::PHI_E_SELECTION.addr(), 0));

        let (result, _) = poll_state(
            ClosedLoopActivationState::VerifyPhiE,
            InnerSequence::Commission,
            &mut backend,
        )
        .await;

        assert_eq!(result, "InnerFailed(Spi)");
    });
}

#[test]
fn a_schedule_that_overflows_fails_in_every_state_that_computes_one() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        for state in [
            ClosedLoopActivationState::EnterPositionMode,
            ClosedLoopActivationState::VelocitySettle {
                next_sample_us: 0,
                deadline_us: u64::MAX,
                quiet_samples: 0,
            },
            ClosedLoopActivationState::AssertEnable,
            ClosedLoopActivationState::StabilityCheck1 {
                position_1: 0,
                deadline_us: 0,
            },
            ClosedLoopActivationState::SustainedHoldStart,
        ] {
            let mut backend = fixture();
            backend.elapsed_us_value = u64::MAX - 1;
            let label = std::format!("{state:?}");
            let (result, _) = poll_state(state, InnerSequence::Commission, &mut backend).await;
            assert_eq!(
                result,
                "InnerFailed(InvalidSchedule)",
                "{}",
                label.split(' ').next().unwrap_or_default()
            );
        }
    });
}

#[test]
fn the_wait_states_return_their_deadline_without_register_io_until_it_passes() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        for (state, label) in [
            (
                ClosedLoopActivationState::VelocitySettle {
                    next_sample_us: 500,
                    deadline_us: 100_000,
                    quiet_samples: 0,
                },
                "ClosedLoopActivation/VelocitySettle",
            ),
            (
                ClosedLoopActivationState::StabilityCheck1 {
                    position_1: 0,
                    deadline_us: 500,
                },
                "ClosedLoopActivation/StabilityCheck1",
            ),
            (
                ClosedLoopActivationState::StabilityCheck2 {
                    position_1: 0,
                    deadline_us: 500,
                },
                "ClosedLoopActivation/StabilityCheck2",
            ),
        ] {
            let mut backend = fixture();
            backend.elapsed_us_value = 499;
            let (result, phase) = poll_state(state, InnerSequence::Commission, &mut backend).await;
            assert_eq!(result, "At(500)");
            assert!(backend.spi_log.is_empty());
            assert_eq!(support::phase_label(&phase), label);
        }
    });
}

#[test]
fn the_hold_samples_wait_for_their_slot_and_a_grid_that_cannot_advance_fails() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let accumulator = || {
            crate::commissioning::analysis::HoldGateAccumulator::commissioning(
                1_000,
                crate::config::FeedbackConfig::abn_abn(),
            )
        };
        let hold = |next_sample_us, deadline_us| ClosedLoopActivationState::SustainedHoldSample {
            accumulator: accumulator(),
            started_us: 0,
            next_sample_us,
            deadline_us,
            requested_sample_period_us: 1_000,
            sample_overrun: false,
        };

        let mut backend = fixture();
        backend.elapsed_us_value = 999;
        let (early, _) = poll_state(
            hold(1_000, 250_000),
            InnerSequence::Commission,
            &mut backend,
        )
        .await;
        assert_eq!(early, "At(1000)");
        assert!(backend.spi_log.is_empty());

        let mut backend = fixture();
        backend.elapsed_us_value = u64::MAX - 1;
        let (grid, _) =
            poll_state(hold(0, u64::MAX), InnerSequence::Commission, &mut backend).await;
        assert_eq!(grid, "InnerFailed(ScheduleDeadlineOverflow)");
    });
}
