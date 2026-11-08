//! Pins for `step_encoder_check`: golden per-poll traces, the failed-operation table, and the
//! branches those do not reach.

use super::support::{self, MAX_POLLS};
use crate::commission_dispatch::test_support::{MockBackend, SHARED_STATE_MUTEX, current_limit};
use crate::commissioning::encoder_domain::{EncoderCount, EncoderDomain};
use crate::commissioning::inner::encoder::step_encoder_check;
use crate::commissioning::inner::{AdcCalState, EncoderCheckState, InnerPhase};
use crate::commissioning::run_types::InnerSequence;
use crate::commissioning::types::StepResult;
use crate::selftest::{CommissionDiagnostics, SelftestResults, SelftestStage};

const GOLDEN_TRACE: &str = include_str!("golden/encoder_check.txt");
const GOLDEN_SWEEP: &str = include_str!("golden/encoder_check_sweep.txt");

fn pole_pairs_sentinel(n_pole_pairs: u16) -> u32 {
    foci_tmc4671::registers::MotorTypeNPolePairs::new()
        .with_n_pole_pairs(n_pole_pairs)
        .into()
}

/// A backend whose encoder reads 0 at the start of the sweep and `count_end` at its end, with
/// 50 pole pairs on a 4000-count encoder, so a delta of 40 is accepted.
fn fixture(count_end: u32) -> MockBackend {
    let mut backend = MockBackend::new();
    backend.current_limit_value = current_limit(2_448);
    backend.mechanical_encoder_quadrature_counts_per_rev_value = 4000;
    backend
        .last_motor_sentinel_stored
        .set(Some(pole_pairs_sentinel(50)));
    backend.set_abn_decoder_count_sequence(&[0, 0, 0, count_end, count_end, count_end]);
    backend
}

fn selftest_stage(results: &SelftestResults, stage: SelftestStage) -> std::string::String {
    std::format!("{:?}", results.stage(stage).map(|v| (v.status, v.value)))
}

struct Run {
    lines: std::vec::Vec<std::string::String>,
    end: std::string::String,
    raw_ops: usize,
}

/// Drive `step_encoder_check` from `Setup` to its end, jumping time to each returned deadline.
async fn run(
    name: &str,
    sequence: InnerSequence,
    count_end: u32,
    fail_raw_op: Option<(usize, bool)>,
) -> Run {
    let _guard = SHARED_STATE_MUTEX.lock().await;
    let mut backend = fixture(count_end);
    backend.fail_raw_op = fail_raw_op;
    let mut phase = InnerPhase::EncoderCheck {
        state: EncoderCheckState::Setup,
    };
    let mut results = SelftestResults::default();
    let mut diagnostics = CommissionDiagnostics::default();
    let mut lines = std::vec::Vec::new();
    for _ in 0..MAX_POLLS {
        let result = traced_poll!(
            lines,
            name,
            phase,
            backend,
            step_encoder_check(
                &mut phase,
                sequence,
                &mut results,
                &mut diagnostics,
                &mut backend,
            )
        );
        match result {
            StepResult::At(deadline) => backend.elapsed_us_value = deadline,
            StepResult::ReadyNow => {}
            other => {
                let end = std::format!(
                    "{} {} enc={} dir={}",
                    support::render_result(&other),
                    support::phase_label(&phase),
                    selftest_stage(&results, SelftestStage::Encoder),
                    selftest_stage(&results, SelftestStage::EncoderDirection),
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

const SEQUENCES: [(&str, InnerSequence); 3] = [
    ("calibrate", InnerSequence::Calibrate),
    ("selftest", InnerSequence::Selftest),
    ("commission", InnerSequence::Commission),
];

async fn record_traces() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    for (name, sequence) in SEQUENCES {
        lines.extend(run(name, sequence, 40, None).await.lines);
    }
    lines
}

/// How the run ends when the n-th raw backend operation fails, once and from then onward, for the
/// sequences whose behavior differs (Calibrate and Commission take the same path here).
async fn record_sweep() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    for (name, sequence) in [
        ("selftest", InnerSequence::Selftest),
        ("commission", InnerSequence::Commission),
    ] {
        let clean = run(name, sequence, 40, None).await;
        assert!(clean.end.starts_with("PhaseChanged(EncoderAlign)"));
        for (mode, permanent) in [("once", false), ("from", true)] {
            for n in 1..=clean.raw_ops {
                let outcome = run(name, sequence, 40, Some((n, permanent))).await;
                lines.push(std::format!("{name} {mode} op {n:3} | {}", outcome.end));
            }
        }
    }
    lines
}

#[test]
fn encoder_check_per_poll_trace_matches_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden("encoder_check", &record_traces().await, GOLDEN_TRACE);
    });
}

#[test]
fn encoder_check_failed_operation_table_matches_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden("encoder_check sweep", &record_sweep().await, GOLDEN_SWEEP);
    });
}

#[ignore = "regenerates the golden records; run by hand"]
#[test]
fn regenerate_encoder_check_golden() {
    pollster::block_on(async {
        support::write_golden("encoder_check.txt", &record_traces().await);
        support::write_golden("encoder_check_sweep.txt", &record_sweep().await);
    });
}

fn encoder_count(raw_counts: u32) -> EncoderCount {
    EncoderDomain::new(4_000).unwrap().count(raw_counts)
}

/// Poll once with a fresh diagnostics buffer and return the rendered result.
async fn poll(
    phase: &mut InnerPhase,
    sequence: InnerSequence,
    backend: &mut MockBackend,
    results: &mut SelftestResults,
) -> std::string::String {
    let mut diagnostics = CommissionDiagnostics::default();
    let result = step_encoder_check(phase, sequence, results, &mut diagnostics, backend).await;
    support::render_result(&result)
}

fn settle(deadline_us: u64, attempt: u8) -> InnerPhase {
    InnerPhase::EncoderCheck {
        state: EncoderCheckState::Settle {
            deadline_us,
            attempt,
        },
    }
}

fn finalize(attempt: u8) -> InnerPhase {
    InnerPhase::EncoderCheck {
        state: EncoderCheckState::Finalize {
            count_start: encoder_count(0),
            attempt,
        },
    }
}

fn sweep(step: u16, deadline_us: u64) -> InnerPhase {
    InnerPhase::EncoderCheck {
        state: EncoderCheckState::Sweep {
            step,
            deadline_us,
            count_start: encoder_count(7),
            attempt: 2,
        },
    }
}

const ABN_DECODER_COUNT_ADDR: u8 = 0x27;

#[test]
fn a_poll_outside_the_encoder_check_phase_does_nothing() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut phase = InnerPhase::AdcCalibrate(AdcCalState::Setup);
        let mut backend = MockBackend::new();

        let result = poll(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;

        assert_eq!(result, "ReadyNow");
        assert!(backend.spi_log.is_empty());
        assert_eq!(support::phase_label(&phase), "AdcCalibrate/Setup");
    });
}

#[test]
fn settle_and_sweep_return_their_deadline_before_it_is_reached_without_register_io() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(40);
        backend.elapsed_us_value = 4_000;
        let mut phase = settle(5_000, 0);
        let result = poll(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;
        assert_eq!(result, "At(5000)");
        assert!(backend.spi_log.is_empty());
        assert_eq!(support::phase_label(&phase), "EncoderCheck/Settle");

        backend.elapsed_us_value = 8_000;
        let mut phase = sweep(3, 9_000);
        let result = poll(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;
        assert_eq!(result, "At(9000)");
        assert!(backend.spi_log.is_empty());
        assert!(matches!(
            phase,
            InnerPhase::EncoderCheck {
                state: EncoderCheckState::Sweep { step: 3, .. }
            }
        ));
    });
}

#[test]
fn a_sweep_past_its_last_step_enters_finalize_keeping_the_start_count_and_attempt() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(40);
        backend.elapsed_us_value = 1;
        let mut phase = sweep(100, 0);

        let result = poll(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;

        assert_eq!(result, "ReadyNow");
        assert!(backend.spi_log.is_empty());
        match phase {
            InnerPhase::EncoderCheck {
                state:
                    EncoderCheckState::Finalize {
                        count_start,
                        attempt,
                    },
            } => {
                assert_eq!(count_start.raw_counts(), 7);
                assert_eq!(attempt, 2);
            }
            other => panic!("expected Finalize, got {other:?}"),
        }
    });
}

#[test]
fn a_schedule_that_overflows_fails_with_invalid_schedule_in_every_state_that_computes_one() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;

        let mut backend = fixture(40);
        backend.elapsed_us_value = u64::MAX;
        let mut phase = InnerPhase::EncoderCheck {
            state: EncoderCheckState::Setup,
        };
        let setup = poll(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;
        assert_eq!(setup, "InnerFailed(InvalidSchedule)");
        assert!(
            !backend.spi_log.is_empty(),
            "the drive starts before the schedule is computed"
        );

        let mut backend = fixture(40);
        backend.elapsed_us_value = u64::MAX;
        let mut phase = settle(0, 0);
        let settled = poll(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;
        assert_eq!(settled, "InnerFailed(InvalidSchedule)");

        let mut backend = fixture(0);
        backend.elapsed_us_value = u64::MAX;
        let mut phase = finalize(0);
        let retried = poll(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;
        assert_eq!(retried, "InnerFailed(InvalidSchedule)");
    });
}

#[test]
fn the_first_failed_register_operation_of_setup_fails_the_run_with_spi() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(40);
        backend.fail_raw_op = Some((1, true));
        let mut phase = InnerPhase::EncoderCheck {
            state: EncoderCheckState::Setup,
        };

        let result = poll(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;

        assert_eq!(result, "InnerFailed(Spi)");
        assert_eq!(support::phase_label(&phase), "Failed/Spi");
    });
}

#[test]
fn an_unreadable_encoder_fails_settle_and_finalize_and_finalize_stops_the_drive() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;

        let mut backend = fixture(40);
        backend.fail_on_read = Some(ABN_DECODER_COUNT_ADDR);
        let mut phase = settle(0, 0);
        let settled = poll(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;
        assert!(
            settled.starts_with("InnerFailed("),
            "settle returned {settled}"
        );

        let mut backend = fixture(40);
        backend.fail_on_read = Some(ABN_DECODER_COUNT_ADDR);
        let mut phase = finalize(0);
        let finalized = poll(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;
        assert!(
            finalized.starts_with("InnerFailed("),
            "finalize returned {finalized}"
        );
        let writes = backend
            .addressed_ops()
            .into_iter()
            .filter(|op| {
                matches!(
                    op,
                    crate::commission_dispatch::test_support::AddressedOp::EnablePin(false)
                )
            })
            .count();
        assert_eq!(
            writes, 1,
            "a failed end read still lowers the enable pin and stops the drive"
        );
    });
}

#[test]
fn a_zero_counts_per_revolution_fails_finalize_with_an_encoder_fault_after_stopping_the_drive() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(40);
        backend.mechanical_encoder_quadrature_counts_per_rev_value = 0;
        let mut phase = finalize(0);

        let result = poll(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;

        assert_eq!(result, "InnerFailed(EncoderFault)");
        assert!(backend.spi_log.iter().any(|op| matches!(
            op,
            crate::commission_dispatch::test_support::SpiOp::EnablePin(false)
        )));
    });
}

#[test]
fn a_selftest_records_a_failed_encoder_stage_when_the_displacement_is_too_large_or_attempts_run_out()
 {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;

        let mut backend = fixture(1_000);
        backend.set_abn_decoder_count_sequence(&[1_000, 1_000, 1_000]);
        let mut results = SelftestResults::default();
        let mut phase = finalize(0);
        let above = poll(
            &mut phase,
            InnerSequence::Selftest,
            &mut backend,
            &mut results,
        )
        .await;
        assert_eq!(above, "InnerFailed(EncoderFault)");
        assert_eq!(
            selftest_stage(&results, SelftestStage::Encoder),
            "Some((1, 0))"
        );

        let mut backend = backend_with_zero_delta();
        let mut results = SelftestResults::default();
        let mut phase = finalize(100);
        let exhausted = poll(
            &mut phase,
            InnerSequence::Selftest,
            &mut backend,
            &mut results,
        )
        .await;
        assert_eq!(exhausted, "InnerFailed(EncoderFault)");
        assert_eq!(
            selftest_stage(&results, SelftestStage::Encoder),
            "Some((1, 0))"
        );

        let mut backend = backend_with_zero_delta();
        let mut results = SelftestResults::default();
        let mut phase = finalize(100);
        let commission = poll(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut results,
        )
        .await;
        assert_eq!(commission, "InnerFailed(EncoderFault)");
        assert_eq!(selftest_stage(&results, SelftestStage::Encoder), "None");
    });
}

fn backend_with_zero_delta() -> MockBackend {
    fixture(0)
}

#[test]
fn a_failed_restart_of_the_drive_on_retry_fails_the_run_with_spi() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(0);
        // Finalize issues three encoder reads and three stop writes before it restarts the drive.
        backend.fail_raw_op = Some((7, true));
        let mut phase = finalize(0);

        let result = poll(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;

        assert_eq!(result, "InnerFailed(Spi)");
        assert_eq!(backend.raw_op_count, 7);
    });
}

#[test]
fn a_sweep_deadline_that_cannot_stay_on_the_grid_fails_the_run() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(40);
        backend.elapsed_us_value = u64::MAX;
        let mut phase = sweep(0, u64::MAX - 5);

        let result = poll(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;

        assert!(
            result.starts_with("InnerFailed("),
            "sweep returned {result}"
        );
        assert_eq!(
            support::phase_label(&phase).split('/').next(),
            Some("Failed")
        );
    });
}
