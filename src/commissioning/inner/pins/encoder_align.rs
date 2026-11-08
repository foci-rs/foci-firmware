//! Pins for `step_encoder_align`: golden per-poll traces, the failed-operation table, and the
//! branches those do not reach.

use super::support::{self, MAX_POLLS};
use crate::commission_dispatch::test_support::{
    AddressedOp, MockBackend, SHARED_STATE_MUTEX, current_limit,
};
use crate::commissioning::CalibrateEntryGains;
use crate::commissioning::encoder_domain::{EncoderCount, EncoderDomain};
use crate::commissioning::inner::encoder::step_encoder_align;
use crate::commissioning::inner::{EncoderAlignState, InnerPhase};
use crate::commissioning::run_types::InnerSequence;
use crate::commissioning::types::{AdcCalResult, AdcResidualEvidence, StepResult};
use crate::selftest::{CommissionDiagnostics, SelftestResults};

const GOLDEN_TRACE: &str = include_str!("golden/encoder_align.txt");
const GOLDEN_SWEEP: &str = include_str!("golden/encoder_align_sweep.txt");

fn encoder_count(raw_counts: u32) -> EncoderCount {
    EncoderDomain::new(4_000).unwrap().count(raw_counts)
}

fn gains(outer: bool) -> CalibrateEntryGains {
    CalibrateEntryGains {
        inner: crate::pid::InnerLoopGains {
            flux_p: crate::pid::p_gain(711),
            flux_i: crate::pid::i_gain(2_544),
            torque_p: crate::pid::p_gain(712),
            torque_i: crate::pid::i_gain(2_560),
        },
        outer: outer.then(|| crate::pid::test_outer_gains(627, 1, 1434, 2)),
        velocity_limit: 500_000,
        velocity_filter_hz: 11,
        torque_filter_hz: 13,
        position_filter_hz: 17,
        flux_filter_hz: 19,
    }
}

fn adc_result() -> AdcCalResult {
    AdcCalResult {
        adc_i0: 1,
        adc_i1: 2,
        encoder_count: 0,
        encoder_alignment_electrical_residual_counts: 0,
        encoder_alignment_stability_counts: 0,
        encoder_alignment_movement_counts: 0,
        encoder_alignment_min_movement_counts: 0,
        encoder_alignment_counts_per_electrical_rev: 0,
        adc_residual_chop0: AdcResidualEvidence::EMPTY,
        adc_residual_chop7: AdcResidualEvidence::EMPTY,
    }
}

/// An encoder that reads `second` for both stability samples, 4000 counts per revolution.
fn fixture(second: u32, third: u32) -> MockBackend {
    let mut backend = MockBackend::new();
    backend.current_limit_value = current_limit(2_448);
    backend.mechanical_encoder_quadrature_counts_per_rev_value = 4000;
    backend.set_abn_decoder_count_sequence(&[second, second, second, third, third, third]);
    backend
}

fn setup_phase() -> InnerPhase {
    InnerPhase::EncoderAlign {
        state: EncoderAlignState::Setup {
            count_before: encoder_count(0),
        },
    }
}

struct Run {
    lines: std::vec::Vec<std::string::String>,
    end: std::string::String,
    raw_ops: usize,
}

fn adc_summary(adc: &Option<AdcCalResult>) -> std::string::String {
    adc.as_ref().map_or_else(
        || std::string::String::from("adc=None"),
        |a| {
            std::format!(
                "adc=(count {} resid {} stab {} move {} min {} cper {})",
                a.encoder_count,
                a.encoder_alignment_electrical_residual_counts,
                a.encoder_alignment_stability_counts,
                a.encoder_alignment_movement_counts,
                a.encoder_alignment_min_movement_counts,
                a.encoder_alignment_counts_per_electrical_rev,
            )
        },
    )
}

/// Drive `step_encoder_align` from `Setup` to its end, jumping time to each returned deadline.
async fn run(
    name: &str,
    sequence: InnerSequence,
    entry_gains: Option<CalibrateEntryGains>,
    fail_raw_op: Option<(usize, bool)>,
) -> Run {
    let _guard = SHARED_STATE_MUTEX.lock().await;
    let mut backend = fixture(40, 40);
    backend.fail_raw_op = fail_raw_op;
    let mut phase = setup_phase();
    let mut adc = Some(adc_result());
    let mut results = SelftestResults::default();
    let mut diagnostics = CommissionDiagnostics::default();
    let mut lines = std::vec::Vec::new();
    for _ in 0..MAX_POLLS {
        let result = traced_poll!(
            lines,
            name,
            phase,
            backend,
            step_encoder_align(
                &mut phase,
                sequence,
                &mut adc,
                entry_gains,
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
                    "{} {} {} en={}",
                    support::render_result(&other),
                    support::phase_label(&phase),
                    adc_summary(&adc),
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
    lines.extend(
        run(
            "calibrate",
            InnerSequence::Calibrate,
            Some(gains(true)),
            None,
        )
        .await
        .lines,
    );
    lines.extend(
        run("selftest", InnerSequence::Selftest, None, None)
            .await
            .lines,
    );
    lines.extend(
        run("commission", InnerSequence::Commission, None, None)
            .await
            .lines,
    );
    lines
}

async fn record_sweep() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    for (name, sequence, entry) in [
        ("calibrate", InnerSequence::Calibrate, Some(gains(true))),
        ("commission", InnerSequence::Commission, None),
    ] {
        let clean = run(name, sequence, entry, None).await;
        assert!(clean.end.starts_with("PhaseChanged("), "{}", clean.end);
        for (mode, permanent) in [("once", false), ("from", true)] {
            for n in 1..=clean.raw_ops {
                let outcome = run(name, sequence, entry, Some((n, permanent))).await;
                lines.push(std::format!("{name} {mode} op {n:3} | {}", outcome.end));
            }
        }
    }
    lines
}

#[test]
fn encoder_align_per_poll_trace_matches_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden("encoder_align", &record_traces().await, GOLDEN_TRACE);
    });
}

#[test]
fn encoder_align_failed_operation_table_matches_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden("encoder_align sweep", &record_sweep().await, GOLDEN_SWEEP);
    });
}

#[ignore = "regenerates the golden records; run by hand"]
#[test]
fn regenerate_encoder_align_golden() {
    pollster::block_on(async {
        support::write_golden("encoder_align.txt", &record_traces().await);
        support::write_golden("encoder_align_sweep.txt", &record_sweep().await);
    });
}

async fn poll_once(
    phase: &mut InnerPhase,
    sequence: InnerSequence,
    entry_gains: Option<CalibrateEntryGains>,
    backend: &mut MockBackend,
) -> std::string::String {
    let result = step_encoder_align(
        phase,
        sequence,
        &mut Some(adc_result()),
        entry_gains,
        &mut SelftestResults::default(),
        &mut CommissionDiagnostics::default(),
        backend,
    )
    .await;
    support::render_result(&result)
}

fn stop_drive() -> InnerPhase {
    InnerPhase::EncoderAlign {
        state: EncoderAlignState::StopDrive {
            old_count: encoder_count(42),
            electrical_residual_counts: 3,
            stability_counts: 1,
            movement_counts: 4,
            min_movement_counts: 2,
            counts_per_electrical_rev: 80,
        },
    }
}

fn stability2(count1: u32) -> InnerPhase {
    InnerPhase::EncoderAlign {
        state: EncoderAlignState::StabilityCheck2 {
            count_before: encoder_count(0),
            count1: encoder_count(count1),
            deadline_us: 0,
            min_movement: 2,
        },
    }
}

#[test]
fn a_calibrate_without_entry_gains_or_outer_gains_fails_and_stays_in_the_stop_state_result() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        for (label, entry) in [("no gains", None), ("no outer gains", Some(gains(false)))] {
            let mut backend = MockBackend::new();
            let mut phase = stop_drive();
            let result = poll_once(&mut phase, InnerSequence::Calibrate, entry, &mut backend).await;
            assert_eq!(result, "InnerFailed(CurrentValidationFailed)", "{label}");
            assert_eq!(
                support::phase_label(&phase),
                "Failed/CurrentValidationFailed",
                "{label}"
            );
        }
    });
}

#[test]
fn a_poll_outside_the_encoder_align_phase_does_nothing() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut phase = InnerPhase::EncoderCheck {
            state: crate::commissioning::inner::EncoderCheckState::Setup,
        };
        let mut backend = MockBackend::new();
        let result = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;
        assert_eq!(result, "ReadyNow");
        assert!(backend.spi_log.is_empty());
    });
}

#[test]
fn setup_refuses_an_unusable_encoder_or_a_zero_current_limit_before_touching_the_drive() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;

        let mut backend = fixture(40, 40);
        backend.mechanical_encoder_quadrature_counts_per_rev_value = 0;
        let mut phase = setup_phase();
        let encoder = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;
        assert_eq!(encoder, "InnerFailed(EncoderFault)");
        assert!(backend.spi_log.is_empty());

        let mut backend = fixture(40, 40);
        backend.current_limit_value = current_limit(0);
        let mut phase = setup_phase();
        let current = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;
        assert_eq!(current, "InnerFailed(NoCurrent)");
        assert!(backend.spi_log.is_empty());
    });
}

#[test]
fn setup_with_a_failed_first_drive_write_fails_with_spi_without_enabling_the_drive() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(40, 40);
        backend.fail_raw_op = Some((1, true));
        let mut phase = setup_phase();

        let result = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;

        assert_eq!(result, "InnerFailed(Spi)");
        assert!(!backend.enable_pin);
    });
}

#[test]
fn a_schedule_that_overflows_fails_with_invalid_schedule_in_setup_and_the_first_stability_read() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;

        let mut backend = fixture(40, 40);
        backend.elapsed_us_value = u64::MAX;
        let mut phase = setup_phase();
        let setup = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;
        assert_eq!(setup, "InnerFailed(InvalidSchedule)");

        let mut backend = fixture(40, 40);
        backend.elapsed_us_value = u64::MAX;
        let mut phase = InnerPhase::EncoderAlign {
            state: EncoderAlignState::StabilityCheck1 {
                count_before: encoder_count(0),
                min_movement: 2,
            },
        };
        let stability = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;
        assert_eq!(stability, "InnerFailed(InvalidSchedule)");
    });
}

fn enable_count(backend: &MockBackend, state: bool) -> usize {
    backend
        .addressed_ops()
        .iter()
        .filter(|op| matches!(op, AddressedOp::EnablePin(s) if *s == state))
        .count()
}

#[test]
fn an_unreadable_encoder_stops_the_drive_in_both_stability_reads() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        for state in [
            EncoderAlignState::StabilityCheck1 {
                count_before: encoder_count(0),
                min_movement: 2,
            },
            EncoderAlignState::StabilityCheck2 {
                count_before: encoder_count(0),
                count1: encoder_count(40),
                deadline_us: 0,
                min_movement: 2,
            },
        ] {
            let mut backend = fixture(40, 40);
            backend.fail_on_read = Some(0x27);
            let mut phase = InnerPhase::EncoderAlign { state };

            let result = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;

            assert!(result.starts_with("InnerFailed("), "{result}");
            assert_eq!(
                enable_count(&backend, false),
                1,
                "the drive is stopped once"
            );
        }
    });
}

#[test]
fn the_second_stability_sample_fails_when_the_encoder_rebuild_or_a_delta_fails() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;

        let mut backend = fixture(40, 40);
        backend.mechanical_encoder_quadrature_counts_per_rev_value = 0;
        let mut phase = stability2(40);
        let domain = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;
        assert_eq!(domain, "InnerFailed(EncoderFault)");
        assert_eq!(enable_count(&backend, false), 1);

        let mut backend = fixture(2_000, 2_000);
        let mut phase = stability2(2_000);
        let half_turn = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;
        assert_eq!(half_turn, "InnerFailed(EncoderFault)");
        assert_eq!(enable_count(&backend, false), 1);
    });
}

#[test]
fn movement_below_the_minimum_or_an_unstable_encoder_is_rejected_and_the_drive_stopped() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;

        let mut backend = fixture(1, 1);
        let mut phase = stability2(1);
        let weak = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;
        assert_eq!(weak, "InnerFailed(EncoderFault)");
        assert_eq!(enable_count(&backend, false), 1);

        let mut backend = fixture(100, 100);
        let mut phase = stability2(40);
        let unstable = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;
        assert_eq!(unstable, "InnerFailed(EncoderFault)");
        assert_eq!(enable_count(&backend, false), 1);
    });
}

#[test]
fn a_failed_stop_drive_write_fails_the_run_and_records_nothing_in_the_adc_result() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = MockBackend::new();
        backend.fail_raw_op = Some((1, true));
        let mut phase = stop_drive();
        let mut adc = Some(adc_result());

        let result = step_encoder_align(
            &mut phase,
            InnerSequence::Commission,
            &mut adc,
            None,
            &mut SelftestResults::default(),
            &mut CommissionDiagnostics::default(),
            &mut backend,
        )
        .await;

        assert_eq!(support::render_result(&result), "InnerFailed(Spi)");
        assert_eq!(adc.unwrap().encoder_count, 0);
    });
}

#[test]
fn the_larger_of_the_two_movement_samples_decides_whether_the_alignment_moved() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(3, 3);
        let mut phase = stability2(1);

        let result = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;

        assert_eq!(result, "ReadyNow");
        assert_eq!(support::phase_label(&phase), "EncoderAlign/Commit");
        match phase {
            InnerPhase::EncoderAlign {
                state:
                    EncoderAlignState::Commit {
                        movement_counts,
                        stability_counts,
                        min_movement_counts,
                        old_count,
                        ..
                    },
            } => {
                assert_eq!(movement_counts, 3);
                assert_eq!(stability_counts, 2);
                assert_eq!(min_movement_counts, 2);
                assert_eq!(old_count.raw_counts(), 1);
            }
            other => panic!("expected Commit, got {other:?}"),
        }
    });
}

#[test]
fn settle_returns_its_deadline_without_register_io_until_the_deadline_passes() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(40, 40);
        backend.elapsed_us_value = 99;
        let mut phase = InnerPhase::EncoderAlign {
            state: EncoderAlignState::Settle {
                count_before: encoder_count(0),
                deadline_us: 100,
                min_movement: 4,
            },
        };

        let early = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;
        assert_eq!(early, "At(100)");
        assert_eq!(support::phase_label(&phase), "EncoderAlign/Settle");

        backend.elapsed_us_value = 100;
        let due = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;
        assert_eq!(due, "ReadyNow");
        assert_eq!(support::phase_label(&phase), "EncoderAlign/StabilityCheck1");
        assert!(backend.spi_log.is_empty());
    });
}

#[test]
fn a_calibrate_hands_every_entry_gain_and_filter_to_closed_loop_activation_unswapped() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = MockBackend::new();
        let mut phase = stop_drive();

        let result = poll_once(
            &mut phase,
            InnerSequence::Calibrate,
            Some(gains(true)),
            &mut backend,
        )
        .await;

        assert_eq!(result, "PhaseChanged(ClosedLoopActivation)");
        let InnerPhase::ClosedLoopActivation {
            velocity_limit,
            velocity_filter_hz,
            torque_filter_hz,
            position_filter_hz,
            flux_filter_hz,
            attempt,
            inner_result,
            ..
        } = phase
        else {
            panic!("expected ClosedLoopActivation");
        };
        assert_eq!(
            (
                velocity_limit,
                velocity_filter_hz,
                torque_filter_hz,
                position_filter_hz,
                flux_filter_hz,
                attempt,
            ),
            (500_000, 11, 13, 17, 19, 0)
        );
        assert!(inner_result.is_none());
    });
}

#[test]
fn the_second_stability_sample_waits_for_its_deadline_without_register_io() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(40, 40);
        backend.elapsed_us_value = 99;
        let mut phase = InnerPhase::EncoderAlign {
            state: EncoderAlignState::StabilityCheck2 {
                count_before: encoder_count(0),
                count1: encoder_count(40),
                deadline_us: 100,
                min_movement: 4,
            },
        };

        let early = poll_once(&mut phase, InnerSequence::Commission, None, &mut backend).await;

        assert_eq!(early, "At(100)");
        assert_eq!(support::phase_label(&phase), "EncoderAlign/StabilityCheck2");
        assert!(backend.spi_log.is_empty());
    });
}
