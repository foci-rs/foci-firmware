//! Pins for `step_adc_calibrate`: golden per-poll traces, the failed-operation table, and the
//! branches those do not reach.
//!
//! The sample loops poll 128 times with the same shape, so the golden traces merge each run of
//! polls that differ only in their numbers into its first and last line plus a count.

use super::support::{self, MAX_POLLS};
use crate::commission_dispatch::test_support::{AddressedOp, MockBackend, SHARED_STATE_MUTEX};
use crate::commissioning::inner::adc::step_adc_calibrate;
use crate::commissioning::inner::{AdcCalState, InnerPhase};
use crate::commissioning::run_types::InnerSequence;
use crate::commissioning::types::{AdcCalResult, StepResult};
use crate::selftest::{SelftestResults, SelftestStage};

const GOLDEN_TRACE: &str = include_str!("golden/adc_calibrate.txt");
const GOLDEN_SWEEP: &str = include_str!("golden/adc_calibrate_sweep.txt");

const SAMPLE_RAW: u32 = (32_200 << 16) | 32_100;

fn fixture(raw: u32) -> MockBackend {
    let mut backend = MockBackend::new();
    let _ = backend
        .registers
        .insert(foci_tmc4671::registers::ADC_IWY_IUX.addr(), raw);
    let _ = backend.registers.insert(
        foci_tmc4671::registers::PID_TORQUE_FLUX_ACTUAL.addr(),
        (7 << 16) | 3,
    );
    backend
}

fn setup_phase() -> InnerPhase {
    InnerPhase::AdcCalibrate(AdcCalState::Setup)
}

fn selftest_stage(results: &SelftestResults) -> std::string::String {
    std::format!(
        "{:?}",
        results
            .stage(SelftestStage::AdcCalibration)
            .map(|v| (v.status, v.value))
    )
}

fn adc_summary(adc: &Option<AdcCalResult>) -> std::string::String {
    adc.as_ref().map_or_else(
        || std::string::String::from("adc=None"),
        |a| {
            std::format!(
                "adc=(i0 {} i1 {} enc {} chop0 {:?} chop7 {:?})",
                a.adc_i0,
                a.adc_i1,
                a.encoder_count,
                a.encoder_alignment.adc_residual_chop0,
                a.encoder_alignment.adc_residual_chop7
            )
        },
    )
}

struct Run {
    lines: std::vec::Vec<std::string::String>,
    end: std::string::String,
    raw_ops: usize,
}

async fn run_from(
    name: &str,
    mut phase: InnerPhase,
    sequence: InnerSequence,
    mut backend: MockBackend,
    fail_raw_op: Option<(usize, bool)>,
    trace: bool,
) -> Run {
    backend.fail_raw_op = fail_raw_op;
    let mut adc = None;
    let mut results = SelftestResults::default();
    let mut lines = std::vec::Vec::new();
    for _ in 0..MAX_POLLS {
        let result = if trace {
            traced_poll!(
                lines,
                name,
                phase,
                backend,
                step_adc_calibrate(&mut phase, sequence, &mut adc, &mut results, &mut backend)
            )
        } else {
            step_adc_calibrate(&mut phase, sequence, &mut adc, &mut results, &mut backend).await
        };
        match result {
            StepResult::At(deadline) => backend.elapsed_us_value = deadline,
            StepResult::ReadyNow => {}
            other => {
                let end = std::format!(
                    "{} {} {} selftest={} en={}",
                    support::render_result(&other),
                    support::phase_label(&phase),
                    adc_summary(&adc),
                    selftest_stage(&results),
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

async fn run(
    name: &str,
    sequence: InnerSequence,
    fail_raw_op: Option<(usize, bool)>,
    trace: bool,
) -> Run {
    let _guard = SHARED_STATE_MUTEX.lock().await;
    run_from(
        name,
        setup_phase(),
        sequence,
        fixture(SAMPLE_RAW),
        fail_raw_op,
        trace,
    )
    .await
}

const SEQUENCES: [(&str, InnerSequence); 3] = [
    ("calibrate", InnerSequence::Calibrate),
    ("selftest", InnerSequence::Selftest),
    ("commission", InnerSequence::Commission),
];

async fn record_traces() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    for (name, sequence) in SEQUENCES {
        let run = run(name, sequence, None, true).await;
        lines.extend(support::collapse_runs(&run.lines));
        lines.push(std::format!("end {name}: {}", run.end));
    }
    lines
}

/// How the run ends when the n-th raw operation fails, once and from then onward, with each run
/// of consecutive operations that end the same way merged into one line.
async fn record_sweep() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    for (name, sequence) in SEQUENCES {
        let clean = run(name, sequence, None, false).await;
        for (mode, permanent) in [("once", false), ("from", true)] {
            let mut group: Option<(usize, usize, std::string::String)> = None;
            for n in 1..=clean.raw_ops {
                let end = run(name, sequence, Some((n, permanent)), false).await.end;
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
fn adc_calibrate_per_poll_trace_matches_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden("adc_calibrate", &record_traces().await, GOLDEN_TRACE);
    });
}

#[test]
fn adc_calibrate_failed_operation_table_matches_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden("adc_calibrate sweep", &record_sweep().await, GOLDEN_SWEEP);
    });
}

#[ignore = "regenerates the golden records; run by hand"]
#[test]
fn regenerate_adc_calibrate_golden() {
    pollster::block_on(async {
        support::write_golden("adc_calibrate.txt", &record_traces().await);
        support::write_golden("adc_calibrate_sweep.txt", &record_sweep().await);
    });
}

async fn poll_once(
    phase: &mut InnerPhase,
    sequence: InnerSequence,
    backend: &mut MockBackend,
    results: &mut SelftestResults,
) -> std::string::String {
    let result = step_adc_calibrate(phase, sequence, &mut None, results, backend).await;
    support::render_result(&result)
}

#[test]
fn a_poll_outside_the_adc_phase_does_nothing() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut phase = InnerPhase::EncoderCheck {
            state: crate::commissioning::inner::EncoderCheckState::Setup,
        };
        let mut backend = MockBackend::new();
        let result = poll_once(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;
        assert_eq!(result, "ReadyNow");
        assert!(backend.spi_log.is_empty());
    });
}

#[test]
fn setup_fails_with_spi_and_leaves_the_enable_pin_low_when_the_limits_read_back_wrong() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(SAMPLE_RAW);
        backend.read_override = Some((foci_tmc4671::registers::PIDOUT_UQ_UD_LIMITS.addr(), 0));
        let mut phase = setup_phase();

        let result = poll_once(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;

        assert_eq!(result, "InnerFailed(Spi)");
        assert!(!backend.enable_pin);
        assert!(
            !backend
                .addressed_ops()
                .iter()
                .any(|op| matches!(op, AddressedOp::EnablePin(true)))
        );
    });
}

#[test]
fn setup_that_overflows_its_schedule_fails_after_raising_the_enable_pin() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(SAMPLE_RAW);
        backend.elapsed_us_value = u64::MAX;
        let mut phase = setup_phase();

        let result = poll_once(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;

        assert_eq!(result, "InnerFailed(InvalidSchedule)");
    });
}

fn sample(count: u16, sum: i32, next_sample_us: u64) -> InnerPhase {
    InnerPhase::AdcCalibrate(AdcCalState::Sample {
        sum_i0: sum,
        sum_i1: sum,
        count,
        next_sample_us,
    })
}

#[test]
fn a_sample_poll_before_its_deadline_reads_nothing_and_a_due_one_reads_once() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(SAMPLE_RAW);
        backend.elapsed_us_value = 999;
        let mut phase = sample(0, 0, 1_000);
        let early = poll_once(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;
        assert_eq!(early, "At(1000)");
        assert!(backend.spi_log.is_empty());

        backend.elapsed_us_value = 1_000;
        let due = poll_once(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;
        assert_eq!(due, "At(2000)");
        assert_eq!(backend.raw_op_count, 1);
    });
}

#[test]
fn a_schedule_that_overflows_fails_in_settle_and_residual_settle() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        for state in [
            AdcCalState::Settle { deadline_us: 0 },
            AdcCalState::ResidualSettle {
                stage: crate::commissioning::inner::AdcResidualStage::ChopOff,
                offset_i0: 32_100,
                offset_i1: 32_200,
                chop0: None,
                deadline_us: 0,
            },
        ] {
            let mut backend = fixture(SAMPLE_RAW);
            backend.elapsed_us_value = u64::MAX;
            let mut phase = InnerPhase::AdcCalibrate(state);
            let result = poll_once(
                &mut phase,
                InnerSequence::Commission,
                &mut backend,
                &mut SelftestResults::default(),
            )
            .await;
            assert!(result.starts_with("InnerFailed("), "{result}");
        }
    });
}

fn finalize(sum: i32) -> InnerPhase {
    InnerPhase::AdcCalibrate(AdcCalState::Finalize {
        sum_i0: sum,
        sum_i1: sum,
    })
}

#[test]
fn an_offset_outside_the_window_fails_and_only_a_selftest_records_the_failed_stage() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        for (sequence, expected) in [
            (InnerSequence::Selftest, "Some((1, 0))"),
            (InnerSequence::Commission, "None"),
            (InnerSequence::Calibrate, "None"),
        ] {
            let mut backend = fixture(SAMPLE_RAW);
            let mut results = SelftestResults::default();
            let mut phase = finalize(0);

            let result = poll_once(&mut phase, sequence, &mut backend, &mut results).await;

            assert_eq!(result, "InnerFailed(AdcFault)");
            assert_eq!(selftest_stage(&results), expected);
            assert!(backend.spi_log.is_empty());
        }
    });
}

#[test]
fn an_offset_at_each_window_edge_is_accepted_and_one_past_it_is_not() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        for (offset, accepted) in [
            (29_999i32, false),
            (30_000, true),
            (32_767, true),
            (36_000 - 65_536, true),
            (36_001 - 65_536, false),
        ] {
            let mut backend = fixture(SAMPLE_RAW);
            let mut phase = finalize(offset * 128);
            let result = poll_once(
                &mut phase,
                InnerSequence::Commission,
                &mut backend,
                &mut SelftestResults::default(),
            )
            .await;
            assert_eq!(
                result != "InnerFailed(AdcFault)",
                accepted,
                "offset {offset}: {result}"
            );
        }
    });
}

#[test]
fn settle_returns_its_deadline_without_register_io_until_the_deadline_passes() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(SAMPLE_RAW);
        backend.elapsed_us_value = 249_999;
        let mut phase = InnerPhase::AdcCalibrate(AdcCalState::Settle {
            deadline_us: 250_000,
        });

        let early = poll_once(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;

        assert_eq!(early, "At(250000)");
        assert_eq!(support::phase_label(&phase), "AdcCalibrate/Settle");
        assert!(backend.spi_log.is_empty());
    });
}

fn residual_settle(stage: crate::commissioning::inner::AdcResidualStage) -> InnerPhase {
    InnerPhase::AdcCalibrate(AdcCalState::ResidualSettle {
        stage,
        offset_i0: 32_100,
        offset_i1: 32_200,
        chop0: None,
        deadline_us: 1_000,
    })
}

fn residual_sample(
    stage: crate::commissioning::inner::AdcResidualStage,
    count: u16,
    next_sample_us: u64,
) -> InnerPhase {
    InnerPhase::AdcCalibrate(AdcCalState::ResidualSample {
        stage,
        offset_i0: 32_100,
        offset_i1: 32_200,
        adc_i0_scale_offset: 0,
        adc_i1_scale_offset: 0,
        pwm_sv_chop: 0,
        pwm_bbm: 0,
        adc_iux_sum: 0,
        adc_iwy_sum: 0,
        pid_flux_sum: 0,
        pid_torque_sum: 0,
        count,
        chop0: None,
        next_sample_us,
    })
}

#[test]
fn the_residual_states_return_their_deadline_without_register_io_until_it_passes() {
    pollster::block_on(async {
        use crate::commissioning::inner::AdcResidualStage::ChopOff;
        let _guard = SHARED_STATE_MUTEX.lock().await;
        for (phase, label) in [
            (residual_settle(ChopOff), "AdcCalibrate/ResidualSettle"),
            (
                residual_sample(ChopOff, 0, 1_000),
                "AdcCalibrate/ResidualSample",
            ),
        ] {
            let mut phase = phase;
            let mut backend = fixture(SAMPLE_RAW);
            backend.elapsed_us_value = 999;
            let result = poll_once(
                &mut phase,
                InnerSequence::Commission,
                &mut backend,
                &mut SelftestResults::default(),
            )
            .await;
            assert_eq!(result, "At(1000)");
            assert!(backend.spi_log.is_empty());
            assert_eq!(support::phase_label(&phase), label);
        }
    });
}

#[test]
fn a_sample_grid_that_cannot_advance_fails_with_the_schedule_error_in_both_sample_loops() {
    pollster::block_on(async {
        use crate::commissioning::inner::AdcResidualStage::ChopOff;
        let _guard = SHARED_STATE_MUTEX.lock().await;
        for phase in [sample(0, 0, 0), residual_sample(ChopOff, 0, 0)] {
            let mut phase = phase;
            let mut backend = fixture(SAMPLE_RAW);
            backend.elapsed_us_value = u64::MAX;
            let result = poll_once(
                &mut phase,
                InnerSequence::Commission,
                &mut backend,
                &mut SelftestResults::default(),
            )
            .await;
            assert_eq!(result, "InnerFailed(ScheduleDeadlineOverflow)");
        }
    });
}

#[test]
fn a_schedule_that_overflows_after_a_good_residual_settle_read_or_the_chop_restore_fails() {
    pollster::block_on(async {
        use crate::commissioning::inner::AdcResidualStage::ChopOff;
        let _guard = SHARED_STATE_MUTEX.lock().await;

        let mut backend = fixture(SAMPLE_RAW);
        let _ = backend
            .registers
            .insert(foci_tmc4671::registers::PWM_SV_CHOP.addr(), 0);
        backend.elapsed_us_value = u64::MAX;
        let mut phase = residual_settle(ChopOff);
        let settled = poll_once(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;
        assert_eq!(settled, "InnerFailed(InvalidSchedule)");

        let mut backend = fixture(SAMPLE_RAW);
        backend.elapsed_us_value = u64::MAX;
        let mut phase = residual_sample(ChopOff, 127, 0);
        let restored = poll_once(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;
        assert_eq!(restored, "InnerFailed(InvalidSchedule)");
    });
}

#[test]
fn finalize_that_overflows_its_schedule_fails_after_programming_the_offsets() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture(SAMPLE_RAW);
        backend.elapsed_us_value = u64::MAX;
        let mut phase = finalize(32_100 * 128);

        let result = poll_once(
            &mut phase,
            InnerSequence::Commission,
            &mut backend,
            &mut SelftestResults::default(),
        )
        .await;

        assert_eq!(result, "InnerFailed(InvalidSchedule)");
        assert!(
            backend.raw_op_count > 0,
            "the offsets are written before the schedule is read"
        );
    });
}
