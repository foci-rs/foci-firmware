//! Pins for `step_current_validate`: golden per-poll traces for several measured-response
//! profiles, the failed-operation table, and the branches those do not reach.
//!
//! Only the Commission sequence reaches this function. A profile is the current the mock chip
//! reports for every validation sample, so one fixture drives the pass path, each axis failure
//! and the gain retry loop through the same code. Runs of polls that differ only in their numbers
//! are merged in the golden traces.

use super::support::{self, MAX_POLLS};
use crate::commission_dispatch::test_support::{MockBackend, SHARED_STATE_MUTEX};
use crate::commissioning::inner::current_loop::step_current_validate;
use crate::commissioning::inner::current_loop::tests::current_validate_phase;
use crate::commissioning::inner::{CurrentValidateState, InnerPhase};
use crate::commissioning::run_types::{CommissionProfile, InnerSequence};
use crate::commissioning::transient_buffer::TransientBuffer;
use crate::commissioning::types::{AdcCalResult, AdcResidualEvidence, StepResult};
use foci_tmc4671::registers::{
    ABN_DECODER_PPR, INTERIM_FOC_UQ_UD_LIMITED, PID_TORQUE_FLUX_ACTUAL, STATUS_FLAGS,
};

const GOLDEN_TRACE: &str = include_str!("golden/current_validate.txt");
const GOLDEN_SWEEP: &str = include_str!("golden/current_validate_sweep.txt");

/// What the mock chip reports for every validation sample, as a percentage of the step
/// amplitude. `short_pct` applies to the short-delay samples that measure bandwidth, `settled_pct`
/// to the settled ones, and `retry_pct` replaces both once the axis has retried.
#[derive(Clone, Copy)]
struct Profile {
    name: &'static str,
    settled_pct: i32,
    short_pct: i32,
    retry_pct: Option<i32>,
    cross_pct: i32,
    output_limited: i16,
}

const fn profile(name: &'static str, settled_pct: i32, short_pct: i32) -> Profile {
    Profile {
        name,
        settled_pct,
        short_pct,
        retry_pct: None,
        cross_pct: 2,
        output_limited: 100,
    }
}

const PASS: Profile = profile("pass", 90, 90);
const WRONG_SIGN: Profile = profile("wrong-sign", -90, -90);
const WEAK: Profile = profile("weak-response", 8, 8);
const CROSS: Profile = Profile {
    cross_pct: 80,
    ..profile("high-cross", 90, 90)
};
const SATURATED: Profile = Profile {
    output_limited: 3_000,
    ..profile("output-limited", 90, 90)
};
const SLOW_RISE: Profile = profile("slow-rise", 90, 40);
const OVERSHOOT: Profile = profile("overshoot", 90, 160);
const HIGH_EXHAUSTED: Profile = profile("high-response-exhausted", 160, 90);
const HIGH_RECOVERS: Profile = Profile {
    retry_pct: Some(90),
    ..profile("high-response-recovers", 160, 90)
};
const LOW_EXHAUSTED: Profile = profile("low-response-exhausted", 40, 90);
const LOW_RECOVERS: Profile = Profile {
    retry_pct: Some(90),
    ..profile("low-response-recovers", 40, 90)
};

const PROFILES: [Profile; 11] = [
    PASS,
    WRONG_SIGN,
    WEAK,
    CROSS,
    SATURATED,
    SLOW_RISE,
    OVERSHOOT,
    HIGH_EXHAUSTED,
    HIGH_RECOVERS,
    LOW_EXHAUSTED,
    LOW_RECOVERS,
];

fn pack(upper: i16, lower: i16) -> u32 {
    (u32::from(upper as u16) << 16) | u32::from(lower as u16)
}

struct SampleShape {
    forward: bool,
    sample_delay_ms: u16,
    amplitude: u16,
    attempt: u8,
}

fn seed(
    backend: &mut MockBackend,
    profile: Profile,
    axis: crate::commissioning::inner::current_loop::CurrentValidationAxis,
    shape: SampleShape,
) {
    use crate::commissioning::inner::current_loop::CurrentValidationAxis::{Flux, Torque};
    let sign: i32 = if shape.forward { 1 } else { -1 };
    let pct = match (shape.attempt, profile.retry_pct) {
        (1.., Some(retry)) => retry,
        _ if shape.sample_delay_ms < 100 => profile.short_pct,
        _ => profile.settled_pct,
    };
    let amplitude = i32::from(shape.amplitude);
    let same = (sign * amplitude * pct / 100) as i16;
    let cross = (sign * amplitude * profile.cross_pct / 100) as i16;
    let limited = sign as i16 * profile.output_limited;
    let (actual, foc) = match axis {
        Flux => (pack(cross, same), pack(0, limited)),
        Torque => (pack(same, cross), pack(limited, 0)),
    };
    let _ = backend
        .registers
        .insert(PID_TORQUE_FLUX_ACTUAL.addr(), actual);
    let _ = backend
        .registers
        .insert(INTERIM_FOC_UQ_UD_LIMITED.data.addr(), foc);
    let _ = backend.registers.insert(STATUS_FLAGS.addr(), 0);
}

/// The validation phase with gains and limits the retry logic can recompute from.
fn start_phase() -> InnerPhase {
    let mut phase = current_validate_phase();
    if let InnerPhase::CurrentValidate { data, .. } = &mut phase {
        data.gains = crate::commissioning::analysis::CurrentGains {
            flux_p: crate::pid::p_gain(3504),
            flux_i: crate::pid::i_gain(220),
            torque_p: crate::pid::p_gain(3504),
            torque_i: crate::pid::i_gain(220),
            effective_bandwidth_hz: 1600,
            lambda_us: 100,
        };
        data.candidate_gains = data.gains;
        data.flux_step_amplitude = 224;
        data.torque_step_amplitude = 224;
        data.pidout_limit = 2190;
        data.current_limited = 422;
        data.voltage_limited = 224;
        data.max_p = 3504;
    }
    phase
}

fn adc_result() -> AdcCalResult {
    AdcCalResult {
        adc_i0: 32_100,
        adc_i1: 32_200,
        encoder_count: 123,
        encoder_alignment_electrical_residual_counts: 3,
        encoder_alignment_stability_counts: 1,
        encoder_alignment_movement_counts: 40,
        encoder_alignment_min_movement_counts: 4,
        encoder_alignment_counts_per_electrical_rev: 80,
        adc_residual_chop0: AdcResidualEvidence::EMPTY,
        adc_residual_chop7: AdcResidualEvidence::EMPTY,
    }
}

fn fixture() -> MockBackend {
    let mut backend = MockBackend::new();
    let _ = backend.registers.insert(ABN_DECODER_PPR.addr(), 4000);
    backend
}

/// Seed the sample registers when the next poll will read a sample.
fn seed_for_next_poll(backend: &mut MockBackend, phase: &InnerPhase, profile: Profile) {
    use crate::commissioning::inner::current_loop::CurrentValidationAxis;
    use crate::commissioning::transient_buffer::CaptureDirection;
    let InnerPhase::CurrentValidate { state, data } = phase else {
        return;
    };
    let (axis, direction, sample_delay_ms) = match state {
        CurrentValidateState::AxisStepSetup {
            axis,
            direction,
            sample_delay_ms,
            ..
        }
        | CurrentValidateState::AxisSampleRead {
            axis,
            direction,
            sample_delay_ms,
            ..
        } => (*axis, *direction, *sample_delay_ms),
        _ => return,
    };
    let (amplitude, attempt) = match axis {
        CurrentValidationAxis::Flux => (data.flux_step_amplitude, data.flux_attempt),
        CurrentValidationAxis::Torque => (data.torque_step_amplitude, data.torque_attempt),
    };
    seed(
        backend,
        profile,
        axis,
        SampleShape {
            forward: matches!(direction, CaptureDirection::Forward),
            sample_delay_ms,
            amplitude,
            attempt,
        },
    );
}

fn result_summary(result: &StepResult) -> std::string::String {
    match result {
        StepResult::CommissionDone(done) => {
            let inner = &done.inner;
            std::format!(
                "CommissionDone status={:?} gains=({} {} {} {}) cand=({} {} {} {} attempt {}) \
                 axes={} retry_exhausted={} reason={} flux_n={} torque_n={} align_count={}",
                inner.status,
                inner.flux_p,
                inner.flux_i,
                inner.torque_p,
                inner.torque_i,
                inner.candidate_flux_p,
                inner.candidate_flux_i,
                inner.candidate_torque_p,
                inner.candidate_torque_i,
                inner.candidate_attempt,
                inner.current_validation_axes,
                inner.retry_budget_exhausted,
                inner.current_loop_failure_reason,
                inner.current_flux_validation_count,
                inner.current_torque_validation_count,
                inner.encoder_alignment_count,
            )
        }
        other => support::render_result(other),
    }
}

struct Run {
    lines: std::vec::Vec<std::string::String>,
    end: std::string::String,
    raw_ops: usize,
}

async fn run(profile: Profile, fail_raw_op: Option<(usize, bool)>, trace: bool) -> Run {
    let _guard = SHARED_STATE_MUTEX.lock().await;
    let mut backend = fixture();
    backend.current_limit_value = crate::commission_dispatch::test_support::current_limit(2816);
    backend.fail_raw_op = fail_raw_op;
    let mut phase = start_phase();
    let mut buf = TransientBuffer::new();
    let adc = adc_result();
    let mut lines = std::vec::Vec::new();
    for _ in 0..MAX_POLLS {
        seed_for_next_poll(&mut backend, &phase, profile);
        let result = if trace {
            traced_poll!(
                lines,
                profile.name,
                phase,
                backend,
                step_current_validate(
                    &mut phase,
                    &mut buf,
                    CommissionProfile::Balanced,
                    InnerSequence::Commission,
                    Some(&adc),
                    &mut backend,
                )
            )
        } else {
            step_current_validate(
                &mut phase,
                &mut buf,
                CommissionProfile::Balanced,
                InnerSequence::Commission,
                Some(&adc),
                &mut backend,
            )
            .await
        };
        match result {
            StepResult::At(deadline) => backend.elapsed_us_value = deadline,
            StepResult::ReadyNow => {}
            other => {
                let end = std::format!(
                    "{} {} en={}",
                    result_summary(&other),
                    support::phase_label(&phase),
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
    for profile in PROFILES {
        let run = run(profile, None, true).await;
        lines.extend(support::collapse_runs(&run.lines));
        lines.push(std::format!("end {}: {}", profile.name, run.end));
    }
    lines
}

/// How the pass run ends when the n-th raw operation fails, once and from then onward, with each
/// run of consecutive operations that end the same way merged into one line.
async fn record_sweep() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    let clean = run(PASS, None, false).await;
    for (mode, permanent) in [("once", false), ("from", true)] {
        let mut group: Option<(usize, usize, std::string::String)> = None;
        for n in 1..=clean.raw_ops {
            let end = run(PASS, Some((n, permanent)), false).await.end;
            match &mut group {
                Some((_, last, current)) if *current == end => *last = n,
                _ => {
                    if let Some((first, last, current)) = group.take() {
                        lines.push(std::format!("{mode} ops {first}-{last} | {current}"));
                    }
                    group = Some((n, n, end));
                }
            }
        }
        if let Some((first, last, current)) = group {
            lines.push(std::format!("{mode} ops {first}-{last} | {current}"));
        }
    }
    lines
}

#[test]
fn current_validate_per_poll_traces_match_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden("current_validate", &record_traces().await, GOLDEN_TRACE);
    });
}

#[test]
fn current_validate_failed_operation_table_matches_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden(
            "current_validate sweep",
            &record_sweep().await,
            GOLDEN_SWEEP,
        );
    });
}

#[ignore = "regenerates the golden records; run by hand"]
#[test]
fn regenerate_current_validate_golden() {
    pollster::block_on(async {
        support::write_golden("current_validate.txt", &record_traces().await);
        support::write_golden("current_validate_sweep.txt", &record_sweep().await);
    });
}

async fn poll_state(
    state: CurrentValidateState,
    backend: &mut MockBackend,
) -> (std::string::String, InnerPhase) {
    let mut phase = start_phase();
    if let InnerPhase::CurrentValidate { state: slot, .. } = &mut phase {
        *slot = state;
    }
    let result = step_current_validate(
        &mut phase,
        &mut TransientBuffer::new(),
        CommissionProfile::Balanced,
        InnerSequence::Commission,
        None,
        backend,
    )
    .await;
    (result_summary(&result), phase)
}

fn step_setup(sample_delay_ms: u16) -> CurrentValidateState {
    CurrentValidateState::AxisStepSetup {
        axis: crate::commissioning::inner::current_loop::CurrentValidationAxis::Flux,
        sample_index: 0,
        sample_delay_ms,
        direction: crate::commissioning::transient_buffer::CaptureDirection::Forward,
    }
}

#[test]
fn a_poll_outside_the_current_validate_phase_does_nothing() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut phase = InnerPhase::AdcCalibrate(crate::commissioning::inner::AdcCalState::Setup);
        let mut backend = fixture();
        let result = step_current_validate(
            &mut phase,
            &mut TransientBuffer::new(),
            CommissionProfile::Balanced,
            InnerSequence::Commission,
            None,
            &mut backend,
        )
        .await;
        assert_eq!(support::render_result(&result), "ReadyNow");
        assert!(backend.spi_log.is_empty());
    });
}

#[test]
fn the_wait_states_return_their_deadline_without_register_io_until_it_passes() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        use crate::commissioning::inner::current_loop::CurrentValidationAxis::Flux;
        use crate::commissioning::transient_buffer::CaptureDirection::Forward;
        for (state, label) in [
            (
                CurrentValidateState::SafeState { deadline_us: 500 },
                "CurrentValidate/SafeState",
            ),
            (
                CurrentValidateState::AxisSampleDelay {
                    axis: Flux,
                    sample_index: 0,
                    sample_delay_ms: 1,
                    direction: Forward,
                    deadline_us: 500,
                },
                "CurrentValidate/AxisSampleDelay",
            ),
        ] {
            let mut backend = fixture();
            backend.elapsed_us_value = 499;
            let (early, phase) = poll_state(state, &mut backend).await;
            assert_eq!(early, "At(500)");
            assert!(backend.spi_log.is_empty());
            assert_eq!(support::phase_label(&phase), label);
        }
    });
}

#[test]
fn a_schedule_that_overflows_fails_in_step_setup() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture();
        backend.elapsed_us_value = u64::MAX;
        let (setup, _) = poll_state(step_setup(1), &mut backend).await;
        assert_eq!(setup, "InnerFailed(InvalidSchedule)");
    });
}

#[test]
fn an_interlock_that_trips_while_the_integrators_clear_fails_after_enabling_the_drive() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture();
        backend.trip_interlock_on_write = Some(
            foci_tmc4671::registers::PID_ERROR_PID_FLUX_ERROR_SUM
                .addr
                .addr(),
        );

        let (result, _) = poll_state(step_setup(1), &mut backend).await;

        assert_eq!(result, "InnerFailed(FaultInterlock)");
        assert!(
            backend.enable_pin,
            "the pin was raised before the clear that tripped it"
        );
    });
}

#[test]
fn a_half_turn_during_the_sample_stops_the_drive_and_waits_for_the_motion_settle() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        let mut backend = fixture();
        seed(
            &mut backend,
            PASS,
            crate::commissioning::inner::current_loop::CurrentValidationAxis::Flux,
            SampleShape {
                forward: true,
                sample_delay_ms: 0,
                amplitude: 224,
                attempt: 0,
            },
        );
        backend.set_abn_decoder_count_sequence(&[0, 2_000, 2_000, 2_000]);

        let (result, phase) = poll_state(step_setup(0), &mut backend).await;

        assert!(result.starts_with("At("), "{result}");
        assert_eq!(
            support::phase_label(&phase),
            "CurrentValidate/AxisSampleSettle"
        );
    });
}

/// An `AxisClassify` poll with the given torque or flux evidence already recorded.
async fn classify(
    axis: crate::commissioning::inner::current_loop::CurrentValidationAxis,
    statuses: &[(u8, u16)],
    backend: &mut MockBackend,
) -> (std::string::String, InnerPhase) {
    classify_with_p(axis, statuses, None, backend).await
}

async fn classify_with_p(
    axis: crate::commissioning::inner::current_loop::CurrentValidationAxis,
    statuses: &[(u8, u16)],
    flux_p: Option<u16>,
    backend: &mut MockBackend,
) -> (std::string::String, InnerPhase) {
    use crate::commissioning::analysis::CURRENT_VALIDATION_MAX_SAMPLES_PER_AXIS;
    use crate::commissioning::inner::current_loop::CurrentValidationAxis::{Flux, Torque};
    use crate::commissioning::inner::current_loop::tests::axis_validation_evidence;
    let mut phase = start_phase();
    if let InnerPhase::CurrentValidate { state, data } = &mut phase {
        *state = CurrentValidateState::AxisClassify { axis };
        if let Some(raw) = flux_p {
            data.gains.flux_p = crate::pid::p_gain(raw);
            data.gains.torque_p = crate::pid::p_gain(raw);
            data.candidate_gains = data.gains;
        }
        let mut samples = [crate::commissioning::types::CurrentValidationAxisEvidence::EMPTY;
            CURRENT_VALIDATION_MAX_SAMPLES_PER_AXIS];
        for (slot, (status, delay)) in samples.iter_mut().zip(statuses) {
            *slot = axis_validation_evidence(*status);
            slot.sample_delay_ms = *delay;
        }
        match axis {
            Flux => {
                data.current_flux_validation = samples;
                data.current_flux_validation_count = statuses.len() as u8;
            }
            Torque => {
                data.current_torque_validation = samples;
                data.current_torque_validation_count = statuses.len() as u8;
            }
        }
    }
    let result = step_current_validate(
        &mut phase,
        &mut TransientBuffer::new(),
        CommissionProfile::Balanced,
        InnerSequence::Commission,
        None,
        backend,
    )
    .await;
    (result_summary(&result), phase)
}

fn axes_and_state(phase: &InnerPhase) -> std::string::String {
    match phase {
        InnerPhase::CurrentValidate { data, .. } => std::format!(
            "{} axes={} status={:?} gains=({} {}) attempt={} exhausted={} reason={}",
            support::phase_label(phase),
            data.current_loop_evidence.current_validation_axes,
            data.final_status,
            data.gains.flux_p.raw(),
            data.gains.torque_p.raw(),
            data.candidate_attempt,
            data.current_loop_evidence.retry_budget_exhausted,
            data.current_loop_evidence.failure_reason,
        ),
        other => support::phase_label(other),
    }
}

#[test]
fn a_passing_torque_axis_records_acceptance_and_a_schedule_overflow_fails_the_restore_wait() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        use crate::commissioning::analysis::CURRENT_AXIS_VALIDATION_PASS as PASS_STATUS;
        use crate::commissioning::inner::current_loop::CurrentValidationAxis::Torque;
        let samples = [(PASS_STATUS, 0), (PASS_STATUS, 1), (PASS_STATUS, 2)];

        let mut backend = fixture();
        let (result, phase) = classify(Torque, &samples, &mut backend).await;
        assert!(result.starts_with("At("), "{result}");
        let summary = axes_and_state(&phase);
        assert!(
            summary.starts_with("CurrentValidate/SafeState"),
            "{summary}"
        );
        assert!(summary.contains("axes=2 status=Accepted"), "{summary}");

        let mut backend = fixture();
        backend.elapsed_us_value = u64::MAX;
        let (overflow, _) = classify(Torque, &samples, &mut backend).await;
        assert_eq!(overflow, "InnerFailed(InvalidSchedule)");
    });
}

#[test]
fn a_failing_torque_axis_is_classified_with_its_own_samples() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        use crate::commissioning::analysis::CURRENT_AXIS_VALIDATION_WRONG_SIGN;
        use crate::commissioning::inner::current_loop::CurrentValidationAxis::Torque;
        let mut backend = fixture();

        let (result, phase) = classify(
            Torque,
            &[(CURRENT_AXIS_VALIDATION_WRONG_SIGN, 100)],
            &mut backend,
        )
        .await;

        assert!(result.starts_with("At("), "{result}");
        let summary = axes_and_state(&phase);
        assert!(
            summary.contains("Failed(CurrentValidationFailed)"),
            "{summary}"
        );
        assert!(summary.contains("gains=(256 256)"), "{summary}");
    });
}

#[test]
fn a_response_failure_retries_with_scaled_gains_only_while_the_envelope_and_gains_allow_it() {
    pollster::block_on(async {
        let _guard = SHARED_STATE_MUTEX.lock().await;
        use crate::commissioning::analysis::{
            CURRENT_AXIS_VALIDATION_HIGH_RESPONSE as HIGH,
            CURRENT_AXIS_VALIDATION_LOW_RESPONSE as LOW,
        };
        use crate::commissioning::inner::current_loop::CurrentValidationAxis::Flux;
        let limit = crate::commission_dispatch::test_support::current_limit;

        for (label, status, current_limit, flux_p, expected) in [
            (
                "low response raises the gain",
                LOW,
                2816,
                None,
                "CurrentValidate/WriteGains axes=0 status=Accepted gains=(4380 4380) attempt=1 exhausted=0 reason=0",
            ),
            (
                "high response lowers the gain",
                HIGH,
                2816,
                None,
                "CurrentValidate/WriteGains axes=0 status=Accepted gains=(1752 1752) attempt=1 exhausted=0 reason=0",
            ),
            (
                "an unreachable validation envelope fails the axis",
                LOW,
                1,
                None,
                "CurrentValidate/SafeState axes=0 status=Failed(CurrentValidationFailed) \
                 gains=(256 256) attempt=0 exhausted=0 reason=14",
            ),
            (
                "a gain the chip cannot represent fails the axis",
                LOW,
                2816,
                Some(30_000),
                "CurrentValidate/SafeState axes=0 status=Failed(CurrentValidationFailed) \
                 gains=(256 256) attempt=0 exhausted=0 reason=14",
            ),
        ] {
            let mut backend = fixture();
            backend.current_limit_value = limit(current_limit);
            let (_, phase) = classify_with_p(Flux, &[(status, 100)], flux_p, &mut backend).await;
            let summary = axes_and_state(&phase);
            assert_eq!(summary, expected, "{label}");
        }
    });
}
