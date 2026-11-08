//! Pins for `poll_inductance_sample`, driven through the `InductanceSample` state of
//! `step_electrical_identification`, the only caller that keeps the capture between polls.
//!
//! A golden per-poll trace covers a complete capture for each sequence that reaches it. A table
//! of single-poll scenarios then pins every way one poll can end: each early return, each
//! rejection reason with the diagnostic it records, the half-window accounting, and window
//! completion. Each scenario records what the poll issued and returned, the capture left behind,
//! and how the run finally ends once the restore that follows a failure has run.

use super::support::{self, MAX_POLLS};
use crate::commission_dispatch::test_support::{MockBackend, SHARED_STATE_MUTEX, current_limit};
use crate::commissioning::encoder_domain::EncoderDomain;
use crate::commissioning::inner::electrical_identification::step_electrical_identification;
use crate::commissioning::inner::{
    ElectricalIdentificationData, ElectricalIdentificationState, InductanceCaptureState, InnerPhase,
};
use crate::commissioning::run_types::InnerSequence;
use crate::commissioning::types::StepResult;
use crate::electrical_capture::{AcFrameAccumulator, AcSaliencyAccumulator};
use crate::selftest::{CommissionDiagnostics, SelftestResults};

const GOLDEN_TRACE: &str = include_str!("golden/inductance_sample.txt");
const GOLDEN_SCENARIOS: &str = include_str!("golden/inductance_sample_scenarios.txt");

const SAMPLE_PERIOD_US: u64 = 200;
const TARGET_PHI_DELTA: u32 = 20 * 65_536;
const CURRENT: u32 = (((-84i16) as u16 as u32) << 16) | 20;

fn capture() -> InductanceCaptureState {
    InductanceCaptureState {
        encoder_domain: EncoderDomain::new(4000).unwrap(),
        encoder_start: 0,
        start_us: 0,
        previous_elapsed_us: 0,
        previous_phi: 0,
        accumulated_phi_delta_counts: 0,
        accumulator: AcFrameAccumulator::new(),
        first_half: AcFrameAccumulator::new(),
        second_half: AcFrameAccumulator::new(),
        saliency: AcSaliencyAccumulator::new(),
        sample_count: 0,
        status_flags_or: 0,
        next_sample_us: 0,
        timing: crate::commissioning::capture_timing::CaptureTiming::new(
            200,
            crate::commissioning::capture_timing::TimingEnvelope::INDUCTANCE,
        ),
        current_envelope: 563,
    }
}

fn data() -> ElectricalIdentificationData {
    let mut data = ElectricalIdentificationData::new(512, current_limit(2816));
    data.encoder_domain = Some(EncoderDomain::new(4000).unwrap());
    data
}

fn phase(capture: InductanceCaptureState) -> InnerPhase {
    InnerPhase::ElectricalIdentification {
        state: ElectricalIdentificationState::InductanceSample { capture },
        data: data(),
    }
}

fn in_sample(phase: &InnerPhase) -> bool {
    matches!(
        phase,
        InnerPhase::ElectricalIdentification {
            state: ElectricalIdentificationState::InductanceSample { .. },
            ..
        }
    )
}

fn capture_summary(phase: &InnerPhase) -> std::string::String {
    match phase {
        InnerPhase::ElectricalIdentification {
            state: ElectricalIdentificationState::InductanceSample { capture },
            ..
        }
        | InnerPhase::ElectricalIdentification {
            state: ElectricalIdentificationState::InductanceReadStatus { capture, .. },
            ..
        } => std::format!(
            "n={} acc={} prev_us={} prev_phi={} next={}",
            capture.sample_count,
            capture.accumulated_phi_delta_counts,
            capture.previous_elapsed_us,
            capture.previous_phi,
            capture.next_sample_us,
        ),
        _ => std::string::String::from("no capture"),
    }
}

fn timing_summary(phase: &InnerPhase) -> std::string::String {
    match phase {
        InnerPhase::ElectricalIdentification { data, .. } => std::format!(
            "timing_recorded={} overflow_mask={}",
            data.inductance_timing.is_some(),
            data.timing_overflow_mask
        ),
        _ => std::string::String::new(),
    }
}

fn diagnostics_summary(diagnostics: &CommissionDiagnostics) -> std::string::String {
    let events: std::vec::Vec<std::string::String> = diagnostics
        .iter()
        .map(|e| {
            std::format!(
                "[{} {} {} {} {} {}]",
                e.phase,
                e.code,
                e.status,
                e.value0,
                e.value1,
                e.value2
            )
        })
        .collect();
    events.join("")
}

/// Poll the restore that follows a failed sample until the run ends, and render how it ended.
async fn finish(
    phase: &mut InnerPhase,
    sequence: InnerSequence,
    backend: &mut MockBackend,
    diagnostics: &mut CommissionDiagnostics,
) -> std::string::String {
    let mut results = SelftestResults::default();
    for _ in 0..MAX_POLLS {
        let result =
            step_electrical_identification(phase, sequence, &mut results, diagnostics, backend)
                .await;
        match result {
            StepResult::At(deadline) => backend.elapsed_us_value = deadline,
            StepResult::ReadyNow => {}
            other => return support::render_result(&other),
        }
    }
    std::string::String::from("STUCK")
}

fn phi_for(index: u32, count: u32) -> u32 {
    (index * TARGET_PHI_DELTA / count) & 0xffff
}

/// A full capture of 100 samples spread evenly over the phi window, one sample per period.
async fn record_full_capture(
    name: &str,
    sequence: InnerSequence,
) -> std::vec::Vec<std::string::String> {
    let _guard = SHARED_STATE_MUTEX.lock().await;
    let mut backend = MockBackend::new();
    backend.enable_pin = true;
    let phis: std::vec::Vec<u32> = (1..=100).map(|i| phi_for(i, 100)).collect();
    backend.set_openloop_phi_sequence(&phis, 0);
    backend.set_pid_torque_flux_actual_sequence(&[CURRENT; 100]);
    let mut phase = phase(capture());
    let mut results = SelftestResults::default();
    let mut diagnostics = CommissionDiagnostics::default();
    let mut lines = std::vec::Vec::new();
    for _ in 0..MAX_POLLS {
        let result = traced_poll!(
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
        );
        lines.push(std::format!("  {}", capture_summary(&phase)));
        match result {
            StepResult::At(deadline) => backend.elapsed_us_value = deadline,
            StepResult::ReadyNow if !in_sample(&phase) => break,
            StepResult::ReadyNow => {}
            other => {
                lines.push(std::format!("ended {}", support::render_result(&other)));
                break;
            }
        }
    }
    lines
}

struct Scenario {
    name: &'static str,
    capture: InductanceCaptureState,
    now_us: u64,
    elapsed_sequence: Option<&'static [u64]>,
    phi: Option<u32>,
    current: u32,
    shutdown: bool,
    fail_pair_read: bool,
}

impl Scenario {
    fn new(name: &'static str) -> Self {
        Self {
            name,
            capture: capture(),
            now_us: SAMPLE_PERIOD_US,
            elapsed_sequence: None,
            phi: Some(13_107),
            current: CURRENT,
            shutdown: false,
            fail_pair_read: false,
        }
    }
}

fn filled_accumulator() -> AcFrameAccumulator {
    let mut accumulator = AcFrameAccumulator::new();
    accumulator
        .push_weighted(0, 0, u32::MAX)
        .expect("one maximal weight fits");
    accumulator
}

fn filled_saliency() -> AcSaliencyAccumulator {
    let mut accumulator = AcSaliencyAccumulator::new();
    accumulator
        .push_weighted_sample(0, u32::MAX, 0, 0)
        .expect("one maximal weight fits");
    accumulator
}

fn scenarios() -> std::vec::Vec<Scenario> {
    let mut list = std::vec::Vec::new();

    let mut s = Scenario::new("not due yet");
    s.capture.next_sample_us = 1_000;
    s.now_us = 999;
    list.push(s);

    let mut s = Scenario::new("shutdown requested");
    s.shutdown = true;
    list.push(s);

    let mut s = Scenario::new("sample window full");
    s.capture.sample_count = 256;
    list.push(s);

    let mut s = Scenario::new("late poll skips the sample and moves the deadline");
    s.now_us = 100;
    list.push(s);

    let mut s = Scenario::new("a gap of a few slots exhausts the miss envelope");
    s.now_us = 2_000;
    list.push(s);

    let mut s = Scenario::new("scheduler gap overflows the miss counter");
    s.now_us = 100_000;
    list.push(s);

    let mut s = Scenario::new("pair read fails");
    s.fail_pair_read = true;
    list.push(s);

    let mut s = Scenario::new("observation before capture start");
    s.capture.start_us = 10_000;
    s.capture.next_sample_us = 200;
    list.push(s);

    let mut s = Scenario::new("pair read wall overflows");
    s.elapsed_sequence = Some(&[200, 200, 5_000_000_000, 300, 300]);
    list.push(s);

    let mut s = Scenario::new("sample service overruns its period");
    s.elapsed_sequence = Some(&[200, 200, 200, 200, 5_000]);
    list.push(s);

    let mut s = Scenario::new("window already complete");
    s.capture.accumulated_phi_delta_counts = TARGET_PHI_DELTA;
    list.push(s);

    let mut s = Scenario::new("zero phi delta");
    s.capture.previous_phi = 1_000;
    s.phi = Some(1_000);
    list.push(s);

    let mut s = Scenario::new("current exactly at the envelope is accepted");
    s.current = 563u32 << 16;
    list.push(s);

    let mut s = Scenario::new("current above envelope");
    s.current = 600u32 << 16;
    list.push(s);

    let mut s = Scenario::new("frame accumulator full");
    s.capture.accumulator = filled_accumulator();
    list.push(s);

    let mut s = Scenario::new("saliency accumulator full");
    s.capture.saliency = filled_saliency();
    list.push(s);

    let mut s = Scenario::new("first half accumulator full");
    s.capture.first_half = filled_accumulator();
    list.push(s);

    let mut s = Scenario::new("second half accumulator full on the spill");
    s.capture.accumulated_phi_delta_counts = TARGET_PHI_DELTA / 2 - 100;
    s.capture.second_half = filled_accumulator();
    list.push(s);

    let mut s = Scenario::new("second half accumulator full past the midpoint");
    s.capture.accumulated_phi_delta_counts = TARGET_PHI_DELTA / 2;
    s.capture.second_half = filled_accumulator();
    list.push(s);

    let mut s = Scenario::new("accepted sample in the first half");
    s.capture.accumulated_phi_delta_counts = 1_000;
    list.push(s);

    let mut s = Scenario::new("accepted sample straddling the midpoint");
    s.capture.accumulated_phi_delta_counts = TARGET_PHI_DELTA / 2 - 100;
    list.push(s);

    let mut s = Scenario::new("accepted sample past the midpoint");
    s.capture.accumulated_phi_delta_counts = TARGET_PHI_DELTA / 2 + 1_000;
    list.push(s);

    let mut s = Scenario::new("previous elapsed time ahead of the sample");
    s.capture.previous_elapsed_us = 9_000;
    s.capture.previous_phi = 0;
    list.push(s);

    let mut s = Scenario::new("window completes on this sample");
    s.capture.accumulated_phi_delta_counts = TARGET_PHI_DELTA - 1_000;
    s.capture.sample_count = 50;
    s.capture.previous_elapsed_us = 0;
    list.push(s);

    let mut s = Scenario::new("completion cannot interpolate elapsed time");
    s.capture.accumulated_phi_delta_counts = TARGET_PHI_DELTA - 1_000;
    s.capture.sample_count = 50;
    s.capture.previous_elapsed_us = 9_000;
    list.push(s);

    list
}

async fn record_scenario(scenario: Scenario, sequence: InnerSequence) -> std::string::String {
    let _guard = SHARED_STATE_MUTEX.lock().await;
    let mut backend = MockBackend::new();
    backend.enable_pin = true;
    backend.elapsed_us_value = scenario.now_us;
    backend.shutdown_requested = scenario.shutdown;
    if let Some(sequence) = scenario.elapsed_sequence {
        backend.set_elapsed_us_sequence(sequence);
    }
    if let Some(phi) = scenario.phi {
        backend.set_openloop_phi_sequence(&[phi], 0);
    }
    backend.set_pid_torque_flux_actual_sequence(&[scenario.current]);
    if scenario.fail_pair_read {
        backend.fail_raw_op = Some((1, false));
    }
    let mut phase = phase(scenario.capture);
    let mut results = SelftestResults::default();
    let mut diagnostics = CommissionDiagnostics::default();
    let mut lines = std::vec::Vec::new();
    let result = traced_poll!(
        lines,
        scenario.name,
        phase,
        backend,
        step_electrical_identification(
            &mut phase,
            sequence,
            &mut results,
            &mut diagnostics,
            &mut backend,
        )
    );
    let _ = result;
    let line = lines.remove(0);
    let after = std::format!("{} {}", capture_summary(&phase), timing_summary(&phase));
    let ended = if in_sample(&phase) {
        std::string::String::from("still sampling")
    } else if matches!(
        phase,
        InnerPhase::ElectricalIdentification {
            state: ElectricalIdentificationState::InductanceReadStatus { .. },
            ..
        }
    ) {
        std::string::String::from("window complete")
    } else {
        finish(&mut phase, sequence, &mut backend, &mut diagnostics).await
    };
    std::format!(
        "{line} | {after} | {ended} | diag {}",
        diagnostics_summary(&diagnostics)
    )
}

async fn record_scenarios() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    for scenario in scenarios() {
        lines.push(record_scenario(scenario, InnerSequence::Commission).await);
    }
    lines
}

async fn record_traces() -> std::vec::Vec<std::string::String> {
    let mut lines = record_full_capture("selftest", InnerSequence::Selftest).await;
    lines.extend(record_full_capture("commission", InnerSequence::Commission).await);
    lines
}

#[test]
fn inductance_sample_full_capture_trace_matches_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden("inductance_sample", &record_traces().await, GOLDEN_TRACE);
    });
}

#[test]
fn inductance_sample_scenario_table_matches_the_golden_record() {
    pollster::block_on(async {
        support::assert_golden(
            "inductance_sample scenarios",
            &record_scenarios().await,
            GOLDEN_SCENARIOS,
        );
    });
}

#[ignore = "regenerates the golden records; run by hand"]
#[test]
fn regenerate_inductance_sample_golden() {
    pollster::block_on(async {
        support::write_golden("inductance_sample.txt", &record_traces().await);
        support::write_golden("inductance_sample_scenarios.txt", &record_scenarios().await);
    });
}
