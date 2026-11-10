//! Characterization pins for the terminal restore machine.
//!
//! The 11 fixtures in the parent module show the poll machine and the async driver agree, but
//! both drive the same machine, so they cannot say whether the machine's own behavior changed.
//! The golden record below is captured from the machine as it behaved before any extraction and
//! pins, per poll, which cursor the poll started on, the exact operations it issued (with the
//! register each read addressed) and what it returned.

use super::*;
use crate::commission_dispatch::test_support::AddressedOp;

const GOLDEN_RESTORE_TRACE: &str = include_str!("golden_restore.txt");

fn render_op(op: &AddressedOp) -> std::string::String {
    match op {
        AddressedOp::Read(addr) => std::format!("R{addr:02x}"),
        AddressedOp::Write(addr, value) => std::format!("W{addr:02x}={value:08x}"),
        AddressedOp::EnablePin(state) => std::format!("EN{}", u8::from(*state)),
        AddressedOp::Lifecycle { flag, value } => std::format!("LC{flag:?}={}", u8::from(*value)),
        AddressedOp::DrainPendingConfig => std::string::String::from("DRAIN"),
    }
}

fn render_result(step: &RestoreStep) -> std::string::String {
    match step {
        RestoreStep::Pending => std::string::String::from("Pending"),
        RestoreStep::Done(CommissionOutcome::Terminal { reply, actions }) => std::format!(
            "Done status={:?} stop_trace={} stepper={:?}",
            terminal_shape(reply),
            actions.stop_trace,
            actions.stepper
        ),
        RestoreStep::Done(_) => std::string::String::from("Done non-terminal"),
    }
}

/// One line per poll: `fixture | cursor on entry | operations issued | result`.
async fn record_variant(variant: &TerminalVariant) -> std::vec::Vec<std::string::String> {
    let mut backend = MockBackend::new();
    prepare_backend(variant, &mut backend).await;
    let mut calibrated = variant.entry_calibrated;
    let mut motor_enabled = variant.entry_motor_enabled;
    let mut gains = (variant.stored_gains)();
    let mut engine = Some((variant.engine)());

    let mut machine = TerminalRestoreMachine::start((variant.result)(), 0, 4095);
    let mut lines = std::vec::Vec::new();
    for _ in 0..64 {
        let cursor = machine.cursor_kind();
        let before = backend.addressed_ops().len();
        let mut state = dispatch_state(&mut calibrated, &mut motor_enabled, &mut gains);
        let step = machine
            .poll_step(&mut engine, &mut backend, &mut state)
            .await;
        let ops: std::vec::Vec<std::string::String> = backend.addressed_ops()[before..]
            .iter()
            .map(render_op)
            .collect();
        lines.push(std::format!(
            "{} | {cursor} | {} | {}",
            variant.name,
            ops.join(" "),
            render_result(&step)
        ));
        if matches!(step, RestoreStep::Done(_)) {
            return lines;
        }
    }
    panic!("{}: restore machine did not terminate", variant.name);
}

async fn record_all() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    for variant in &all_terminal_variants() {
        lines.extend(record_variant(variant).await);
    }
    lines
}

#[fixture_test]
async fn restore_machine_per_poll_trace_matches_the_golden_record() {
    let recorded = record_all().await;
    let expected: std::vec::Vec<&str> = GOLDEN_RESTORE_TRACE.lines().collect();
    assert_eq!(
        recorded
            .iter()
            .map(std::string::String::as_str)
            .collect::<std::vec::Vec<_>>(),
        expected,
        "the restore machine's per-poll behavior changed"
    );
}

/// Rewrites `golden_restore.txt` from the current behavior, to regenerate it deliberately:
/// `cargo test -p foci-firmware regenerate_restore_golden -- --ignored`.
#[ignore = "regenerates the golden record; run by hand"]
#[fixture_test]
async fn regenerate_restore_golden() {
    let lines = record_all().await;
    write_golden("golden_restore.txt", &lines);
}

// ---- Branches the 11 fixtures never reach -------------------------------------------------

const GOLDEN_BRANCH_TRACE: &str = include_str!("golden_restore_branches.txt");

/// A fixture plus a hook that runs after the motor sentinel is seeded, for faults the seed
/// would otherwise overwrite (such as a zero current limit).
struct Branch {
    variant: TerminalVariant,
    after_seed: fn(&mut MockBackend),
}

fn nothing(_: &mut MockBackend) {}

fn base(
    name: &'static str,
    result: fn() -> StepResult,
    engine: fn() -> CommissioningEngine,
) -> TerminalVariant {
    TerminalVariant {
        name,
        result,
        engine,
        prepare: no_prepare,
        seed_sentinel: false,
        entry_calibrated: false,
        entry_motor_enabled: false,
        stored_gains: no_gains,
        reaches_single_op_arm: false,
    }
}

fn calibrate_done() -> StepResult {
    StepResult::CalibrateDone(sample_adc_cal_result())
}

fn commission_done_with_invalid_outer_gains() -> StepResult {
    let mut result = accepted_commission_result();
    result.position_p = 0x8000;
    StepResult::CommissionDone(result)
}

fn inner_failed_no_current() -> StepResult {
    StepResult::InnerFailed(crate::commissioning::run_types::CommissionError::NoCurrent)
}

fn inner_failed_spi() -> StepResult {
    StepResult::InnerFailed(crate::commissioning::run_types::CommissionError::Spi)
}

fn pi_read_mismatch(backend: &mut MockBackend) {
    backend.read_override = Some((
        foci_tmc4671::registers::CONFIG_ADVANCED_PI_REPRESENT
            .data
            .addr(),
        0,
    ));
}

fn corrupt_outer_gain_storage(backend: &mut MockBackend) {
    backend
        .tmc_state
        .host_config
        .corrupt_outer_gain_for_test(0x8000);
}

fn stored_torque_filter(backend: &mut MockBackend) {
    backend
        .tmc_state
        .host_config
        .torque_filter_hz
        .store(Some(4_000), core::sync::atomic::Ordering::Relaxed);
}

fn stored_torque_filter_and_failing_write(backend: &mut MockBackend) {
    stored_torque_filter(backend);
    backend.fail_writes_remaining = Some((FILTER_WRITE_ADDR, 1));
}

fn zero_current_limit(backend: &mut MockBackend) {
    backend.tmc_state.limits.store_current_limit(
        foci_tmc4671::current_limit::PidTorqueFluxLimit::ZERO,
        core::sync::atomic::Ordering::Relaxed,
    );
}

fn failed_last_safe_state_pass(backend: &mut MockBackend) {
    backend
        .tmc_state
        .arming
        .safe_state_last_pass_failed
        .store(true, core::sync::atomic::Ordering::Relaxed);
}

/// The data register the filter restore writes to. Nothing before the filter restore writes it,
/// so failing its first write fails the filter restore and nothing earlier.
const FILTER_WRITE_ADDR: u8 = 0x4d;

fn all_branches() -> std::vec::Vec<Branch> {
    std::vec![
        Branch {
            variant: TerminalVariant {
                seed_sentinel: true,
                ..base(
                    "commission_done_invalid_outer_gains",
                    commission_done_with_invalid_outer_gains,
                    commission_engine,
                )
            },
            after_seed: nothing,
        },
        Branch {
            variant: TerminalVariant {
                prepare: pi_read_mismatch,
                stored_gains: saved_gains,
                seed_sentinel: true,
                ..base(
                    "calibrate_done_gain_restore_pi_mismatch",
                    calibrate_done,
                    calibrate_engine
                )
            },
            after_seed: nothing,
        },
        Branch {
            variant: TerminalVariant {
                prepare: corrupt_outer_gain_storage,
                stored_gains: saved_gains,
                seed_sentinel: true,
                ..base(
                    "calibrate_done_gain_restore_invalid_outer_gains",
                    calibrate_done,
                    calibrate_engine,
                )
            },
            after_seed: nothing,
        },
        Branch {
            variant: TerminalVariant {
                prepare: stored_torque_filter,
                seed_sentinel: true,
                reaches_single_op_arm: true,
                ..base(
                    "calibrate_done_filter_restore_pending",
                    calibrate_done,
                    calibrate_engine
                )
            },
            after_seed: nothing,
        },
        Branch {
            variant: TerminalVariant {
                prepare: stored_torque_filter_and_failing_write,
                seed_sentinel: true,
                ..base(
                    "calibrate_done_filter_restore_failure",
                    calibrate_done,
                    calibrate_engine
                )
            },
            after_seed: nothing,
        },
        Branch {
            variant: TerminalVariant {
                seed_sentinel: true,
                ..base(
                    "calibrate_done_arm_invalid_current_limit",
                    calibrate_done,
                    calibrate_engine,
                )
            },
            after_seed: zero_current_limit,
        },
        Branch {
            variant: TerminalVariant {
                prepare: failed_last_safe_state_pass,
                seed_sentinel: true,
                ..base(
                    "calibrate_done_arm_safe_state_incomplete",
                    calibrate_done,
                    calibrate_engine,
                )
            },
            after_seed: nothing,
        },
        Branch {
            variant: TerminalVariant {
                prepare: fail_flux_gain_write,
                stored_gains: saved_gains,
                ..base(
                    "inner_failed_calibrate_gain_restore_error",
                    inner_failed_no_current,
                    calibrate_engine
                )
            },
            after_seed: nothing,
        },
        Branch {
            variant: TerminalVariant {
                prepare: fail_flux_gain_write,
                stored_gains: saved_gains,
                ..base(
                    "inner_failed_selftest_gain_restore_error",
                    inner_failed_no_current,
                    selftest_engine
                )
            },
            after_seed: nothing,
        },
    ]
}

/// Like `record_variant`, but runs a branch fixture and also returns its final outcome.
async fn record_branch(branch: &Branch) -> (std::vec::Vec<std::string::String>, CommissionOutcome) {
    let variant = &branch.variant;
    let mut backend = MockBackend::new();
    reset_channel0();
    (variant.prepare)(&mut backend);
    if variant.seed_sentinel {
        seed_motor_sentinel(&mut backend).await;
    }
    (branch.after_seed)(&mut backend);
    let mut calibrated = variant.entry_calibrated;
    let mut motor_enabled = variant.entry_motor_enabled;
    let mut gains = (variant.stored_gains)();
    let mut engine = Some((variant.engine)());

    let mut machine = TerminalRestoreMachine::start((variant.result)(), 0, 4095);
    let mut lines = std::vec::Vec::new();
    for _ in 0..64 {
        let cursor = machine.cursor_kind();
        let before = backend.addressed_ops().len();
        let mut state = dispatch_state(&mut calibrated, &mut motor_enabled, &mut gains);
        let step = machine
            .poll_step(&mut engine, &mut backend, &mut state)
            .await;
        let ops: std::vec::Vec<std::string::String> = backend.addressed_ops()[before..]
            .iter()
            .map(render_op)
            .collect();
        lines.push(std::format!(
            "{} | {cursor} | {} | {}",
            variant.name,
            ops.join(" "),
            render_result(&step)
        ));
        if let RestoreStep::Done(outcome) = step {
            assert!(engine.is_none(), "{}: engine consumed", variant.name);
            return (lines, outcome);
        }
    }
    panic!("{}: restore machine did not terminate", variant.name);
}

async fn record_all_branches() -> std::vec::Vec<std::string::String> {
    let mut lines = std::vec::Vec::new();
    for branch in &all_branches() {
        lines.extend(record_branch(branch).await.0);
    }
    lines
}

#[fixture_test]
async fn restore_machine_branch_traces_match_the_golden_record() {
    let recorded = record_all_branches().await;
    let expected: std::vec::Vec<&str> = GOLDEN_BRANCH_TRACE.lines().collect();
    assert_eq!(
        recorded
            .iter()
            .map(std::string::String::as_str)
            .collect::<std::vec::Vec<_>>(),
        expected,
        "a restore branch's per-poll behavior changed"
    );
}

/// Rewrites `golden_restore_branches.txt`, like `regenerate_restore_golden` does for the other.
#[ignore = "regenerates the golden record; run by hand"]
#[fixture_test]
async fn regenerate_restore_branch_golden() {
    let lines = record_all_branches().await;
    write_golden("golden_restore_branches.txt", &lines);
}

fn write_golden(file: &str, lines: &[std::string::String]) {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("src/commission_dispatch/characterization_tests")
        .join(file);
    let mut text = lines.join("\n");
    text.push('\n');
    std::fs::write(path, text).expect("golden file is writable");
}

fn reply_kind(reply: &ReplyPayload) -> &'static str {
    match reply {
        ReplyPayload::CommissionPhase { .. } => "CommissionPhase",
        ReplyPayload::CommissionResult { .. } => "CommissionResult",
        ReplyPayload::CalibrateResult { .. } => "CalibrateResult",
        ReplyPayload::Selftest { .. } => "Selftest",
    }
}

struct Expected {
    name: &'static str,
    reply: &'static str,
    status: u8,
    stop_trace: bool,
    stepper: StepperPostAction,
    arms_the_motor: bool,
}

#[fixture_test]
async fn each_restore_branch_reaches_its_intended_terminal_status_and_arming() {
    use crate::calibration::CalibrationError as Cal;
    use crate::commissioning::run_types::CommissionError as Com;

    let expected = [
        Expected {
            name: "commission_done_invalid_outer_gains",
            reply: "CommissionResult",
            status: Com::CurrentValidationFailed.status_code(),
            stop_trace: true,
            stepper: StepperPostAction::Stop,
            arms_the_motor: false,
        },
        Expected {
            name: "calibrate_done_gain_restore_pi_mismatch",
            reply: "CalibrateResult",
            status: Cal::ChipResetDetected.status_code(),
            stop_trace: false,
            stepper: StepperPostAction::Stop,
            arms_the_motor: false,
        },
        Expected {
            name: "calibrate_done_gain_restore_invalid_outer_gains",
            reply: "CalibrateResult",
            status: Cal::SpiError.status_code(),
            stop_trace: false,
            stepper: StepperPostAction::Stop,
            arms_the_motor: false,
        },
        Expected {
            name: "calibrate_done_filter_restore_pending",
            reply: "CalibrateResult",
            status: 0,
            stop_trace: false,
            stepper: StepperPostAction::ArmPreservePosition,
            arms_the_motor: true,
        },
        Expected {
            name: "calibrate_done_filter_restore_failure",
            reply: "CalibrateResult",
            status: Cal::SpiError.status_code(),
            stop_trace: false,
            stepper: StepperPostAction::Stop,
            arms_the_motor: false,
        },
        Expected {
            name: "calibrate_done_arm_invalid_current_limit",
            reply: "CalibrateResult",
            status: Cal::ConfigFault.status_code(),
            stop_trace: false,
            stepper: StepperPostAction::Stop,
            arms_the_motor: false,
        },
        Expected {
            name: "calibrate_done_arm_safe_state_incomplete",
            reply: "CalibrateResult",
            status: Cal::SafeStateIncomplete.status_code(),
            stop_trace: false,
            stepper: StepperPostAction::Stop,
            arms_the_motor: false,
        },
        Expected {
            name: "inner_failed_calibrate_gain_restore_error",
            reply: "CalibrateResult",
            status: Cal::NoCurrent.status_code(),
            stop_trace: true,
            stepper: StepperPostAction::None,
            arms_the_motor: false,
        },
        Expected {
            name: "inner_failed_selftest_gain_restore_error",
            reply: "Selftest",
            status: Com::NoCurrent.status_code(),
            stop_trace: true,
            stepper: StepperPostAction::None,
            arms_the_motor: false,
        },
    ];

    for branch in &all_branches() {
        let want = expected
            .iter()
            .find(|e| e.name == branch.variant.name)
            .unwrap_or_else(|| panic!("{}: no expectation", branch.variant.name));
        let (lines, outcome) = record_branch(branch).await;
        let CommissionOutcome::Terminal { reply, actions } = outcome else {
            panic!("{}: expected a terminal outcome", want.name);
        };
        assert_eq!(reply_kind(&reply), want.reply, "{}", want.name);
        assert_eq!(
            terminal_shape(&reply),
            Some(u16::from(want.status)),
            "{}",
            want.name
        );
        assert_eq!(actions.stop_trace, want.stop_trace, "{}", want.name);
        assert_eq!(actions.stepper, want.stepper, "{}", want.name);
        let armed = lines.iter().any(|line| line.contains("EN1"));
        assert_eq!(
            armed, want.arms_the_motor,
            "{}: enable pin driven high",
            want.name
        );
    }
}

async fn cancel_with(
    machine: &mut TerminalRestoreMachine,
    engine: CommissioningEngine,
) -> CommissionOutcome {
    let mut backend = MockBackend::new();
    reset_channel0();
    let (mut calibrated, mut motor_enabled, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut calibrated, &mut motor_enabled, &mut gains);
    let mut engine = Some(engine);
    machine
        .force_safe_terminal(&mut engine, &mut backend, &mut state)
        .await
}

#[fixture_test]
async fn a_cancelled_selftest_restore_reports_cancelled_in_a_selftest_reply() {
    let mut machine = TerminalRestoreMachine::start_cancelled(EngineKind::Selftest, 0, 4095);
    let outcome = cancel_with(&mut machine, selftest_engine()).await;

    let CommissionOutcome::Terminal { reply, actions } = outcome else {
        panic!("expected a terminal outcome");
    };
    assert_eq!(reply_kind(&reply), "Selftest");
    assert_eq!(
        terminal_shape(&reply),
        Some(u16::from(
            crate::commissioning::run_types::CommissionError::Cancelled.status_code()
        ))
    );
    assert!(actions.stop_trace);
    assert_eq!(actions.stepper, StepperPostAction::Stop);
}

/// A cancelled restore that was draining an inner failure replies with a calibrate result for
/// calibrate and selftest engines. A commissioning engine replies in its own vocabulary.
#[fixture_test]
async fn a_cancelled_inner_failed_restore_replies_with_calibrate_result_for_non_commission() {
    type EngineFactory = fn() -> CommissioningEngine;
    let cancelled = crate::commissioning::run_types::CommissionError::Cancelled;
    let engines: [(&str, EngineFactory); 2] = [
        ("calibrate", calibrate_engine),
        ("selftest", selftest_engine),
    ];
    for (kind, engine) in engines {
        let mut machine = TerminalRestoreMachine::start(inner_failed_spi(), 0, 4095);
        machine.set_status_error(cancelled);
        let outcome = cancel_with(&mut machine, engine()).await;

        let CommissionOutcome::Terminal { reply, actions } = outcome else {
            panic!("{kind}: expected a terminal outcome");
        };
        assert_eq!(reply_kind(&reply), "CalibrateResult", "{kind}");
        assert_eq!(
            terminal_shape(&reply),
            Some(u16::from(
                crate::commission_dispatch::calibration_status_from_commission_error(cancelled)
            )),
            "{kind}"
        );
        assert!(actions.stop_trace, "{kind}");
        assert_eq!(actions.stepper, StepperPostAction::Stop, "{kind}");
    }
}

/// A shutdown during the restore that follows a failed gain-floor capture must still tell the
/// host the real commissioning failure and hand over the gain-floor timing log.
#[fixture_test]
async fn a_cancelled_inner_failed_commission_restore_reports_the_inner_failure() {
    let inner = crate::commissioning::run_types::CommissionError::GainFloorInsufficientCoverage;
    let cancelled = crate::commissioning::run_types::CommissionError::Cancelled;
    let mut engine = commission_engine();
    let timing = crate::commissioning::types::GainFloorCaptureTiming {
        capture_index: 2,
        result: 3,
        dropped_slots: 4,
        valid_samples: 5,
        first_dropped_slot: 6,
        max_lateness_us: 7,
        max_service_us: 8,
        max_spi_wall_us: 9,
        interference: crate::capture_interference::InterferenceSnapshot::default(),
    };
    engine
        .gain_floor_timing_mut()
        .push(timing)
        .expect("log has room");
    engine
        .diagnostics_mut()
        .push(crate::selftest::CommissionDiagnostic {
            phase: crate::commissioning::run_types::CommissionPhase::ElectricalIdentification
                .to_u8(),
            code: 28,
            status: 1,
            value0: 820,
            value1: 500,
            value2: 0,
        });
    let mut machine = TerminalRestoreMachine::start(StepResult::InnerFailed(inner), 0, 4095);
    machine.set_status_error(cancelled);
    let outcome = cancel_with(&mut machine, engine).await;

    let CommissionOutcome::Terminal { reply, actions } = outcome else {
        panic!("expected a terminal outcome");
    };
    let ReplyPayload::CommissionPhase {
        phase,
        status,
        diagnostics,
        gain_floor_timing,
        ..
    } = reply
    else {
        panic!("expected CommissionPhase, got {}", reply_kind(&reply));
    };
    assert_eq!(phase, 0);
    assert_eq!(status, inner.status_code());
    assert_eq!(status, 113);
    assert_eq!(gain_floor_timing.as_slice(), [timing]);
    let items: heapless::Vec<_, 4> = diagnostics.iter().collect();
    assert_eq!(items.len(), 1);
    assert_eq!(items[0].code, 28);
    assert!(actions.stop_trace);
    assert_eq!(actions.stepper, StepperPostAction::Stop);
}
