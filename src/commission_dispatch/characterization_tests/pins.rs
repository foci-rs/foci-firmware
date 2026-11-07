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

/// Prints the current per-poll record, to regenerate `golden_restore.txt` deliberately:
/// `cargo test -p foci-firmware regenerate_restore_golden -- --ignored --nocapture`.
#[ignore = "regenerates the golden record; run by hand"]
#[fixture_test]
async fn regenerate_restore_golden() {
    for line in record_all().await {
        std::println!("{line}");
    }
}
