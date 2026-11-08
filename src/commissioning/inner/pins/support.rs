//! Rendering and golden-file helpers shared by the step-function pins.

use crate::commission_dispatch::test_support::{AddressedOp, MockBackend};
use crate::commissioning::inner::InnerPhase;
use crate::commissioning::types::StepResult;

/// The poll cap for a fixture; a run that does not finish inside it is reported as stuck.
pub(super) const MAX_POLLS: usize = 400;

/// The names of the phase and state a poll entered or left, without their field values.
pub(super) fn phase_label(phase: &InnerPhase) -> std::string::String {
    let text = std::format!("{phase:?}");
    let mut names: std::vec::Vec<std::string::String> = std::vec::Vec::new();
    let mut word = std::string::String::new();
    for c in text.chars().chain(core::iter::once(' ')) {
        if c.is_alphanumeric() || c == '_' {
            word.push(c);
            continue;
        }
        if word.chars().next().is_some_and(char::is_uppercase) && names.len() < 2 {
            names.push(core::mem::take(&mut word));
        } else {
            word.clear();
        }
    }
    names.join("/")
}

/// A `StepResult` with its deadline or phase, and only the variant name for the large ones.
pub(super) fn render_result(result: &StepResult) -> std::string::String {
    match result {
        StepResult::At(deadline) => std::format!("At({deadline})"),
        StepResult::PhaseChanged(phase) => std::format!("PhaseChanged({phase:?})"),
        StepResult::InnerFailed(error) => std::format!("InnerFailed({error:?})"),
        other => {
            let text = std::format!("{other:?}");
            std::string::String::from(text.split(['(', '{', ' ']).next().unwrap_or_default())
        }
    }
}

fn render_op(op: &AddressedOp) -> std::string::String {
    match op {
        AddressedOp::Read(addr) => std::format!("R{addr:02x}"),
        AddressedOp::Write(addr, value) => std::format!("W{addr:02x}={value:08x}"),
        AddressedOp::EnablePin(state) => std::format!("EN{}", u8::from(*state)),
        AddressedOp::Lifecycle { flag, value } => std::format!("LC{flag:?}={}", u8::from(*value)),
        AddressedOp::DrainPendingConfig => std::string::String::from("DRAIN"),
    }
}

/// The register operations and backend calls of one poll, interleaved in the order they happened.
///
/// `spi_from` and `call_from` are the lengths of `spi_log` and `call_log` before the poll. A call
/// logged with `spi_log.len() == i` happened before the register operation at index `i`.
pub(super) fn render_ops(
    backend: &MockBackend,
    spi_from: usize,
    call_from: usize,
) -> std::string::String {
    let ops = backend.addressed_ops();
    let calls = backend.call_log.borrow();
    let mut out: std::vec::Vec<std::string::String> = std::vec::Vec::new();
    let mut next_call = call_from;
    for (index, op) in ops.iter().enumerate().skip(spi_from) {
        while next_call < calls.len() && calls[next_call].0 <= index {
            out.push(std::format!("c:{}", calls[next_call].1));
            next_call += 1;
        }
        out.push(render_op(op));
    }
    while next_call < calls.len() {
        out.push(std::format!("c:{}", calls[next_call].1));
        next_call += 1;
    }
    out.join(" ")
}

/// Compare a recorded trace with its golden file, line by line.
pub(super) fn assert_golden(name: &str, actual: &[std::string::String], golden: &str) {
    let expected: std::vec::Vec<&str> = golden.lines().collect();
    let actual: std::vec::Vec<&str> = actual.iter().map(std::string::String::as_str).collect();
    assert_eq!(actual, expected, "{name}: the golden record changed");
}

/// Rewrite a golden file from a freshly recorded trace; used only by the ignored regenerators.
pub(super) fn write_golden(file: &str, lines: &[std::string::String]) {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("src/commissioning/inner/pins/golden")
        .join(file);
    let mut text = lines.join("\n");
    text.push('\n');
    std::fs::write(path, text).expect("golden file is writable");
}

/// Replace every digit run with `#`, so lines that differ only by a deadline compare equal.
fn shape(line: &str) -> std::string::String {
    let mut out = std::string::String::new();
    let mut in_digits = false;
    for c in line.chars() {
        if c.is_ascii_digit() {
            if !in_digits {
                out.push('#');
            }
            in_digits = true;
        } else {
            in_digits = false;
            out.push(c);
        }
    }
    out
}

/// A 64-bit FNV-1a digest of lines, so a merged run still changes when any one of its lines does.
fn digest(lines: &[std::string::String]) -> u64 {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for line in lines {
        for byte in line.bytes().chain(core::iter::once(b'\n')) {
            hash ^= u64::from(byte);
            hash = hash.wrapping_mul(0x0100_0000_01b3);
        }
    }
    hash
}

/// Merge each run of consecutive lines that differ only in their numbers into the run's first
/// and last line, a count and a digest of every line in the run, so a loop of identical-shape polls
/// does not fill the golden file but a change to any one poll still changes it.
pub(super) fn collapse_runs(lines: &[std::string::String]) -> std::vec::Vec<std::string::String> {
    let mut out = std::vec::Vec::new();
    let mut start = 0;
    while start < lines.len() {
        let key = shape(&lines[start]);
        let mut end = start + 1;
        while end < lines.len() && shape(&lines[end]) == key {
            end += 1;
        }
        out.push(lines[start].clone());
        if end - start > 1 {
            out.push(std::format!(
                "  ... {} identical-shape polls, digest {:016x}, last:",
                end - start,
                digest(&lines[start..end])
            ));
            out.push(lines[end - 1].clone());
        }
        start = end;
    }
    out
}
