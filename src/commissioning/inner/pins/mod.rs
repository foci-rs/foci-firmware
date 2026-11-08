//! Characterization pins for the commissioning step functions.
//!
//! The step functions drive the TMC4671 and the motor through datasheet-verified register
//! sequences, one poll at a time. These pins are captured from the functions as they behave today
//! and fail if a refactor changes what a poll does: the operations it issues and their order, the
//! `StepResult` it returns (including deadlines), the phase and state it leaves behind, or how a
//! failed operation ends the run.
//!
//! Each function has a golden per-poll trace for every sequence that can reach it, a table of how
//! the run ends when the n-th backend operation fails (once, and from that operation onward), and
//! targeted pins for the branches those do not reach.

/// Poll once and push one trace line: `fixture | phase on entry | operations | result | phase after`.
///
/// A macro, not a function, so the polled call can borrow the phase and backend mutably without a
/// closure having to lend its captured state to the future it returns.
macro_rules! traced_poll {
    ($lines:expr, $fixture:expr, $phase:expr, $backend:expr, $call:expr) => {{
        let before = $crate::commissioning::inner::pins::support::phase_label(&$phase);
        let spi_from = $backend.spi_log.len();
        let call_from = $backend.call_log.borrow().len();
        let result = $call.await;
        let ops =
            $crate::commissioning::inner::pins::support::render_ops(&$backend, spi_from, call_from);
        $lines.push(std::format!(
            "{} | {} | {} | {} | {}",
            $fixture,
            before,
            ops,
            $crate::commissioning::inner::pins::support::render_result(&result),
            $crate::commissioning::inner::pins::support::phase_label(&$phase),
        ));
        result
    }};
}

mod adc_calibrate;
mod closed_loop;
mod current_validate;
mod electrical_id;
mod encoder_align;
mod encoder_check;
mod inductance_sample;
mod support;
