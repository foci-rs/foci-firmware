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
//!
//! # What the goldens record
//!
//! The goldens record what the functions do today, not what they ought to do. Read these rows as
//! characterization, not as endorsement:
//!
//! - A row that ends `InnerFailed(..)` with `en=1` is a hand-off. The step functions return the
//!   failure and leave the enable pin as it was; the restore machine that follows
//!   (`restore_machine.rs`, `poll_inner_failed_safe_state`) runs the safe-state steps, and the first
//!   of them lowers the enable pin (`tmc_safe_state.rs`). This applies to the ADC sample states, the
//!   current-validation states and the closed-loop hold.
//! - A row that ends in a success with `en=1` (the ADC calibration handing on to the next phase, an
//!   accepted closed-loop commission) keeps the drive enabled on purpose: the next phase, or the
//!   sustained hold, runs with it enabled.
//! - `step_encoder_check` ignores a failed write in its sweep (`let _ = write_register(..)`), so a
//!   failed sweep write ends the run only at the finalize read.
//! - The current-validation torque axis samples at 0, 1 and 2 ms, which the analysis treats as
//!   telemetry, so no response size makes it fail; a wrong sign at a settled delay does.
//! - `sample_overrun` in the closed-loop hold is set and never read.
//! - The resistance states are pinned only as far as the mock chip lets the runner go (it rejects
//!   the power stage); a complete sweep is covered by the runner's own tests.
//! - Runs of polls that differ only in their numbers are merged into their first and last line, a
//!   count and a digest of every line in the run, so a change to any one poll changes the golden.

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
