//! Reversal-standstill robustness gate cause codes and the accepted-point preflight type.

use crate::commissioning::outer::velocity::integral_reproduction::AcceptancePoint;

/// No direction tripped a threshold gate and no direction was inconclusive.
pub const ROBUSTNESS_CAUSE_PASS: u8 = 0;
/// At least one direction's `reconvergence_time_us` exceeded its threshold.
pub const ROBUSTNESS_CAUSE_RECONVERGENCE_TIME_EXCEEDED: u8 = 1;
/// At least one direction's `recovery_iae_q` exceeded its threshold.
pub const ROBUSTNESS_CAUSE_IAE_EXCEEDED: u8 = 3;
/// At least one direction never reached a sustained band-entry dwell within
/// its measurement budget.
pub const ROBUSTNESS_CAUSE_RECONVERGENCE_INCONCLUSIVE: u8 = 4;
/// No candidate survived acceptance to be probed for robustness.
pub const ROBUSTNESS_CAUSE_NO_ACCEPTED_CANDIDATE: u8 = 5;
/// Envelope/velocity-limit safety fault passthrough; carries a populated `safety_fault`.
pub const ROBUSTNESS_CAUSE_SAFETY_FAULT: u8 = 6;
/// Accepted-point identity mismatch, set at terminal application.
pub const ROBUSTNESS_CAUSE_EVIDENCE_INTEGRITY: u8 = 7;
/// The rest after a conclusive cycle was never confirmed, even after one re-opened window.
pub const ROBUSTNESS_CAUSE_REST_NOT_CONFIRMED: u8 = 9;
/// Two conclusive tail cycles occurred in one reversal direction, latching a tail rejection.
pub const ROBUSTNESS_CAUSE_TAIL_REPEATED: u8 = 10;
/// The origin recovery preceding an establish retry left the axis where the next leg does not fit.
pub const ROBUSTNESS_CAUSE_ORIGIN_NOT_RECOVERED: u8 = 11;
/// A register write or read failed.
pub const ROBUSTNESS_CAUSE_IO: u8 = 12;
/// A safety-envelope precondition failed to arm.
pub const ROBUSTNESS_CAUSE_SAFETY_ARM_FAILED: u8 = 13;
/// A recovery plan or reversal schedule could not be constructed or does not fit the window.
pub const ROBUSTNESS_CAUSE_RECOVERY_PLAN_INVALID: u8 = 14;
/// The retained P/I gain pair was invalid.
pub const ROBUSTNESS_CAUSE_INVALID_GAINS: u8 = 15;
/// A checked deadline computation overflowed.
pub const ROBUSTNESS_CAUSE_DEADLINE_OVERFLOW: u8 = 16;
/// A stationarity analysis deadline was exceeded before it concluded.
pub const ROBUSTNESS_CAUSE_ANALYSIS_TIMEOUT: u8 = 17;
/// A stationarity or scored-rest-confirmation poll returned an internal error.
pub const ROBUSTNESS_CAUSE_ANALYSIS_POLL_FAILED: u8 = 18;
/// Reversal-leg scoring failed.
pub const ROBUSTNESS_CAUSE_SCORING_FAILED: u8 = 19;
/// A confirmed rest arrived with neither a pending cycle nor a held route to
/// recover from.
pub const ROBUSTNESS_CAUSE_UNEXPECTED_STATE: u8 = 20;
/// The origin-recovery worker reported an internal fault.
pub const ROBUSTNESS_CAUSE_ORIGIN_RECOVERY_FAULT: u8 = 21;
/// The outer dispatch aborted the run for a reason outside this phase's step loop.
pub const ROBUSTNESS_CAUSE_DISPATCH_ABORT: u8 = 22;
/// At least one direction's maximum scored reversal velocity peak reached the outer-safety
/// cap in leg-target units less one settle band.
pub const ROBUSTNESS_CAUSE_REVERSAL_PEAK_EXCEEDED: u8 = 23;
/// At least one direction's median late-tracking deviation exceeded its limit.
pub const ROBUSTNESS_CAUSE_LATE_TRACKING_EXCEEDED: u8 = 24;

/// Immutable robustness-reversal plan accepted before any probe motion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RobustnessPreflight {
    pub point: AcceptancePoint,
    pub run_sequence: u32,
}
