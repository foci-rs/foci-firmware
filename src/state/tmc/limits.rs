//! Current-limit state for one TMC4671 channel.

use core::sync::atomic::{AtomicBool, AtomicU16, Ordering};

use foci_tmc4671::current_limit::PidTorqueFluxLimit;

/// Sentinel above the `0..=0x7fff` limit domain meaning no run limit is pending.
const NO_PENDING_RUN_LIMIT: u16 = u16::MAX;

fn decode_pending_run_limit(raw: u16) -> Option<PidTorqueFluxLimit> {
    if raw == NO_PENDING_RUN_LIMIT {
        return None;
    }
    Some(
        PidTorqueFluxLimit::new(u32::from(raw))
            .expect("pending run limit storage accepts only validated values"),
    )
}

/// Operational current limit, offset-headroom reservation and deferred run limit.
pub struct LimitsState {
    current_limit_value: AtomicU16,
    offset_headroom_reserved: AtomicBool,
    pending_run_limit: AtomicU16,
}

impl LimitsState {
    /// Create limits state with a zero limit, no reservation and no pending run limit.
    pub const fn new() -> Self {
        Self {
            current_limit_value: AtomicU16::new(PidTorqueFluxLimit::ZERO.raw()),
            offset_headroom_reserved: AtomicBool::new(false),
            pending_run_limit: AtomicU16::new(NO_PENDING_RUN_LIMIT),
        }
    }

    /// Restore the defaults set by [`LimitsState::new`].
    pub fn reset(&self) {
        self.store_current_limit(PidTorqueFluxLimit::ZERO, Ordering::Relaxed);
        self.offset_headroom_reserved
            .store(false, Ordering::Relaxed);
        self.pending_run_limit
            .store(NO_PENDING_RUN_LIMIT, Ordering::Relaxed);
    }

    /// Load the validated torque/flux current limit.
    pub fn load_current_limit(&self, ordering: Ordering) -> PidTorqueFluxLimit {
        let raw = u32::from(self.current_limit_value.load(ordering));
        PidTorqueFluxLimit::new(raw)
            .expect("private current-limit storage accepts only validated values")
    }

    /// Publish a validated torque/flux current limit.
    pub fn store_current_limit(&self, limit: PidTorqueFluxLimit, ordering: Ordering) {
        self.current_limit_value.store(limit.raw(), ordering);
    }

    /// Return whether the offset-headroom reservation is applied to the operational limit.
    pub fn offset_headroom_reserved(&self, ordering: Ordering) -> bool {
        self.offset_headroom_reserved.load(ordering)
    }

    /// Set or clear the offset-headroom reservation.
    pub fn set_offset_headroom_reserved(&self, reserved: bool, ordering: Ordering) {
        self.offset_headroom_reserved.store(reserved, ordering);
    }

    /// Record a run limit to be applied at the next opportunity, replacing any earlier one.
    pub fn store_pending_run_limit(&self, limit: PidTorqueFluxLimit) {
        self.pending_run_limit.store(limit.raw(), Ordering::Release);
    }

    /// Return whether a run limit is pending.
    pub fn has_pending_run_limit(&self) -> bool {
        self.peek_pending_run_limit().is_some()
    }

    /// Return the pending run limit without taking it.
    pub fn peek_pending_run_limit(&self) -> Option<PidTorqueFluxLimit> {
        decode_pending_run_limit(self.pending_run_limit.load(Ordering::Acquire))
    }

    /// Clear the pending run limit if it is still `limit`, leaving a newer request in place.
    pub fn retire_pending_run_limit(&self, limit: PidTorqueFluxLimit) {
        let _ = self.pending_run_limit.compare_exchange(
            limit.raw(),
            NO_PENDING_RUN_LIMIT,
            Ordering::AcqRel,
            Ordering::Acquire,
        );
    }
}

impl Default for LimitsState {
    fn default() -> Self {
        Self::new()
    }
}
