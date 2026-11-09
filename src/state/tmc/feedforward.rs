//! Velocity and acceleration feedforward state for one TMC4671 channel.

use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, Ordering};

/// Runtime and host-requested feedforward settings, the clamp latch and the control-tick mirrors.
pub struct FeedforwardState {
    /// Velocity feedforward in effect. The control tick copies it from
    /// `pending_velocity_feedforward`.
    pub velocity_feedforward: AtomicBool,
    /// Runtime gain in permille applied to the RPM-domain velocity feedforward
    /// offset (1000 = unity).
    pub velocity_feedforward_gain_permille: AtomicU16,
    /// Acceleration feedforward enable. While it is on and either gain is non-zero, the limit
    /// register is held at `L - floor(L / 2)` and the torque offset is capped at `floor(L / 2)`,
    /// where `L` is the committed run-current limit, so the target limit plus the offset never
    /// exceeds `L`. Run-current changes are deferred until the reservation is released.
    pub accel_feedforward: AtomicBool,
    /// Runtime gain in permille while step intervals shrink.
    pub accel_feedforward_accel_gain_permille: AtomicU16,
    /// Runtime gain in permille while step intervals grow.
    pub accel_feedforward_decel_gain_permille: AtomicU16,
    /// Host-requested velocity feedforward enable, applied on the control tick.
    pub pending_velocity_feedforward: AtomicBool,
    /// Host-requested velocity feedforward gain in permille, applied on the control tick.
    pub pending_velocity_feedforward_gain_permille: AtomicU16,
    /// Host-requested acceleration feedforward enable, applied on the control tick.
    pub pending_accel_feedforward: AtomicBool,
    /// Host-requested acceleration-phase gain in permille, applied on the control tick.
    pub pending_accel_feedforward_accel_gain_permille: AtomicU16,
    /// Host-requested deceleration-phase gain in permille, applied on the control tick.
    pub pending_accel_feedforward_decel_gain_permille: AtomicU16,
    /// One-tick feedforward reset request after direction changes.
    pub feedforward_reset: AtomicBool,
    /// Written by the control tick every pass: true when no feedforward surface is left applied on
    /// the chip.
    pub feedforward_surfaces_idle: AtomicBool,
    velocity_ff_clamp_latched: AtomicBool,
    velocity_ff_clamp_count: AtomicU32,
}

impl FeedforwardState {
    /// Create feedforward state with everything disabled and every gain at unity.
    pub const fn new() -> Self {
        Self {
            velocity_feedforward: AtomicBool::new(false),
            velocity_feedforward_gain_permille: AtomicU16::new(1_000),
            accel_feedforward: AtomicBool::new(false),
            accel_feedforward_accel_gain_permille: AtomicU16::new(1000),
            accel_feedforward_decel_gain_permille: AtomicU16::new(1000),
            pending_velocity_feedforward: AtomicBool::new(false),
            pending_velocity_feedforward_gain_permille: AtomicU16::new(1_000),
            pending_accel_feedforward: AtomicBool::new(false),
            pending_accel_feedforward_accel_gain_permille: AtomicU16::new(1000),
            pending_accel_feedforward_decel_gain_permille: AtomicU16::new(1000),
            feedforward_reset: AtomicBool::new(false),
            feedforward_surfaces_idle: AtomicBool::new(false),
            velocity_ff_clamp_latched: AtomicBool::new(false),
            velocity_ff_clamp_count: AtomicU32::new(0),
        }
    }

    /// Restore the defaults set by [`FeedforwardState::new`].
    pub fn reset(&self) {
        self.velocity_feedforward.store(false, Ordering::Relaxed);
        self.velocity_feedforward_gain_permille
            .store(1_000, Ordering::Relaxed);
        self.accel_feedforward.store(false, Ordering::Relaxed);
        self.accel_feedforward_accel_gain_permille
            .store(1000, Ordering::Relaxed);
        self.accel_feedforward_decel_gain_permille
            .store(1000, Ordering::Relaxed);
        self.pending_velocity_feedforward
            .store(false, Ordering::Relaxed);
        self.pending_velocity_feedforward_gain_permille
            .store(1_000, Ordering::Relaxed);
        self.pending_accel_feedforward
            .store(false, Ordering::Relaxed);
        self.pending_accel_feedforward_accel_gain_permille
            .store(1000, Ordering::Relaxed);
        self.pending_accel_feedforward_decel_gain_permille
            .store(1000, Ordering::Relaxed);
        self.feedforward_reset.store(false, Ordering::Relaxed);
        self.feedforward_surfaces_idle
            .store(false, Ordering::Relaxed);
        self.clear_velocity_clamp_latch();
    }

    /// Latch the velocity feedforward clamp flag and saturating-increment
    /// its engagement counter.
    pub fn record_velocity_clamp_engagement(&self) {
        self.velocity_ff_clamp_latched
            .store(true, Ordering::Relaxed);

        let mut current = self.velocity_ff_clamp_count.load(Ordering::Relaxed);
        while current < u32::MAX {
            match self.velocity_ff_clamp_count.compare_exchange_weak(
                current,
                current + 1,
                Ordering::Relaxed,
                Ordering::Relaxed,
            ) {
                Ok(_) => break,
                Err(next) => current = next,
            }
        }
    }

    /// Clear the latched velocity feedforward clamp flag and its counter.
    pub fn clear_velocity_clamp_latch(&self) {
        self.velocity_ff_clamp_latched
            .store(false, Ordering::Relaxed);
        self.velocity_ff_clamp_count.store(0, Ordering::Relaxed);
    }

    /// Return whether the velocity feedforward clamp has engaged since the
    /// last `reset()`.
    pub fn velocity_clamp_latched(&self) -> bool {
        self.velocity_ff_clamp_latched.load(Ordering::Relaxed)
    }

    /// Return the saturating count of velocity feedforward clamp engagements
    /// since the last `reset()`.
    pub fn velocity_clamp_count(&self) -> u32 {
        self.velocity_ff_clamp_count.load(Ordering::Relaxed)
    }
}

impl Default for FeedforwardState {
    fn default() -> Self {
        Self::new()
    }
}
