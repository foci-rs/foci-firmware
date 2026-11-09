//! Homing clamp and stall-detector state for one TMC4671 channel.

use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

/// Homing-move current clamp, stall-detector configuration and latched stall results.
pub struct HomingState {
    /// Homing-move current clamp in mA RMS; 0 disables the clamp and detector.
    pub homing_current_ma: AtomicU32,
    /// Unconditional stall-detector ceiling in TMC position units (65536 per revolution); always
    /// active.
    pub stall_ceiling_units: AtomicU32,
    /// Baseline-relative stall-detector margin in TMC position units; active once the EMA baseline
    /// has warmed up.
    pub stall_margin_units: AtomicU32,
    /// Consecutive control ticks over threshold before either check's latch
    /// sets.
    pub stall_persistence: AtomicU8,
    /// Set when the host configures a stall-detection endstop pin for this channel.
    pub stall_endstop_configured: AtomicBool,
    /// Set while a stall detector check has latched during the active homing move.
    pub stall_latched: AtomicBool,
    /// Set while the homing current clamp is applied on the chip.
    pub homing_clamp_active: AtomicBool,
    /// Whether the stall detector had latched when the most recent homing mode finished.
    pub stall_result_latched: AtomicBool,
    /// Peak position error of the most recent completed homing mode, in TMC position units.
    pub stall_peak_error_units: AtomicU32,
    /// Detector tick at which the most recent latch set, 0 if none.
    pub stall_trigger_tick: AtomicU32,
    /// Which check latched during the most recent completed homing mode.
    /// Wire-encoded per `stall_detector::StallTriggerPath::as_u8` (0 = None,
    /// 1 = Ceiling, 2 = Margin).
    pub stall_trigger_path: AtomicU8,
    /// Largest `error - baseline` observed during the most recent completed
    /// homing mode, while the baseline was valid. 0 if it never warmed up.
    pub stall_peak_margin_delta_units: AtomicU32,
}

impl HomingState {
    /// Create homing state with the clamp disabled and no stall result.
    pub const fn new() -> Self {
        Self {
            homing_current_ma: AtomicU32::new(0),
            stall_ceiling_units: AtomicU32::new(0),
            stall_margin_units: AtomicU32::new(0),
            stall_persistence: AtomicU8::new(0),
            stall_endstop_configured: AtomicBool::new(false),
            stall_latched: AtomicBool::new(false),
            homing_clamp_active: AtomicBool::new(false),
            stall_result_latched: AtomicBool::new(false),
            stall_peak_error_units: AtomicU32::new(0),
            stall_trigger_tick: AtomicU32::new(0),
            stall_trigger_path: AtomicU8::new(0),
            stall_peak_margin_delta_units: AtomicU32::new(0),
        }
    }

    /// Restore every field to its default.
    pub fn reset(&self) {
        self.homing_current_ma.store(0, Ordering::Relaxed);
        self.stall_ceiling_units.store(0, Ordering::Relaxed);
        self.stall_margin_units.store(0, Ordering::Relaxed);
        self.stall_persistence.store(0, Ordering::Relaxed);
        self.stall_endstop_configured
            .store(false, Ordering::Relaxed);
        self.stall_latched.store(false, Ordering::Relaxed);
        self.homing_clamp_active.store(false, Ordering::Relaxed);
        self.stall_result_latched.store(false, Ordering::Relaxed);
        self.stall_peak_error_units.store(0, Ordering::Relaxed);
        self.stall_trigger_tick.store(0, Ordering::Relaxed);
        self.stall_trigger_path.store(0, Ordering::Relaxed);
        self.stall_peak_margin_delta_units
            .store(0, Ordering::Relaxed);
    }
}

impl Default for HomingState {
    fn default() -> Self {
        Self::new()
    }
}
