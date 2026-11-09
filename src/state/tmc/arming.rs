//! Motor-arming and pin-level state for one TMC4671 channel.

use core::sync::atomic::{AtomicBool, Ordering};

/// Armed flag and the enable and status pin levels.
pub struct ArmingState {
    pub motor_armed: AtomicBool,
    /// Mirrors the physical enable-pin GPIO level; written only by the
    /// `CommissionMotorControl::set_enable_pin` impl on `SharedCommissioningBackend`.
    pub enable_pin_asserted: AtomicBool,
    pub status_pin_asserted: AtomicBool,
}

impl ArmingState {
    /// Create arming state with the motor disarmed and both pins deasserted.
    pub const fn new() -> Self {
        Self {
            motor_armed: AtomicBool::new(false),
            enable_pin_asserted: AtomicBool::new(false),
            status_pin_asserted: AtomicBool::new(false),
        }
    }

    /// Disarm the motor and clear the status-pin mirror; `enable_pin_asserted` mirrors the
    /// hardware pin and is left alone.
    pub fn reset(&self) {
        self.motor_armed.store(false, Ordering::Relaxed);
        self.status_pin_asserted.store(false, Ordering::Relaxed);
    }
}

impl Default for ArmingState {
    fn default() -> Self {
        Self::new()
    }
}
