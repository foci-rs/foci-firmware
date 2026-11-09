//! Motor-arming and pin-level state for one TMC4671 channel.

use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32, Ordering};

/// Armed flag, pin levels and the safe-state restore bookkeeping.
pub struct ArmingState {
    /// Whether the motor is armed; the step ISR returns early while it is clear.
    pub motor_armed: AtomicBool,
    /// Mirrors the physical enable-pin GPIO level; written only by the
    /// `CommissionMotorControl::set_enable_pin` impl on `SharedCommissioningBackend`.
    pub enable_pin_asserted: AtomicBool,
    /// Mirrors the physical TMC4671 status-pin level; written by the board task each control pass.
    pub status_pin_asserted: AtomicBool,
    /// Captured at commission time from the `MOTOR_TYPE_N_POLE_PAIRS` write; zero means no
    /// commission yet (sentinel check inactive). Used by `arm_motor_electrical` to detect silent
    /// chip resets.
    pub motor_sentinel: AtomicU32,
    /// Set by every `restore_safe_state_via_backend` pass, clean or not; cleared only by
    /// `arm_motor_electrical` after the sentinel and PI-representation readbacks succeed, or by
    /// `reset()`.
    /// A restore alone does not confirm the chip is safe to arm.
    pub safe_state_incomplete: AtomicBool,
    /// Set when the most recent restore pass had a verified-write or PID-error-sum-clear failure;
    /// `arm_motor_electrical` refuses to arm while set. Cleared by the next failure-free restore
    /// pass.
    pub safe_state_last_pass_failed: AtomicBool,
    /// Number of verified writes that failed in the most recent restore pass.
    pub safe_state_failed_writes: AtomicU8,
    /// Address of the first write that failed in the most recent restore pass; `0xFF` means none.
    pub safe_state_first_failed_register: AtomicU8,
    /// Logical sub-register selector (4=torque, 5=flux, 6=velocity, 7=position) when the first
    /// failure was a PID error-sum clear, since all four share one physical selector; `0xFF`
    /// otherwise.
    pub safe_state_first_failed_sub_addr: AtomicU8,
    /// Board-monotonic ms timestamp of the most recent restore pass; diagnostic only, wraps every
    /// ~49 days.
    pub safe_state_failure_timestamp_ms: AtomicU32,
    /// Completed restore passes, clean or not; saturating, cleared only by
    /// [`crate::state::tmc::TmcChannelState::reset`].
    pub safe_state_pass_count: AtomicU16,
    pi_representation_established: AtomicBool,
}

impl ArmingState {
    /// Create arming state with the motor disarmed and both pins deasserted.
    pub const fn new() -> Self {
        Self {
            motor_armed: AtomicBool::new(false),
            enable_pin_asserted: AtomicBool::new(false),
            status_pin_asserted: AtomicBool::new(false),
            motor_sentinel: AtomicU32::new(0),
            safe_state_incomplete: AtomicBool::new(false),
            safe_state_last_pass_failed: AtomicBool::new(false),
            safe_state_failed_writes: AtomicU8::new(0),
            safe_state_first_failed_register: AtomicU8::new(0xFF),
            safe_state_first_failed_sub_addr: AtomicU8::new(0xFF),
            safe_state_failure_timestamp_ms: AtomicU32::new(0),
            safe_state_pass_count: AtomicU16::new(0),
            pi_representation_established: AtomicBool::new(false),
        }
    }

    /// Disarm the motor and clear the status-pin mirror and safe-state bookkeeping;
    /// `enable_pin_asserted` mirrors the hardware pin and is left alone.
    pub fn reset(&self) {
        self.motor_armed.store(false, Ordering::Relaxed);
        self.status_pin_asserted.store(false, Ordering::Relaxed);
        self.motor_sentinel.store(0, Ordering::Relaxed);
        self.safe_state_incomplete.store(false, Ordering::Relaxed);
        self.safe_state_last_pass_failed
            .store(false, Ordering::Relaxed);
        self.safe_state_failed_writes.store(0, Ordering::Relaxed);
        self.safe_state_first_failed_register
            .store(0xFF, Ordering::Relaxed);
        self.safe_state_first_failed_sub_addr
            .store(0xFF, Ordering::Relaxed);
        self.safe_state_failure_timestamp_ms
            .store(0, Ordering::Relaxed);
        self.safe_state_pass_count.store(0, Ordering::Relaxed);
        self.clear_pi_representation_established();
    }

    /// Return whether startup established the fixed PI representation.
    pub fn pi_representation_established(&self) -> bool {
        self.pi_representation_established.load(Ordering::Acquire)
    }

    pub(crate) fn clear_pi_representation_established(&self) {
        self.pi_representation_established
            .store(false, Ordering::Release);
    }

    pub(crate) fn mark_pi_representation_established(&self) {
        self.pi_representation_established
            .store(true, Ordering::Release);
    }
}

impl Default for ArmingState {
    fn default() -> Self {
        Self::new()
    }
}
