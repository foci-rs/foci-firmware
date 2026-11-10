//! Pure maintenance-arm decision over copied channel state.

use super::scheduler::ChannelMode;
use crate::trace::sampling::TraceMode;

/// Maintenance-relevant state copied from one TMC channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChannelMaintenanceSnapshot {
    /// Scheduler mode of the channel.
    pub mode: ChannelMode,
    /// Whether the channel driver has no outstanding obligations.
    pub driver_obligations_clear: bool,
    /// Whether the channel enable pin is asserted.
    pub enable_pin_asserted: bool,
    /// Whether the motor is armed for stepping.
    pub motor_armed: bool,
    /// Whether a commissioning run is in flight.
    pub commission_in_flight: bool,
    /// Pending configuration-apply bits.
    pub config_apply_pending: u8,
    /// Whether a feedforward reset is outstanding.
    pub feedforward_reset: bool,
    /// Whether a PID error-sum clear is outstanding.
    pub pid_error_sums_clear: bool,
    /// Whether the homing current clamp is active.
    pub homing_clamp_active: bool,
    /// Whether a stall is latched.
    pub stall_latched: bool,
    /// Whether the step timer is running.
    pub step_timer_active: bool,
    /// Whether the step queue is empty.
    pub step_queue_empty: bool,
}

impl ChannelMaintenanceSnapshot {
    fn proves_quiescence(self) -> bool {
        matches!(self.mode, ChannelMode::Ready)
            && self.driver_obligations_clear
            && !self.enable_pin_asserted
            && !self.motor_armed
            && !self.commission_in_flight
            && self.config_apply_pending == 0
            && !self.feedforward_reset
            && !self.pid_error_sums_clear
            && !self.homing_clamp_active
            && !self.stall_latched
            && !self.step_timer_active
            && self.step_queue_empty
    }
}

/// Owned state used for one maintenance-arm decision.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MaintenanceSnapshot<const N: usize> {
    /// Whether MCU shutdown is active.
    pub shutdown_active: bool,
    /// Whether a TMC fault is active.
    pub fault_active: bool,
    /// Whether a queue flush is pending.
    pub queue_flush_pending: bool,
    /// Whether an emergency-disable signal is pending.
    pub disable_signal_pending: bool,
    /// Current homing state.
    pub homing_state: u8,
    /// Homing trigger value; `0xFF` means untriggered.
    pub homing_triggered: u8,
    /// Whether urgent homing preparation is pending.
    pub homing_start_pending: bool,
    /// Per-channel snapshots.
    pub channels: [ChannelMaintenanceSnapshot; N],
    /// Live trace mode; Critical and Diagnostic sample on the maintenance tick.
    pub trace_mode: TraceMode,
}

impl<const N: usize> MaintenanceSnapshot<N> {
    fn proves_quiescence(self) -> bool {
        !self.shutdown_active
            && !self.fault_active
            && !self.queue_flush_pending
            && !self.disable_signal_pending
            && self.homing_state == 0
            && self.homing_triggered == 0xFF
            && !self.homing_start_pending
            && self
                .channels
                .into_iter()
                .all(ChannelMaintenanceSnapshot::proves_quiescence)
            && matches!(self.trace_mode, TraceMode::Dormant)
    }
}

/// Whether the shared maintenance deadline must remain active.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MaintenanceArm {
    /// Required work exists or quiescence cannot be proven.
    Armed,
    /// All channels and all global state prove quiescence and the trace mode is Dormant.
    Disarmed,
}

/// Consume one snapshot and derive its conservative maintenance-arm state.
pub fn maintenance_arm<const N: usize>(snapshot: MaintenanceSnapshot<N>) -> MaintenanceArm {
    if snapshot.proves_quiescence() {
        MaintenanceArm::Disarmed
    } else {
        MaintenanceArm::Armed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quiescent_channel() -> ChannelMaintenanceSnapshot {
        ChannelMaintenanceSnapshot {
            mode: ChannelMode::Ready,
            driver_obligations_clear: true,
            enable_pin_asserted: false,
            motor_armed: false,
            commission_in_flight: false,
            config_apply_pending: 0,
            feedforward_reset: false,
            pid_error_sums_clear: false,
            homing_clamp_active: false,
            stall_latched: false,
            step_timer_active: false,
            step_queue_empty: true,
        }
    }

    fn quiescent_snapshot() -> MaintenanceSnapshot<2> {
        MaintenanceSnapshot {
            shutdown_active: false,
            fault_active: false,
            queue_flush_pending: false,
            disable_signal_pending: false,
            homing_state: 0,
            homing_triggered: 0xFF,
            homing_start_pending: false,
            channels: [quiescent_channel(), quiescent_channel()],
            trace_mode: TraceMode::Dormant,
        }
    }

    #[test]
    fn maintenance_quiescence_requires_every_snapshot_field() {
        type Invalidate = fn(&mut MaintenanceSnapshot<2>);
        let invalidations: &[(&str, Invalidate)] = &[
            ("shutdown", |s| s.shutdown_active = true),
            ("fault", |s| s.fault_active = true),
            ("queue flush", |s| s.queue_flush_pending = true),
            ("disable signal", |s| s.disable_signal_pending = true),
            ("homing state", |s| s.homing_state = 1),
            ("homing trigger", |s| s.homing_triggered = 0),
            ("homing start", |s| s.homing_start_pending = true),
            ("channel 0 mode", |s| {
                s.channels[0].mode = ChannelMode::Parked;
            }),
            ("channel 1 mode", |s| {
                s.channels[1].mode = ChannelMode::Parked;
            }),
            ("channel 0 driver", |s| {
                s.channels[0].driver_obligations_clear = false;
            }),
            ("channel 1 driver", |s| {
                s.channels[1].driver_obligations_clear = false;
            }),
            ("channel 0 enable", |s| {
                s.channels[0].enable_pin_asserted = true;
            }),
            ("channel 1 enable", |s| {
                s.channels[1].enable_pin_asserted = true;
            }),
            ("channel 0 armed", |s| s.channels[0].motor_armed = true),
            ("channel 1 armed", |s| s.channels[1].motor_armed = true),
            ("channel 0 commission", |s| {
                s.channels[0].commission_in_flight = true;
            }),
            ("channel 1 commission", |s| {
                s.channels[1].commission_in_flight = true;
            }),
            ("channel 0 config", |s| {
                s.channels[0].config_apply_pending = 1;
            }),
            ("channel 1 config", |s| {
                s.channels[1].config_apply_pending = 1;
            }),
            ("channel 0 feedforward", |s| {
                s.channels[0].feedforward_reset = true;
            }),
            ("channel 1 feedforward", |s| {
                s.channels[1].feedforward_reset = true;
            }),
            ("channel 0 PID", |s| {
                s.channels[0].pid_error_sums_clear = true;
            }),
            ("channel 1 PID", |s| {
                s.channels[1].pid_error_sums_clear = true;
            }),
            ("channel 0 clamp", |s| {
                s.channels[0].homing_clamp_active = true;
            }),
            ("channel 1 clamp", |s| {
                s.channels[1].homing_clamp_active = true;
            }),
            ("channel 0 stall", |s| s.channels[0].stall_latched = true),
            ("channel 1 stall", |s| s.channels[1].stall_latched = true),
            ("channel 0 timer", |s| {
                s.channels[0].step_timer_active = true;
            }),
            ("channel 1 timer", |s| {
                s.channels[1].step_timer_active = true;
            }),
            ("channel 0 queue", |s| {
                s.channels[0].step_queue_empty = false;
            }),
            ("channel 1 queue", |s| {
                s.channels[1].step_queue_empty = false;
            }),
            ("trace critical", |s| s.trace_mode = TraceMode::Critical),
            ("trace diagnostic", |s| s.trace_mode = TraceMode::Diagnostic),
        ];

        assert_eq!(
            maintenance_arm(quiescent_snapshot()),
            MaintenanceArm::Disarmed
        );
        for (name, invalidate) in invalidations {
            let mut snapshot = quiescent_snapshot();
            invalidate(&mut snapshot);
            assert_eq!(maintenance_arm(snapshot), MaintenanceArm::Armed, "{name}");
        }
    }

    #[test]
    fn maintenance_quiescence_fails_active_for_unsupported_modes_and_multiple_work_items() {
        for mode in [
            ChannelMode::Bootstrap,
            ChannelMode::Commissioning,
            ChannelMode::Restore,
            ChannelMode::Parked,
        ] {
            let mut snapshot = quiescent_snapshot();
            snapshot.channels[0].mode = mode;
            assert_eq!(maintenance_arm(snapshot), MaintenanceArm::Armed);
        }

        let mut snapshot = quiescent_snapshot();
        snapshot.channels[0].motor_armed = true;
        snapshot.channels[1].step_queue_empty = false;
        snapshot.fault_active = true;
        assert_eq!(maintenance_arm(snapshot), MaintenanceArm::Armed);
    }

    #[test]
    fn maintenance_snapshot_is_owned_copy_state() {
        fn assert_owned_copy_static<T: Copy + 'static>() {}

        assert_owned_copy_static::<MaintenanceSnapshot<2>>();
        assert_owned_copy_static::<ChannelMaintenanceSnapshot>();
    }
}
