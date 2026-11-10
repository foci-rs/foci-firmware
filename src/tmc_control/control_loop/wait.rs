//! Maintenance-arm and wait phases of one loop iteration.

use core::sync::atomic::Ordering::{Acquire, Relaxed};

use super::{ControlBoard, TmcControlLoop};
use crate::tmc_control::maintenance::{MaintenanceArm, MaintenanceSnapshot, maintenance_arm};
use crate::tmc_control::scheduler::MaintenanceArm as SchedulerMaintenanceArm;
use crate::tmc_control::wake::{HomingWait, TmcControlEvent};

/// Deadline of a wait with no armed scheduler source.
const IDLE_WAIT_US: u64 = 1_000;

impl<B: ControlBoard<N>, const N: usize> TmcControlLoop<'_, B, N> {
    /// Move every channel's scheduler slot to its driver's current mode.
    pub(super) fn sync_scheduler_modes(&mut self) {
        let now_us = self.board.now_us();
        for (ch, driver) in self.drivers.iter().enumerate() {
            self.scheduler.set_mode(ch as u8, driver.mode(), now_us);
        }
    }

    /// Arm or disarm the maintenance deadline from the live channel and signal state.
    ///
    /// Runs after the iteration's trace servicing, so a trace-mode change applied there is seen.
    pub(super) fn apply_live_maintenance_arm(&mut self, now_us: u64) {
        let extras = self.board.maintenance_extras();
        let channels: [_; N] =
            core::array::from_fn(|ch| self.board.maintenance_channel(ch as u8, &self.drivers[ch]));
        let decision = maintenance_arm(MaintenanceSnapshot {
            shutdown_active: self.signals.shutdown_active.load(Relaxed),
            fault_active: self.signals.fault_active.load(Relaxed),
            queue_flush_pending: self.signals.queue_flush.load(Relaxed),
            disable_signal_pending: self.signals.disable_signal.signaled(),
            homing_state: extras.homing_state,
            homing_triggered: extras.homing_triggered,
            homing_start_pending: self.homing_start_pending.load(Acquire),
            channels,
            trace_mode: extras.trace_mode,
        });
        let arm = match decision {
            MaintenanceArm::Armed => SchedulerMaintenanceArm::Armed,
            MaintenanceArm::Disarmed => SchedulerMaintenanceArm::Disarmed,
        };
        self.scheduler.set_maintenance_arm(arm, now_us);
    }

    /// Choose the wait source, wait, and re-evaluate the maintenance arm.
    ///
    /// Returns the wait that was selected and the event the board received during it, if any.
    pub(super) async fn wait_for_work(&mut self) -> (HomingWait, Option<TmcControlEvent>) {
        let now_us = self.board.now_us();
        self.apply_live_maintenance_arm(now_us);
        let wait = self.homing_wake.next_wait(
            self.homing_start_pending.load(Acquire),
            self.scheduler
                .earliest_due_us()
                .is_some_and(|due| due <= now_us),
        );
        let deadline_us = match wait {
            HomingWait::RunScheduler | HomingWait::ProcessRetained => now_us,
            HomingWait::MaintenanceOnly => {
                self.scheduler
                    .set_maintenance_arm(SchedulerMaintenanceArm::Armed, self.board.now_us());
                self.scheduler.maintenance_due_us()
            }
            HomingWait::ReceiverOrDeadline => self
                .scheduler
                .earliest_due_us()
                .unwrap_or_else(|| self.board.now_us() + IDLE_WAIT_US),
        };
        let event = self.board.wait(wait, deadline_us).await;
        let now_us = self.board.now_us();
        self.apply_live_maintenance_arm(now_us);
        (wait, event)
    }
}
