//! Lease, queue-flush and commissioning-wait-exit phases of one loop iteration.

use core::sync::atomic::Ordering::{AcqRel, Relaxed, Release};

use super::{ChannelHandle, ControlBoard, ShutdownKind, TmcControlLoop, stepper_state, tmc_state};
use crate::shutdown::ShutdownReason;
use crate::tmc_control::TmcControlRuntime;
use crate::tmc_control::containment::{
    CommissionWaitExit, LeaseCheckDisposition, LeaseSnapshot, channel_needs_safe_state,
    classify_commission_wait_exit, classify_lease_check,
};
use crate::tmc_control::lifecycle::disarm_motor;
use crate::tmc_control::scheduler::ChannelMode;

impl<B: ControlBoard<N>, const N: usize> TmcControlLoop<'_, B, N> {
    /// Enter the clock-sync shutdown when the host-liveness lease has expired outside shutdown.
    ///
    /// Returns `true` when the shutdown was entered and the caller restarts the iteration.
    pub(super) fn check_lease(&mut self) -> bool {
        let now = self.board.clock_ticks();
        let snapshot = LeaseSnapshot::capture::<N>(now, self.config.clock_freq);
        match classify_lease_check(self.signals.shutdown_active.load(Relaxed), snapshot.expired) {
            LeaseCheckDisposition::Proceed => false,
            LeaseCheckDisposition::EnterClockSyncShutdown => {
                defmt::warn!(
                    "clock-sync lease expired: now={} last_liveness={} elapsed={} \
                     has_received_valid_clock={}",
                    now,
                    snapshot.last_liveness_ticks,
                    snapshot.elapsed_ticks,
                    snapshot.has_received_valid_clock,
                );
                self.board
                    .enter_shutdown(ShutdownKind::Reason(ShutdownReason::HostClockSyncExpired));
                true
            }
        }
    }

    /// Consume a config-reset queue flush request and return every channel to its power-on state.
    ///
    /// The request is taken together with the pending homing start in one critical section, so a
    /// homing start queued before the flush cannot survive it. Queued events are discarded.
    /// Channels holding armed or commissioning state are disarmed before their runtime and
    /// channel state are reset.
    pub(super) async fn handle_queue_flush(&mut self) {
        let flush = critical_section::with(|_| {
            if self.signals.queue_flush.swap(false, AcqRel) {
                self.homing_start_pending.store(false, Release);
                true
            } else {
                false
            }
        });
        if !flush {
            return;
        }

        self.homing_wake.reset_for_queue_flush();
        self.board.drain_events();
        let needs_disarm: [bool; N] =
            core::array::from_fn(|ch| channel_needs_safe_state(ch as u8, &self.drivers[ch]));
        self.board.quiesce_all(self.drivers);
        for driver in self.drivers.iter_mut() {
            driver.commission_trace_phase = None;
        }
        for ch in 0..N {
            let ch = ch as u8;
            if needs_disarm[usize::from(ch)] {
                if let Some(mut handle) = self.board.channel(ch) {
                    let mut state = self.drivers[usize::from(ch)]
                        .runtime
                        .dispatch_state(tmc_state(ch), stepper_state(ch));
                    disarm_motor(&mut handle.backend(), &mut state).await;
                } else {
                    self.board.enter_shutdown(ShutdownKind::InvalidChannel(ch));
                }
            }
            self.drivers[usize::from(ch)].runtime.reset_runtime_state();
            TmcControlRuntime::reset_channel_state(tmc_state(ch), stepper_state(ch));
            tmc_state(ch)
                .commissioning
                .commission_in_flight
                .store(false, Relaxed);
        }
        defmt::info!("TMC request queue flushed after config_reset");
    }

    /// Cancel a commissioning or restore run whose wait a board signal interrupted.
    ///
    /// Returns `true` when a signal ended the wait of some channel and the caller restarts the
    /// iteration. An operator cancel is left to the operator-cancel phase; every other exit
    /// latches a restore cancel, and an emergency disable also lowers every enable pin.
    pub(super) fn exit_commission_wait(&mut self) -> bool {
        for ch in 0..N {
            if !matches!(
                self.drivers[ch].mode(),
                ChannelMode::Commissioning | ChannelMode::Restore
            ) {
                continue;
            }
            let now = self.board.clock_ticks();
            let exit = classify_commission_wait_exit(
                self.signals.shutdown_active.load(Relaxed),
                self.signals.queue_flush.load(Relaxed),
                self.signals.disable_signal.signaled(),
                self.signals.fault_active.load(Relaxed),
                LeaseSnapshot::capture::<N>(now, self.config.clock_freq).expired,
                tmc_state(ch as u8)
                    .commissioning
                    .cancel_requested
                    .load(Relaxed),
            );
            let Some(exit) = exit else {
                continue;
            };
            if exit != CommissionWaitExit::Cancelled {
                self.drivers[ch].runtime.request_restore_cancel();
            }
            if exit == CommissionWaitExit::EmergencyDisable {
                self.board.lower_all_enable_pins();
            }
            return true;
        }
        false
    }
}
