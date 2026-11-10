//! Shutdown safe-state phase of one loop iteration.

use core::sync::atomic::Ordering::Relaxed;

use super::{ChannelHandle, ControlBoard, TmcControlLoop, stepper_state, tmc_state};
use crate::tmc_control::lifecycle::apply_shutdown_safe_state;
use crate::tmc_control::wake::HomingWait;

impl<B: ControlBoard<N>, const N: usize> TmcControlLoop<'_, B, N> {
    /// Apply the shutdown safe state, then wait one millisecond.
    ///
    /// The safe state is applied until every channel had a device. A channel without one leaves
    /// `shutdown_handled` false, so the next iteration retries every channel.
    pub(super) async fn handle_shutdown(&mut self) {
        if !self.shutdown_handled {
            for driver in self.drivers.iter_mut() {
                driver.commission_trace_phase = None;
            }
            let mut complete = true;
            for ch in 0..N {
                let ch = ch as u8;
                let Some(mut handle) = self.board.channel(ch) else {
                    complete = false;
                    continue;
                };
                apply_shutdown_safe_state(
                    &mut self.drivers[usize::from(ch)].runtime,
                    &mut handle.backend(),
                    tmc_state(ch),
                    stepper_state(ch),
                )
                .await;
                tmc_state(ch)
                    .commissioning
                    .commission_in_flight
                    .store(false, Relaxed);
            }
            self.board.quiesce_all(self.drivers);
            self.shutdown_handled = complete;
        }
        let deadline_us = self.board.now_us() + 1_000;
        let _ = self
            .board
            .wait(HomingWait::MaintenanceOnly, deadline_us)
            .await;
    }
}
