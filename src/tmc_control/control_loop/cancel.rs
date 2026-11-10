//! Restore-cancel and operator-cancel phases of one loop iteration.

use core::sync::atomic::Ordering::Relaxed;

use super::{ChannelHandle, ControlBoard, ShutdownKind, TmcControlLoop, stepper_state, tmc_state};
use crate::commission_dispatch::CommissionOutcome;
use crate::commissioning::run_types::CommissionError;

impl<B: ControlBoard<N>, const N: usize> TmcControlLoop<'_, B, N> {
    /// Drain every latched restore cancel to safe state.
    ///
    /// Returns `false` after entering the invalid-channel shutdown for a channel that has no
    /// device; the caller restarts the iteration.
    pub(super) async fn drive_restore_cancels(&mut self) -> bool {
        for ch in 0..N {
            if !self.drivers[ch].runtime.restore_cancel_pending() {
                continue;
            }
            let ch = ch as u8;
            let Some(mut handle) = self.board.channel(ch) else {
                self.board.enter_shutdown(ShutdownKind::InvalidChannel(ch));
                return false;
            };
            let _ = self.drivers[usize::from(ch)]
                .runtime
                .drive_restore_cancel(
                    &mut handle.backend(),
                    tmc_state(ch),
                    stepper_state(ch),
                    CommissionError::Shutdown,
                )
                .await;
        }
        true
    }

    /// Cancel the commissioning run of every channel with an operator cancel request.
    ///
    /// Skipped while `emergency_pending`, so the emergency path owns the quiesce. Returns
    /// `false` after entering the invalid-channel shutdown for a channel that has no device;
    /// the caller restarts the iteration.
    pub(super) async fn drive_operator_cancels(&mut self, emergency_pending: bool) -> bool {
        if emergency_pending {
            return true;
        }
        for ch in 0..N {
            let ch = ch as u8;
            if !tmc_state(ch).commissioning.cancel_requested.load(Relaxed) {
                continue;
            }
            let pwm_maxcnt = self.config.tmc.pwm_maxcnt;
            let Some(mut handle) = self.board.channel(ch) else {
                self.board.enter_shutdown(ShutdownKind::InvalidChannel(ch));
                return false;
            };
            let outcome = self.drivers[usize::from(ch)]
                .runtime
                .drive_operator_cancel(
                    &mut handle.backend(),
                    tmc_state(ch),
                    stepper_state(ch),
                    pwm_maxcnt,
                )
                .await;
            drop(handle);
            if let Some(CommissionOutcome::Terminal { reply, actions }) = outcome {
                let driver = &mut self.drivers[usize::from(ch)];
                driver.commission_trace_phase = None;
                let mut state = driver
                    .runtime
                    .dispatch_state(tmc_state(ch), stepper_state(ch));
                self.board
                    .apply_stepper_post_action(ch, actions.stepper, &mut state);
                crate::diagnostic::mark_p1_reply_construction_start();
                self.board.emit_terminal_reply(ch, reply);
                crate::diagnostic::mark_p1_reply_construction_end();
            }
        }
        true
    }
}
