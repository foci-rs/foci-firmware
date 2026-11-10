//! Emergency-disable phase of one loop iteration.

use core::sync::atomic::Ordering::Relaxed;

use super::{ChannelHandle, ControlBoard, ShutdownKind, TmcControlLoop};
use crate::shutdown::ShutdownReason;
use crate::state::stepper::{NO_STEPPER_CHANNEL, STEPPER_DEADLINE_MISS_CHANNEL};
use crate::tmc_control::{
    EmergencyDisableFault, classify_emergency_disable_fault, combine_emergency_disable_fault,
};

impl<B: ControlBoard<N>, const N: usize> TmcControlLoop<'_, B, N> {
    /// Contain a pending fault: quiesce, poll every channel's `STATUS_FLAGS` and shut down.
    ///
    /// A fault is pending when the disable signal was raised, the fault latch is set or a
    /// STATUS pin level in `levels` is high. The latch is retired only when no STATUS pin and no
    /// disable signal still reports a fault after containment. Returns `true` when the
    /// emergency path ran and the caller restarts the iteration.
    pub(super) async fn handle_emergency_disable(&mut self, levels: [bool; N]) -> bool {
        if self.signals.disable_signal.try_take().is_none()
            && !self.signals.fault_active.load(Relaxed)
            && !levels.contains(&true)
        {
            return false;
        }

        let deadline_channel = STEPPER_DEADLINE_MISS_CHANNEL.swap(NO_STEPPER_CHANNEL, Relaxed);
        self.board.quiesce_all(self.drivers);
        for driver in self.drivers.iter_mut() {
            driver.commission_trace_phase = None;
        }

        let mut fault = EmergencyDisableFault::Generic;
        for ch in 0..N {
            let ch = ch as u8;
            let status_flags = match self.board.channel(ch) {
                Some(mut handle) => handle.read_status_flags().await,
                None => Err(()),
            };
            fault = combine_emergency_disable_fault(
                fault,
                classify_emergency_disable_fault(status_flags),
            );
            self.board.trace_emergency_disable(ch, status_flags);
            if let Ok(flags) = status_flags {
                defmt::error!(
                    "TMC4671 channel {} emergency disable: STATUS={:#010x}",
                    ch,
                    flags
                );
            } else {
                defmt::error!(
                    "TMC4671 channel {} emergency disable: STATUS read failed",
                    ch
                );
            }
        }

        let levels = self.store_status_levels();
        if levels.contains(&true) || self.signals.disable_signal.signaled() {
            defmt::error!("TMC4671 fault still reported after containment; latch kept");
        } else {
            self.signals.fault_active.store(false, Relaxed);
        }

        let kind = match fault {
            EmergencyDisableFault::AdcCurrentClipped => {
                ShutdownKind::Message("TMC4671: ADC current clipped (overcurrent)")
            }
            EmergencyDisableFault::StatusReadFailed => {
                ShutdownKind::Message("TMC4671: STATUS_FLAGS read failed")
            }
            EmergencyDisableFault::Generic if deadline_channel == NO_STEPPER_CHANNEL => {
                ShutdownKind::Message("TMC4671 fault")
            }
            EmergencyDisableFault::Generic => {
                ShutdownKind::Reason(ShutdownReason::StepperTooFarInPast)
            }
        };
        self.board.enter_shutdown(kind);
        true
    }
}
