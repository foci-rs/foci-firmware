//! Board-agnostic TMC control loop, parameterised over the board's hardware seam.

mod board;
mod cancel;
mod containment_phase;
mod emergency;
pub mod messages;
#[cfg(test)]
mod mock;
mod requests;
mod shutdown;
mod units;
mod wait;

use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering::Relaxed;

pub use board::{ChannelHandle, ControlBoard, MaintenanceExtras, ShutdownKind};

use crate::state::stepper::{StepperChannelState, stepper_channel};
use crate::state::tmc::{TmcChannelState, tmc_channel};
use crate::tmc::TmcRequest;
use crate::tmc_control::signals::TmcControlSignals;
use crate::tmc_control::wake::HomingWakePolicy;
use crate::tmc_control::{ChannelDriver, ChannelScheduler, TmcControlConfig, bootstrap_tmc_safety};

fn tmc_state(ch: u8) -> &'static TmcChannelState {
    tmc_channel(ch).expect("validated TMC channel")
}

fn stepper_state(ch: u8) -> &'static StepperChannelState {
    stepper_channel(ch).expect("validated TMC channel")
}

/// Shared control loop for `N` TMC channels.
///
/// The loop borrows the channel drivers instead of owning them. They are large, and a board
/// keeps them in a static so the task future that holds the loop stays small.
pub struct TmcControlLoop<'d, B: ControlBoard<N>, const N: usize> {
    board: B,
    signals: TmcControlSignals<'static>,
    config: TmcControlConfig,
    homing_start_pending: &'static AtomicBool,
    drivers: &'d mut [ChannelDriver; N],
    scheduler: ChannelScheduler<N>,
    homing_wake: HomingWakePolicy<TmcRequest>,
    group_all_ready: bool,
    group_retry: bool,
    shutdown_handled: bool,
}

impl<'d, B: ControlBoard<N>, const N: usize> TmcControlLoop<'d, B, N> {
    /// Build a loop around `board` that drives `drivers`. No hardware is touched until
    /// [`Self::run`].
    pub fn new(
        board: B,
        drivers: &'d mut [ChannelDriver; N],
        signals: TmcControlSignals<'static>,
        config: TmcControlConfig,
        homing_start_pending: &'static AtomicBool,
    ) -> Self {
        let now_us = board.now_us();
        Self {
            board,
            signals,
            config,
            homing_start_pending,
            drivers,
            scheduler: ChannelScheduler::new(now_us, [1_000; N]),
            homing_wake: HomingWakePolicy::new(),
            group_all_ready: true,
            group_retry: false,
            shutdown_handled: false,
        }
    }

    /// Run the control loop. Never returns.
    ///
    /// Bootstraps every channel's safety registers in channel order, then repeats one
    /// iteration: trace servicing, status-pin store, restore and operator cancel, shutdown
    /// handling, lease check, queue flush, emergency disable, commissioning-wait exit,
    /// scheduler mode sync, the wait for work, request admission and one scheduler unit, in that
    /// order.
    pub async fn run(&mut self) -> ! {
        self.bootstrap_channels().await;
        loop {
            self.board.service_trace();
            for ch in 0..N {
                let gains = self.drivers[ch].runtime.stored_gains();
                self.board.emit_control_state_frame(ch as u8, gains);
            }

            let levels = self.store_status_levels();

            if !self.drive_restore_cancels().await {
                continue;
            }

            let emergency_pending = self.signals.disable_signal.signaled()
                || self.signals.fault_active.load(Relaxed)
                || levels.contains(&true);
            if !self.drive_operator_cancels(emergency_pending).await {
                continue;
            }

            if self.signals.shutdown_active.load(Relaxed) {
                self.handle_shutdown().await;
                continue;
            }
            self.shutdown_handled = false;

            if self.check_lease() {
                continue;
            }
            self.handle_queue_flush().await;

            if self.handle_emergency_disable(levels).await {
                continue;
            }
            if self.exit_commission_wait() {
                continue;
            }

            self.sync_scheduler_modes();
            let (wait, event) = self.wait_for_work().await;
            if !self.admit_request(wait, event).await {
                continue;
            }

            self.run_scheduler_unit(levels).await;
        }
    }

    /// Sample every STATUS pin and publish the levels to the channel states.
    fn store_status_levels(&mut self) -> [bool; N] {
        let levels = self.board.status_levels();
        for (ch, level) in levels.iter().enumerate() {
            tmc_state(ch as u8)
                .arming
                .status_pin_asserted
                .store(*level, Relaxed);
        }
        levels
    }

    async fn bootstrap_channels(&mut self) {
        for ch in 0..N {
            let ch = ch as u8;
            let result = match self.board.channel(ch) {
                Some(mut handle) => Some(
                    bootstrap_tmc_safety(&mut handle.backend(), ch, B::STATUS_CRITICAL_MASK).await,
                ),
                None => None,
            };
            match result {
                Some(Ok(())) => {}
                Some(Err(failure)) => self
                    .board
                    .enter_shutdown(ShutdownKind::Reason(failure.shutdown_reason(ch))),
                None => self.board.enter_shutdown(ShutdownKind::InvalidChannel(ch)),
            }
        }
    }
}

#[cfg(test)]
mod tests;
