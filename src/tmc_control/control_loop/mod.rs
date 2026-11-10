//! Board-agnostic TMC control loop, parameterised over the board's hardware seam.

mod board;
#[cfg(test)]
mod mock;

use core::sync::atomic::AtomicBool;

pub use board::{ChannelHandle, ControlBoard, MaintenanceExtras, ShutdownKind};

use crate::tmc::TmcRequest;
use crate::tmc_control::signals::TmcControlSignals;
use crate::tmc_control::wake::{HomingWait, HomingWakePolicy};
use crate::tmc_control::{ChannelDriver, ChannelScheduler, TmcControlConfig, bootstrap_tmc_safety};

/// Shared control loop for `N` TMC channels.
#[expect(dead_code)]
pub struct TmcControlLoop<B: ControlBoard<N>, const N: usize> {
    board: B,
    signals: TmcControlSignals<'static>,
    config: TmcControlConfig,
    homing_start_pending: &'static AtomicBool,
    drivers: [ChannelDriver; N],
    scheduler: ChannelScheduler<N>,
    homing_wake: HomingWakePolicy<TmcRequest>,
    group_all_ready: bool,
    group_retry: bool,
    shutdown_handled: bool,
}

impl<B: ControlBoard<N>, const N: usize> TmcControlLoop<B, N> {
    /// Build a loop around `board`. No hardware is touched until [`Self::run`].
    pub fn new(
        board: B,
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
            drivers: core::array::from_fn(|ch| ChannelDriver::new(ch as u8)),
            scheduler: ChannelScheduler::new(now_us, [1_000; N]),
            homing_wake: HomingWakePolicy::new(),
            group_all_ready: true,
            group_retry: false,
            shutdown_handled: false,
        }
    }

    /// Run the control loop. Never returns.
    ///
    /// Bootstraps every channel's safety registers in channel order, then waits on the board.
    pub async fn run(&mut self) -> ! {
        self.bootstrap_channels().await;
        loop {
            let deadline_us = self.board.now_us() + 1_000;
            let _ = self
                .board
                .wait(HomingWait::ReceiverOrDeadline, deadline_us)
                .await;
        }
    }

    async fn bootstrap_channels(&mut self) {
        let status_mask = self
            .board
            .drive_ctx(self.board.now_us(), 0, false, &self.config)
            .status_mask;
        for ch in 0..N {
            let ch = ch as u8;
            let result = match self.board.channel(ch) {
                Some(mut handle) => {
                    Some(bootstrap_tmc_safety(&mut handle.backend(), ch, status_mask).await)
                }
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
mod tests {
    use core::future::Future;
    use core::pin::pin;
    use core::sync::atomic::AtomicBool;
    use core::task::{Context, Poll, Waker};

    use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
    use embassy_sync::signal::Signal;
    use foci_tmc4671::registers::{ADC_VM_LIMITS, STATUS_MASK};

    use super::mock::{BoardEvent, MockBoard};
    use super::*;
    use crate::shutdown::ShutdownReason;
    use crate::tmc_control::test_spi::TEST_CONFIG;

    static SHUTDOWN_ACTIVE: AtomicBool = AtomicBool::new(false);
    static QUEUE_FLUSH: AtomicBool = AtomicBool::new(false);
    static FAULT_ACTIVE: AtomicBool = AtomicBool::new(false);
    static DISABLE_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();
    static HOMING_START_PENDING: AtomicBool = AtomicBool::new(false);

    fn control_loop<const N: usize>(board: MockBoard<N>) -> TmcControlLoop<MockBoard<N>, N> {
        TmcControlLoop::new(
            board,
            TmcControlSignals::new(
                &SHUTDOWN_ACTIVE,
                &QUEUE_FLUSH,
                &FAULT_ACTIVE,
                &DISABLE_SIGNAL,
            ),
            TmcControlConfig::new(168_000_000, 25_000, 1.0, TEST_CONFIG),
            &HOMING_START_PENDING,
        )
    }

    fn poll_until_blocked<const N: usize>(control: &mut TmcControlLoop<MockBoard<N>, N>) {
        let mut run = pin!(control.run());
        let mut cx = Context::from_waker(Waker::noop());
        assert!(matches!(run.as_mut().poll(&mut cx), Poll::Pending));
    }

    #[test]
    fn run_with_no_events_bootstraps_every_channel_once() {
        let mut board = MockBoard::<2>::new();
        board.script_wait(None);
        board.script_wait(None);
        let mut control = control_loop(board);

        poll_until_blocked(&mut control);

        let board = &control.board;
        assert_eq!(
            board.spi_writes_to(ADC_VM_LIMITS.addr()),
            [(0, u32::MAX), (1, u32::MAX)]
        );
        assert_eq!(
            board.spi_writes_to(STATUS_MASK.addr()),
            [(0, 1 << 26), (1, 1 << 26)]
        );
        assert!(matches!(
            board.events(),
            [
                BoardEvent::Channel(0),
                BoardEvent::Channel(1),
                BoardEvent::Wait(HomingWait::ReceiverOrDeadline, _),
                BoardEvent::Wait(HomingWait::ReceiverOrDeadline, _),
                BoardEvent::Wait(HomingWait::ReceiverOrDeadline, _),
            ]
        ));
    }

    #[test]
    fn run_with_a_missing_device_enters_the_invalid_channel_shutdown() {
        let mut board = MockBoard::<2>::new();
        board.remove_device(1);
        let mut control = control_loop(board);

        poll_until_blocked(&mut control);

        let board = &control.board;
        assert_eq!(board.spi_writes_to(ADC_VM_LIMITS.addr()), [(0, u32::MAX)]);
        assert!(
            board
                .events()
                .contains(&BoardEvent::EnterShutdown(ShutdownKind::InvalidChannel(1)))
        );
    }

    #[test]
    fn run_with_a_failed_bootstrap_enters_the_stage_shutdown_and_bootstraps_the_next_channel() {
        let mut board = MockBoard::<2>::new();
        board.fail_adc_vm_limits_write(0);
        let mut control = control_loop(board);

        poll_until_blocked(&mut control);

        let board = &control.board;
        assert!(
            board
                .events()
                .contains(&BoardEvent::EnterShutdown(ShutdownKind::Reason(
                    ShutdownReason::TmcBootstrapCh0AdcVmLimitsWriteFailed
                )))
        );
        assert_eq!(board.spi_writes_to(STATUS_MASK.addr()), [(1, 1 << 26)]);
    }
}
