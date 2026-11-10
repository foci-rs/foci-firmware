//! Host tests of the shared control loop against the scripted [`MockBoard`].
//!
//! Every test is generic over the channel count and runs for `N = 1` and `N = 2` through
//! [`for_each_n`]; a test that needs a second channel says so with an `_n2` suffix and is a
//! plain `#[test]`.

/// Define a test module `$name` whose `check::<N>()` body runs for `N = 1` and `N = 2`.
macro_rules! for_each_n {
    ($name:ident, $body:block) => {
        mod $name {
            use super::*;

            fn check<const N: usize>() $body

            #[test]
            fn n1() {
                check::<1>();
            }

            #[test]
            fn n2() {
                check::<2>();
            }
        }
    };
}

mod bootstrap;
mod cancel;
mod containment;
mod emergency;
mod iteration;
mod requests;
mod shutdown;
mod units;
mod wake;

use core::future::Future;
use core::pin::pin;
use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering::Relaxed;
use core::task::{Context, Poll, Waker};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use foci_tmc4671::registers::{ADC_VM_LIMITS, STATUS_FLAGS, STATUS_MASK};
use tokio::sync::MutexGuard;

use super::mock::{BoardEvent, MockBoard};
use super::*;
use crate::commission_dispatch::test_support::SHARED_STATE_MUTEX;
use crate::state::lifecycle::{HAS_RECEIVED_VALID_CLOCK, LAST_HOST_LIVENESS_TICKS};
use crate::state::stepper::{NO_STEPPER_CHANNEL, STEPPER_DEADLINE_MISS_CHANNEL};
use crate::state::trsync::{HOMING_REENTER_PENDING, HOMING_STATE, HOMING_TRIGGERED};
use crate::tmc_control::TmcControlRuntime;
use crate::tmc_control::test_spi::TEST_CONFIG;
use crate::tmc_control::wake::HomingWait;

static SHUTDOWN_ACTIVE: AtomicBool = AtomicBool::new(false);
static QUEUE_FLUSH: AtomicBool = AtomicBool::new(false);
static FAULT_ACTIVE: AtomicBool = AtomicBool::new(false);
static DISABLE_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static HOMING_START_PENDING: AtomicBool = AtomicBool::new(false);

/// The SPI writes `bootstrap_tmc_safety` makes on every channel, in order.
fn bootstrap_writes() -> std::vec::Vec<(u8, u32)> {
    std::vec![
        (ADC_VM_LIMITS.addr(), u32::MAX),
        (STATUS_MASK.addr(), 1 << 26),
        (STATUS_FLAGS.addr(), 0),
    ]
}

/// Hold the shared-statics lock and return every static the loop reads to its power-on value.
fn lock_and_reset() -> MutexGuard<'static, ()> {
    let guard = SHARED_STATE_MUTEX.blocking_lock();
    SHUTDOWN_ACTIVE.store(false, Relaxed);
    QUEUE_FLUSH.store(false, Relaxed);
    FAULT_ACTIVE.store(false, Relaxed);
    DISABLE_SIGNAL.reset();
    HOMING_START_PENDING.store(false, Relaxed);
    HAS_RECEIVED_VALID_CLOCK.store(false, Relaxed);
    LAST_HOST_LIVENESS_TICKS.store(0, Relaxed);
    STEPPER_DEADLINE_MISS_CHANNEL.store(NO_STEPPER_CHANNEL, Relaxed);
    HOMING_STATE.store(0, Relaxed);
    HOMING_TRIGGERED.store(0xFF, Relaxed);
    HOMING_REENTER_PENDING.store(false, Relaxed);
    for ch in 0..2 {
        TmcControlRuntime::reset_channel_state(
            crate::state::tmc::tmc_channel(ch).expect("test channel"),
            crate::state::stepper::stepper_channel(ch).expect("test channel"),
        );
        let arming = &crate::state::tmc::tmc_channel(ch)
            .expect("test channel")
            .arming;
        arming.motor_armed.store(false, Relaxed);
        arming.enable_pin_asserted.store(false, Relaxed);
    }
    guard
}

/// Fresh channel drivers, in the state a board's static holds them at power-on.
fn new_drivers<const N: usize>() -> [ChannelDriver; N] {
    core::array::from_fn(|ch| ChannelDriver::new(ch as u8))
}

/// Channel drivers that have finished their bootstrap, so no bootstrap unit is due.
fn ready_drivers<const N: usize>() -> [ChannelDriver; N] {
    let mut drivers = new_drivers();
    for driver in &mut drivers {
        driver.force_ready_phase();
    }
    drivers
}

fn control_loop<const N: usize>(
    board: MockBoard<N>,
    drivers: &mut [ChannelDriver; N],
) -> TmcControlLoop<'_, MockBoard<N>, N> {
    TmcControlLoop::new(
        board,
        drivers,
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

/// Board whose shutdown entry raises `SHUTDOWN_ACTIVE`, like the real boards.
fn shutdown_raising_board<const N: usize>() -> MockBoard<N> {
    let mut board = MockBoard::new();
    board.raise_on_shutdown(&SHUTDOWN_ACTIVE);
    board
}

fn poll_until_blocked<const N: usize>(control: &mut TmcControlLoop<'_, MockBoard<N>, N>) {
    let mut run = pin!(control.run());
    let mut cx = Context::from_waker(Waker::noop());
    assert!(matches!(run.as_mut().poll(&mut cx), Poll::Pending));
}

/// Drive a future that needs no wake-up to completion.
fn block_on_ready<F: Future>(future: F) -> F::Output {
    let mut future = pin!(future);
    let mut cx = Context::from_waker(Waker::noop());
    match future.as_mut().poll(&mut cx) {
        Poll::Ready(output) => output,
        Poll::Pending => panic!("future did not complete"),
    }
}
