use foci_tmc4671::registers::{ADC_VM_LIMITS, STATUS_FLAGS, STATUS_MASK};

use super::*;
use crate::commissioning::CommissioningEngine;
use crate::commissioning::schedule::CommissionTerminal;
use crate::pid::InnerLoopGains;
use crate::shutdown::ShutdownReason;
use crate::tmc::{TmcRequest, TmcRequestKind};
use crate::tmc_control::wake::TmcControlEvent;

fn count(events: &[BoardEvent], wanted: &BoardEvent) -> usize {
    events.iter().filter(|event| *event == wanted).count()
}

fn dirty_gains() -> InnerLoopGains {
    InnerLoopGains {
        flux_p: crate::pid::p_gain(11),
        flux_i: crate::pid::i_gain(12),
        torque_p: crate::pid::p_gain(13),
        torque_i: crate::pid::i_gain(14),
    }
}

/// Channel 0 mid-commissioning, armed and in flight; every channel holds runtime and channel
/// state a config reset must clear.
fn dirty_every_channel<const N: usize>(control: &mut TmcControlLoop<'_, MockBoard<N>, N>) {
    control.drivers[0]
        .runtime
        .set_commission_engine(CommissioningEngine::test_calibrate(0).build());
    for ch in 0..N as u8 {
        let tmc = crate::state::tmc::tmc_channel(ch).expect("test channel");
        *control.drivers[usize::from(ch)].runtime.stored_gains_mut() = Some(dirty_gains());
        tmc.pid_error_sums_clear.store(true, Relaxed);
    }
    let channel0 = crate::state::tmc::tmc_channel(0).expect("test channel");
    channel0.arming.motor_armed.store(true, Relaxed);
    channel0
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);
}

fn bootstrap_writes() -> std::vec::Vec<(u8, u32)> {
    std::vec![
        (ADC_VM_LIMITS.addr(), u32::MAX),
        (STATUS_MASK.addr(), 1 << 26),
        (STATUS_FLAGS.addr(), 0),
    ]
}

for_each_n!(queue_flush_during_active_commission_disarms_and_resets, {
    let _guard = lock_and_reset();
    QUEUE_FLUSH.store(true, Relaxed);
    HOMING_START_PENDING.store(true, Relaxed);
    let mut board = MockBoard::<N>::new();
    board.script_wait(None);
    let mut drivers = new_drivers();
    let mut control = control_loop(board, &mut drivers);
    dirty_every_channel(&mut control);

    poll_until_blocked(&mut control);

    assert!(!QUEUE_FLUSH.load(Relaxed));
    assert!(!HOMING_START_PENDING.load(Relaxed));
    let board = &control.board;
    let channel0_writes = board.spi_writes_on(0);
    assert!(
        channel0_writes.len() > bootstrap_writes().len(),
        "channel 0 was not disarmed"
    );
    for ch in 1..N as u8 {
        assert_eq!(
            board.spi_writes_on(ch),
            bootstrap_writes(),
            "channel {ch} must not be disarmed"
        );
    }
    for ch in 0..N as u8 {
        let tmc = crate::state::tmc::tmc_channel(ch).expect("test channel");
        let runtime = &control.drivers[usize::from(ch)].runtime;
        assert!(
            runtime.stored_gains().is_none(),
            "channel {ch} runtime kept"
        );
        assert!(
            !tmc.pid_error_sums_clear.load(Relaxed),
            "channel {ch} state kept"
        );
        assert!(!tmc.commissioning.commission_in_flight.load(Relaxed));
        assert!(!tmc.arming.motor_armed.load(Relaxed));
    }
    assert!(!control.drivers[0].runtime.is_commission_active());
    assert_eq!(count(board.events(), &BoardEvent::DrainEvents), 1);
    let events = &board.events()[N..];
    let quiesce = events
        .iter()
        .position(|event| *event == BoardEvent::QuiesceAll)
        .expect("quiesce_all not called");
    let first_disarm = events
        .iter()
        .position(|event| *event == BoardEvent::Channel(0))
        .expect("channel 0 was never opened for the disarm");
    assert!(
        quiesce < first_disarm,
        "channel 0 was disarmed before the quiesce"
    );
});

for_each_n!(queue_flush_is_consumed_once, {
    let _guard = lock_and_reset();
    QUEUE_FLUSH.store(true, Relaxed);
    let mut board = MockBoard::<N>::new();
    board.script_wait(None);
    let mut drivers = new_drivers();
    let mut control = control_loop(board, &mut drivers);
    dirty_every_channel(&mut control);

    poll_until_blocked(&mut control);

    let events = control.board.events();
    assert_eq!(
        events
            .iter()
            .filter(|event| matches!(event, BoardEvent::Wait(..)))
            .count(),
        2,
        "second iteration did not run"
    );
    assert_eq!(count(events, &BoardEvent::DrainEvents), 1);
    assert_eq!(count(events, &BoardEvent::QuiesceAll), 1);
});

for_each_n!(queue_flush_discards_events_queued_before_it, {
    let _guard = lock_and_reset();
    QUEUE_FLUSH.store(true, Relaxed);
    let mut board = MockBoard::<N>::new();
    board.script_wait(Some(TmcControlEvent::HomingStart));
    board.script_wait(Some(TmcControlEvent::Request(TmcRequest::new(
        0,
        TmcRequestKind::SetEnable(false),
    ))));
    let mut drivers = new_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    let events = control.board.events();
    let drain = events
        .iter()
        .position(|event| *event == BoardEvent::DrainEvents)
        .expect("drain_events not called");
    let first_wait = events
        .iter()
        .position(|event| matches!(event, BoardEvent::Wait(..)))
        .expect("loop never waited");
    assert!(drain < first_wait);
    assert_eq!(
        events
            .iter()
            .filter(|event| matches!(event, BoardEvent::Wait(..)))
            .count(),
        1,
        "a discarded event was delivered"
    );
    assert!(
        !events
            .iter()
            .any(|event| matches!(event, BoardEvent::HandleRequest(..)))
    );
});

fn expire_lease() {
    crate::state::tmc::tmc_channel(0)
        .expect("test channel")
        .arming
        .enable_pin_asserted
        .store(true, Relaxed);
}

fn clock_sync_shutdowns(events: &[BoardEvent]) -> usize {
    count(
        events,
        &BoardEvent::EnterShutdown(ShutdownKind::Reason(ShutdownReason::HostClockSyncExpired)),
    )
}

for_each_n!(lease_expiry_enters_clock_sync_shutdown_once, {
    let _guard = lock_and_reset();
    expire_lease();
    let mut board = shutdown_raising_board::<N>();
    board.script_wait(None);
    let mut drivers = new_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    assert_eq!(clock_sync_shutdowns(control.board.events()), 1);
});

for_each_n!(lease_expiry_during_shutdown_does_not_reenter_shutdown, {
    let _guard = lock_and_reset();
    expire_lease();
    SHUTDOWN_ACTIVE.store(true, Relaxed);
    let mut board = MockBoard::<N>::new();
    board.script_wait(None);
    let mut drivers = new_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    assert_eq!(clock_sync_shutdowns(control.board.events()), 0);
});

for_each_n!(
    commission_wait_emergency_exit_lowers_pins_and_restarts_iteration,
    {
        let _guard = lock_and_reset();
        let mut board = shutdown_raising_board::<N>();
        board.signal_on_clock_call(2, &DISABLE_SIGNAL);
        board.script_wait(None);
        let mut drivers = new_drivers();
        let mut control = control_loop(board, &mut drivers);
        control.drivers[0].force_ready_phase();
        control.drivers[0]
            .runtime
            .set_commission_engine(CommissioningEngine::test_calibrate(0).build());
        control.drivers[0]
            .runtime
            .begin_commissioning_terminal(CommissionTerminal::SelftestDone, &control.config);
        assert!(control.drivers[0].runtime.is_restore_pending());

        poll_until_blocked(&mut control);

        let events = control.board.events();
        let lowered = events
            .iter()
            .position(|event| *event == BoardEvent::LowerAllEnablePins)
            .expect("enable pins not lowered");
        assert!(
            !events[..lowered]
                .iter()
                .any(|event| matches!(event, BoardEvent::Wait(..))),
            "iteration was not restarted"
        );
        assert_eq!(events[lowered + 1], BoardEvent::ServiceTrace);
        assert!(
            !control.drivers[0].runtime.is_restore_pending(),
            "restore cancel was not requested"
        );
    }
);
