use super::*;
use crate::tmc_control::scheduler::{ChannelMode, MaintenanceArm};
use crate::tmc_control::wake::{SendOutcome, TmcControlEvent, notify_homing_start};
use crate::tmc_control::{HomingMaintenanceResult, UnitClass, UnitOutcome};

/// The first wait the loop makes after bootstrap.
fn first_wait<const N: usize>(control: &TmcControlLoop<'_, MockBoard<N>, N>) -> (HomingWait, u64) {
    control
        .board
        .events()
        .iter()
        .find_map(|event| match event {
            BoardEvent::Wait(wait, deadline_us) => Some((*wait, *deadline_us)),
            _ => None,
        })
        .expect("loop never waited")
}

/// Anchor every channel's fast tick 5 ms out, so no scheduler source is due at time 0.
fn defer_fast_ticks<const N: usize>(control: &mut TmcControlLoop<'_, MockBoard<N>, N>) {
    for ch in 0..N as u8 {
        control.scheduler.set_mode(ch, ChannelMode::Ready, 0);
        control.scheduler.set_fast_period(ch, 5_000, 0);
    }
}

for_each_n!(
    wait_without_a_latch_polls_the_receiver_until_the_earliest_deadline,
    {
        let _guard = lock_and_reset();
        let mut board = MockBoard::<N>::new();
        board.script_wait(None);
        let mut drivers = ready_drivers();
        let mut control = control_loop(board, &mut drivers);
        defer_fast_ticks(&mut control);

        poll_until_blocked(&mut control);

        assert_eq!(
            first_wait(&control),
            (HomingWait::ReceiverOrDeadline, 5_000)
        );
    }
);

for_each_n!(latch_without_due_work_waits_for_maintenance_only, {
    let _guard = lock_and_reset();
    HOMING_START_PENDING.store(true, Relaxed);
    let board = MockBoard::<N>::new();
    let mut drivers = ready_drivers();
    let mut control = control_loop(board, &mut drivers);
    defer_fast_ticks(&mut control);

    poll_until_blocked(&mut control);

    let (wait, deadline_us) = first_wait(&control);
    assert_eq!(wait, HomingWait::MaintenanceOnly);
    assert_eq!(deadline_us, control.scheduler.maintenance_due_us());
    assert_eq!(
        control.scheduler.maintenance_arm_stats().state,
        MaintenanceArm::Armed
    );
});

/// What one loop run did after a homing-start notification.
struct NotifiedRun {
    /// The wait the loop chose first.
    wait: HomingWait,
    /// Whether the latch is still set afterwards.
    latch_after: bool,
    /// Number of waits that returned a `HomingStart` doorbell to the loop.
    doorbells_delivered: u32,
    /// Whether the loop dispatched any request to the board.
    handled_request: bool,
}

/// Notify a homing start through a `send` that reports `send_outcome`, then run the loop in
/// homing state 1 with a maintenance group ready to advance. The event `send` received is what the
/// loop's wait returns when `send_outcome` is `Sent`; any other outcome drops it.
fn notify_then_run_homing_group<const N: usize>(send_outcome: SendOutcome) -> NotifiedRun {
    HOMING_STATE.store(1, Relaxed);
    let mut sent = None;
    let notified = notify_homing_start(&HOMING_START_PENDING, |event| {
        sent = Some(event);
        Some(send_outcome)
    });
    assert_eq!(notified, Ok(()));
    let sent = sent.expect("notify_homing_start never handed an event to send");
    assert!(matches!(sent, TmcControlEvent::HomingStart));

    let mut board = MockBoard::<N>::new();
    for ch in 0..N as u8 {
        board.script_unit_outcome(
            UnitClass::Maintenance,
            ch,
            UnitOutcome::Maintenance {
                homing: HomingMaintenanceResult::ReadyToAdvance,
            },
        );
    }
    board.script_wait((send_outcome == SendOutcome::Sent).then_some(sent));
    let mut drivers = ready_drivers();
    let mut control = control_loop(board, &mut drivers);
    defer_fast_ticks(&mut control);

    poll_until_blocked(&mut control);

    NotifiedRun {
        wait: first_wait(&control).0,
        latch_after: HOMING_START_PENDING.load(Relaxed),
        doorbells_delivered: control.board.doorbells_delivered(),
        handled_request: control
            .board
            .events()
            .iter()
            .any(|event| matches!(event, BoardEvent::HandleRequest(..))),
    }
}

for_each_n!(notify_then_loop_runs_urgent_homing_and_clears_latch, {
    let guard = lock_and_reset();
    let dropped = notify_then_run_homing_group::<N>(SendOutcome::Full);
    assert_eq!(
        dropped.wait,
        HomingWait::MaintenanceOnly,
        "a dropped doorbell must not stop the latch from taking the urgent path"
    );
    assert!(!dropped.latch_after, "Advanced releases the latch");
    assert_eq!(dropped.doorbells_delivered, 0);
    drop(guard);

    let _guard = lock_and_reset();
    let delivered = notify_then_run_homing_group::<N>(SendOutcome::Sent);
    assert_eq!(delivered.wait, HomingWait::MaintenanceOnly);
    assert_eq!(
        delivered.doorbells_delivered, 1,
        "the loop's wait returned the HomingStart that notify_homing_start sent"
    );
    assert!(
        !delivered.handled_request,
        "a doorbell is not a request and must not be dispatched"
    );
    assert!(
        !delivered.latch_after,
        "the doorbell does not change who owns the latch"
    );
});
