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

/// Notify a homing start through `send_outcome`, then run one loop iteration in homing state 1
/// whose maintenance group is ready to advance. `doorbell` is what the loop's wait receives.
/// Returns the wait the loop chose and whether the latch is still set afterwards.
fn notify_then_run_homing_group<const N: usize>(
    send_outcome: SendOutcome,
    doorbell: Option<TmcControlEvent>,
) -> (HomingWait, bool) {
    HOMING_STATE.store(1, Relaxed);
    let mut sends = 0;
    let notified = notify_homing_start(&HOMING_START_PENDING, |_| {
        sends += 1;
        Some(send_outcome)
    });
    assert_eq!(notified, Ok(()));
    assert_eq!(sends, 1);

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
    board.script_wait(doorbell);
    let mut drivers = ready_drivers();
    let mut control = control_loop(board, &mut drivers);
    defer_fast_ticks(&mut control);

    poll_until_blocked(&mut control);

    (first_wait(&control).0, HOMING_START_PENDING.load(Relaxed))
}

for_each_n!(notify_then_loop_runs_urgent_homing_and_clears_latch, {
    let guard = lock_and_reset();
    let (wait, latch_after) = notify_then_run_homing_group::<N>(SendOutcome::Full, None);
    assert_eq!(
        wait,
        HomingWait::MaintenanceOnly,
        "a dropped doorbell must not stop the latch from taking the urgent path"
    );
    assert!(!latch_after, "Advanced releases the latch");
    drop(guard);

    let _guard = lock_and_reset();
    let (wait, latch_after) =
        notify_then_run_homing_group::<N>(SendOutcome::Sent, Some(TmcControlEvent::HomingStart));
    assert_eq!(wait, HomingWait::MaintenanceOnly);
    assert!(
        !latch_after,
        "the doorbell does not change who owns the latch"
    );
});
