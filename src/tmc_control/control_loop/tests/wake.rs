use super::*;
use crate::tmc_control::scheduler::{ChannelMode, MaintenanceArm};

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
