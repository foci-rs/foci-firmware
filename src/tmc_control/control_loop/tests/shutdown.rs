use super::*;

fn count(events: &[BoardEvent], wanted: &BoardEvent) -> usize {
    events.iter().filter(|event| *event == wanted).count()
}

fn arm_every_channel<const N: usize>() {
    for ch in 0..N as u8 {
        let tmc = crate::state::tmc::tmc_channel(ch).expect("test channel");
        tmc.arming.motor_armed.store(true, Relaxed);
        tmc.commissioning.commission_in_flight.store(true, Relaxed);
    }
}

for_each_n!(shutdown_with_missing_device_is_not_marked_handled, {
    let _guard = lock_and_reset();
    let missing = N - 1;
    SHUTDOWN_ACTIVE.store(true, Relaxed);
    arm_every_channel::<N>();
    let mut board = MockBoard::<N>::new();
    board.remove_device(missing);
    board.script_wait(None);
    let mut drivers = new_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    for ch in 0..missing as u8 {
        let tmc = crate::state::tmc::tmc_channel(ch).expect("test channel");
        assert!(
            !tmc.arming.motor_armed.load(Relaxed),
            "channel {ch} not made safe"
        );
        assert!(!tmc.commissioning.commission_in_flight.load(Relaxed));
    }
    let events = control.board.events();
    assert_eq!(
        count(
            events,
            &BoardEvent::EnterShutdown(ShutdownKind::InvalidChannel(missing as u8))
        ),
        1
    );
    assert_eq!(count(events, &BoardEvent::QuiesceAll), 2);
    assert!(!control.shutdown_handled);
});

for_each_n!(shutdown_with_every_device_present_is_applied_once, {
    let _guard = lock_and_reset();
    SHUTDOWN_ACTIVE.store(true, Relaxed);
    arm_every_channel::<N>();
    let mut board = MockBoard::<N>::new();
    board.script_wait(None);
    board.script_wait(None);
    let mut drivers = new_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    for ch in 0..N as u8 {
        let tmc = crate::state::tmc::tmc_channel(ch).expect("test channel");
        assert!(
            !tmc.arming.motor_armed.load(Relaxed),
            "channel {ch} not made safe"
        );
        assert!(!tmc.commissioning.commission_in_flight.load(Relaxed));
    }
    let events = control.board.events();
    assert_eq!(count(events, &BoardEvent::QuiesceAll), 1);
    assert_eq!(
        events
            .iter()
            .filter(|event| matches!(event, BoardEvent::Wait(HomingWait::MaintenanceOnly, _)))
            .count(),
        3
    );
    assert!(control.shutdown_handled);
});
