use super::*;
use crate::shutdown::ShutdownReason;

const ADC_CLIPPED: u32 = 1 << 26;

fn emergency_shutdown(events: &[BoardEvent]) -> std::vec::Vec<ShutdownKind> {
    events
        .iter()
        .filter_map(|event| match event {
            BoardEvent::EnterShutdown(kind) => Some(*kind),
            _ => None,
        })
        .collect()
}

#[test]
fn emergency_disable_combines_faults_across_channels_n2() {
    let _guard = lock_and_reset();
    FAULT_ACTIVE.store(true, Relaxed);
    let mut board = shutdown_raising_board::<2>();
    board.set_status_flags(0, Err(()));
    board.set_status_flags(1, Ok(ADC_CLIPPED));
    board.script_wait(None);
    let mut drivers = new_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    let events = control.board.events();
    assert_eq!(
        emergency_shutdown(events),
        [ShutdownKind::Message(
            "TMC4671: ADC current clipped (overcurrent)"
        )]
    );
    let quiesce = events
        .iter()
        .position(|event| *event == BoardEvent::QuiesceAll)
        .expect("quiesce_all not called");
    let trace0 = events
        .iter()
        .position(|event| *event == BoardEvent::TraceEmergencyDisable(0, Err(())))
        .expect("channel 0 emergency trace missing");
    let trace1 = events
        .iter()
        .position(|event| *event == BoardEvent::TraceEmergencyDisable(1, Ok(ADC_CLIPPED)))
        .expect("channel 1 emergency trace missing");
    assert!(quiesce < trace0 && trace0 < trace1);
}

for_each_n!(
    emergency_disable_with_a_failed_status_read_reports_the_read_failure,
    {
        let _guard = lock_and_reset();
        FAULT_ACTIVE.store(true, Relaxed);
        let mut board = shutdown_raising_board::<N>();
        board.set_status_flags(0, Err(()));
        board.script_wait(None);
        let mut drivers = new_drivers();
        let mut control = control_loop(board, &mut drivers);

        poll_until_blocked(&mut control);

        assert_eq!(
            emergency_shutdown(control.board.events()),
            [ShutdownKind::Message("TMC4671: STATUS_FLAGS read failed")]
        );
    }
);

for_each_n!(
    emergency_disable_with_an_unclassified_fault_reports_a_tmc_fault,
    {
        let _guard = lock_and_reset();
        DISABLE_SIGNAL.signal(());
        let mut board = shutdown_raising_board::<N>();
        board.set_status_flags(0, Ok(0));
        board.script_wait(None);
        let mut drivers = new_drivers();
        let mut control = control_loop(board, &mut drivers);

        poll_until_blocked(&mut control);

        assert_eq!(
            emergency_shutdown(control.board.events()),
            [ShutdownKind::Message("TMC4671 fault")]
        );
    }
);

for_each_n!(
    emergency_disable_after_a_stepper_deadline_miss_reports_too_far_in_past,
    {
        let _guard = lock_and_reset();
        DISABLE_SIGNAL.signal(());
        STEPPER_DEADLINE_MISS_CHANNEL.store(0, Relaxed);
        let mut board = shutdown_raising_board::<N>();
        board.set_status_flags(0, Ok(0));
        board.script_wait(None);
        let mut drivers = new_drivers();
        let mut control = control_loop(board, &mut drivers);

        poll_until_blocked(&mut control);

        assert_eq!(
            emergency_shutdown(control.board.events()),
            [ShutdownKind::Reason(ShutdownReason::StepperTooFarInPast)]
        );
        assert_eq!(
            STEPPER_DEADLINE_MISS_CHANNEL.load(Relaxed),
            NO_STEPPER_CHANNEL
        );
    }
);

for_each_n!(
    emergency_disable_returns_to_ready_when_the_fault_has_cleared,
    {
        let _guard = lock_and_reset();
        FAULT_ACTIVE.store(true, Relaxed);
        let mut board = shutdown_raising_board::<N>();
        board.script_wait(None);
        let mut drivers = new_drivers();
        let mut control = control_loop(board, &mut drivers);

        poll_until_blocked(&mut control);

        assert!(!FAULT_ACTIVE.load(Relaxed));
    }
);

for_each_n!(
    emergency_disable_with_fault_still_reported_does_not_return_to_ready,
    {
        let _guard = lock_and_reset();
        FAULT_ACTIVE.store(true, Relaxed);
        let mut board = shutdown_raising_board::<N>();
        board.hold_status_levels([true; N]);
        board.script_wait(None);
        let mut drivers = new_drivers();
        let mut control = control_loop(board, &mut drivers);

        poll_until_blocked(&mut control);

        assert!(FAULT_ACTIVE.load(Relaxed));
    }
);

for_each_n!(
    emergency_disable_with_the_signal_raised_again_keeps_the_latch,
    {
        let _guard = lock_and_reset();
        FAULT_ACTIVE.store(true, Relaxed);
        let mut board = shutdown_raising_board::<N>();
        board.signal_on_emergency_trace(&DISABLE_SIGNAL);
        board.script_wait(None);
        let mut drivers = new_drivers();
        let mut control = control_loop(board, &mut drivers);

        poll_until_blocked(&mut control);

        assert!(FAULT_ACTIVE.load(Relaxed));
        assert!(DISABLE_SIGNAL.signaled());
    }
);
