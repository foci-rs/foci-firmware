use super::*;
use crate::commissioning::CommissioningEngine;
use crate::commissioning::schedule::CommissionTerminal;

for_each_n!(
    restore_cancel_pending_is_drained_before_the_iteration_continues,
    {
        let _guard = lock_and_reset();
        let mut board = MockBoard::<N>::new();
        board.script_wait(None);
        let mut drivers = new_drivers();
        let mut control = control_loop(board, &mut drivers);
        control.drivers[0]
            .runtime
            .set_commission_engine(CommissioningEngine::test_calibrate(0).build());
        control.drivers[0]
            .runtime
            .begin_commissioning_terminal(CommissionTerminal::SelftestDone, &control.config);
        control.drivers[0].runtime.request_restore_cancel();
        assert!(control.drivers[0].runtime.restore_cancel_pending());

        poll_until_blocked(&mut control);

        assert!(!control.drivers[0].runtime.restore_cancel_pending());
        assert!(!control.drivers[0].runtime.is_restore_pending());
    }
);

for_each_n!(operator_cancel_is_consumed_when_no_emergency_is_pending, {
    let _guard = lock_and_reset();
    let tmc = crate::state::tmc::tmc_channel(0).expect("test channel");
    tmc.commissioning.cancel_requested.store(true, Relaxed);
    let mut board = MockBoard::<N>::new();
    board.script_wait(None);
    let mut drivers = new_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    assert!(!tmc.commissioning.cancel_requested.load(Relaxed));
});

for_each_n!(operator_cancel_is_skipped_during_emergency, {
    let _guard = lock_and_reset();
    let tmc = crate::state::tmc::tmc_channel(0).expect("test channel");
    tmc.commissioning.cancel_requested.store(true, Relaxed);
    DISABLE_SIGNAL.signal(());
    let mut board = shutdown_raising_board::<N>();
    board.hold_status_levels([true; N]);
    board.script_wait(None);
    let mut drivers = new_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    assert!(tmc.commissioning.cancel_requested.load(Relaxed));
});
