use super::*;
use crate::commissioning::CommissioningEngine;
use crate::commissioning::schedule::CommissionTerminal;
use crate::shutdown::ShutdownReason;
use crate::tmc::{TmcRequest, TmcRequestKind};
use crate::tmc_control::TmcControlRequestOutcome;
use crate::tmc_control::TmcControlRequestTail;
use crate::tmc_control::actions::ShutdownReason as RequestShutdownReason;
use crate::tmc_control::control_loop::requests::RequestSelection;
use crate::tmc_control::wake::{HomingReceive, HomingWakeEvent, TmcControlEvent};

/// Registers `bootstrap_tmc_safety` writes on each channel: `ADC_VM_LIMITS`, `STATUS_MASK` and
/// the `STATUS_FLAGS` clear.
const BOOTSTRAP_WRITES: usize = 3;

fn request(channel: u8, kind: TmcRequestKind) -> TmcControlEvent {
    TmcControlEvent::Request(TmcRequest::new(channel, kind))
}

fn start_commissioning<const N: usize>(
    control: &mut TmcControlLoop<'_, MockBoard<N>, N>,
    ch: usize,
) {
    control.drivers[ch]
        .runtime
        .set_commission_engine(CommissioningEngine::test_calibrate(0).build());
}

fn count(events: &[BoardEvent], wanted: &BoardEvent) -> usize {
    events.iter().filter(|event| *event == wanted).count()
}

fn position(events: &[BoardEvent], wanted: &BoardEvent) -> usize {
    events
        .iter()
        .position(|event| event == wanted)
        .unwrap_or_else(|| panic!("{wanted:?} not recorded"))
}

fn handled_requests(events: &[BoardEvent]) -> std::vec::Vec<(u8, bool)> {
    events
        .iter()
        .filter_map(|event| match event {
            BoardEvent::HandleRequest(ch, blocked) => Some((*ch, *blocked)),
            _ => None,
        })
        .collect()
}

for_each_n!(retained_slot_overflow_enters_validation_shutdown, {
    let _guard = lock_and_reset();
    HOMING_START_PENDING.store(true, Relaxed);
    let mut drivers = ready_drivers();
    let mut control = control_loop(MockBoard::<N>::new(), &mut drivers);
    let retained = control.select_request(
        HomingWait::ReceiverOrDeadline,
        Some(request(0, TmcRequestKind::SetEnable(false))),
    );
    assert_eq!(retained, RequestSelection::Nothing);

    let admitted = block_on_ready(control.admit_request(
        HomingWait::ReceiverOrDeadline,
        Some(request(0, TmcRequestKind::SetEnable(true))),
    ));

    assert!(!admitted);
    assert_eq!(
        control.board.events(),
        [BoardEvent::EnterShutdown(ShutdownKind::Reason(
            ShutdownReason::TmcRequestValidationFailed
        ))]
    );
});

for_each_n!(
    retained_request_is_processed_before_the_receiver_is_polled,
    {
        let _guard = lock_and_reset();
        let mut drivers = ready_drivers();
        let mut control = control_loop(MockBoard::<N>::new(), &mut drivers);
        let retained = control.homing_wake.on_event(
            HomingWakeEvent::Request(TmcRequest::new(0, TmcRequestKind::SetEnable(false))),
            true,
        );
        assert!(matches!(retained, HomingReceive::Retained));

        poll_until_blocked(&mut control);

        let events = control.board.events();
        assert_eq!(handled_requests(events), [(0, false)]);
        let handled = position(events, &BoardEvent::HandleRequest(0, false));
        let first_wait = events
            .iter()
            .position(|event| matches!(event, BoardEvent::Wait(..)))
            .expect("loop never waited");
        assert!(matches!(
            events[first_wait],
            BoardEvent::Wait(HomingWait::ProcessRetained, _)
        ));
        assert!(first_wait < handled);
    }
);

for_each_n!(
    request_for_out_of_range_channel_enters_invalid_channel_shutdown,
    {
        let _guard = lock_and_reset();
        let mut board = MockBoard::<N>::new();
        board.script_wait(Some(request(N as u8, TmcRequestKind::SetEnable(false))));
        let mut drivers = ready_drivers();
        let mut control = control_loop(board, &mut drivers);

        poll_until_blocked(&mut control);

        let events = control.board.events();
        assert_eq!(
            count(
                events,
                &BoardEvent::EnterShutdown(ShutdownKind::InvalidChannel(N as u8))
            ),
            1
        );
        assert!(handled_requests(events).is_empty());
    }
);

#[test]
fn commissioning_request_is_blocked_while_any_channel_commissions_n2() {
    let _guard = lock_and_reset();
    let mut board = MockBoard::<2>::new();
    board.script_wait(Some(request(0, TmcRequestKind::Calibrate { oid: 1 })));
    let mut drivers = ready_drivers();
    let mut control = control_loop(board, &mut drivers);
    start_commissioning(&mut control, 1);

    poll_until_blocked(&mut control);

    assert_eq!(handled_requests(control.board.events()), [(0, true)]);
}

for_each_n!(
    commissioning_request_is_not_blocked_while_no_channel_commissions,
    {
        let _guard = lock_and_reset();
        let mut board = MockBoard::<N>::new();
        board.script_wait(Some(request(0, TmcRequestKind::Calibrate { oid: 1 })));
        let mut drivers = ready_drivers();
        let mut control = control_loop(board, &mut drivers);

        poll_until_blocked(&mut control);

        assert_eq!(handled_requests(control.board.events()), [(0, false)]);
    }
);

for_each_n!(
    commission_wait_cancel_on_the_commissioning_channel_drains_restore_cancel,
    {
        let _guard = lock_and_reset();
        let ch = N - 1;
        let tmc = crate::state::tmc::tmc_channel(ch as u8).expect("test channel");
        tmc.commissioning.commission_in_flight.store(true, Relaxed);
        let mut board = MockBoard::<N>::new();
        board.script_wait(Some(request(ch as u8, TmcRequestKind::SetEnable(false))));
        let mut drivers = ready_drivers();
        let mut control = control_loop(board, &mut drivers);
        start_commissioning(&mut control, ch);
        control.drivers[ch]
            .runtime
            .begin_commissioning_terminal(CommissionTerminal::SelftestDone, &control.config);
        assert!(control.drivers[ch].runtime.is_restore_pending());

        poll_until_blocked(&mut control);

        let events = control.board.events();
        let handled = position(events, &BoardEvent::HandleRequest(ch as u8, false));
        let lowered = position(events, &BoardEvent::LowerEnablePin(ch as u8));
        assert!(lowered < handled, "pin lowered after the request ran");
        assert!(!tmc.commissioning.commission_in_flight.load(Relaxed));
        assert_eq!(
            events[handled + 1],
            BoardEvent::ServiceTrace,
            "iteration was not restarted"
        );
        assert!(!control.drivers[ch].runtime.restore_cancel_pending());
        assert!(
            !control.drivers[ch].runtime.is_restore_pending(),
            "restore cancel was never requested and drained"
        );
        assert!(
            control.board.spi_writes_on(ch as u8).len() > BOOTSTRAP_WRITES,
            "restore cancel never drove the channel to safe state"
        );
    }
);

for_each_n!(
    commissioning_channel_rejects_a_busy_request_without_handling_it,
    {
        let _guard = lock_and_reset();
        let ch = N - 1;
        let mut board = MockBoard::<N>::new();
        board.script_wait(Some(request(ch as u8, TmcRequestKind::SelfTest { oid: 1 })));
        let mut drivers = ready_drivers();
        let mut control = control_loop(board, &mut drivers);
        start_commissioning(&mut control, ch);

        poll_until_blocked(&mut control);

        let events = control.board.events();
        assert_eq!(
            count(events, &BoardEvent::RejectCommissionWaitRequest(ch as u8)),
            1
        );
        assert!(handled_requests(events).is_empty());
        assert!(control.drivers[ch].runtime.is_commission_active());
    }
);

for_each_n!(request_outcome_shutdown_and_velocity_refresh_are_applied, {
    let _guard = lock_and_reset();
    let mut board = MockBoard::<N>::new();
    board.script_request_outcome(TmcControlRequestOutcome::refresh_velocity_scale(
        TmcControlRequestTail::FallThrough,
    ));
    board.script_request_outcome(TmcControlRequestOutcome::shutdown(
        RequestShutdownReason::RequestValidationFailed,
        TmcControlRequestTail::FallThrough,
    ));
    board.script_wait(Some(request(0, TmcRequestKind::SetEnable(false))));
    board.script_wait(Some(request(0, TmcRequestKind::SetEnable(false))));
    let mut drivers = ready_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    let events = control.board.events();
    assert_eq!(count(events, &BoardEvent::VelocityScaleRefresh(0)), 1);
    assert_eq!(
        count(
            events,
            &BoardEvent::EnterShutdown(ShutdownKind::Request(
                RequestShutdownReason::RequestValidationFailed
            ))
        ),
        1
    );
});
