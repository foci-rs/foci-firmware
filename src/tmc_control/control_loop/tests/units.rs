use super::*;
use crate::commissioning::run_types::CommissionPhase;
use crate::commissioning::schedule::CommissionEvent;
use crate::commissioning::types::EngineKind;
use crate::tmc_control::scheduler::{ChannelMode, MaintenanceArm};
use crate::tmc_control::{
    AuditResult, CommissionNext, HomingMaintenanceResult, ParkReason, UnitClass, UnitOutcome,
};

fn count(events: &[BoardEvent], wanted: &BoardEvent) -> usize {
    events.iter().filter(|event| *event == wanted).count()
}

fn maintenance(homing: HomingMaintenanceResult) -> UnitOutcome {
    UnitOutcome::Maintenance { homing }
}

/// Make the first fast tick of channel 0 return `outcome`. Every ready channel's fast tick is
/// due at start, and the scheduler serves channel 0 first.
fn script_first_unit<const N: usize>(board: &mut MockBoard<N>, outcome: UnitOutcome) {
    board.script_unit_outcome(UnitClass::Fast, 0, outcome);
}

for_each_n!(first_ready_enables_status_interrupt_once_per_channel, {
    let _guard = lock_and_reset();
    let mut board = MockBoard::<N>::new();
    for _ in 0..N * 4 + 2 {
        board.script_wait(None);
    }
    let mut drivers = new_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    let events = control.board.events();
    for ch in 0..N as u8 {
        assert_eq!(
            count(events, &BoardEvent::EnableStatusInterrupt(ch)),
            1,
            "channel {ch}"
        );
        assert_eq!(control.drivers[usize::from(ch)].mode(), ChannelMode::Ready);
    }
});

for_each_n!(parked_outcome_enters_the_boards_park_shutdown, {
    let _guard = lock_and_reset();
    let mut board = MockBoard::<N>::new();
    board.script_unit_outcome(
        UnitClass::Bootstrap,
        0,
        UnitOutcome::Parked(ParkReason::SpiUnavailable),
    );
    board.script_wait(None);
    let mut drivers = new_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    let events = control.board.events();
    assert_eq!(
        count(
            events,
            &BoardEvent::EnterShutdown(ShutdownKind::Message("TMC4671 SPI failed at boot"))
        ),
        1
    );
});

for_each_n!(maintenance_outcome_calls_trace_after_maintenance, {
    let _guard = lock_and_reset();
    let mut board = MockBoard::<N>::new();
    script_first_unit(
        &mut board,
        maintenance(HomingMaintenanceResult::ReadyToAdvance),
    );
    board.script_wait(None);
    let mut drivers = ready_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    assert_eq!(
        count(
            control.board.events(),
            &BoardEvent::TraceAfterMaintenance(0)
        ),
        1
    );
});

fn activation_phase() -> (EngineKind, CommissionPhase) {
    (
        EngineKind::Commission,
        CommissionPhase::ClosedLoopActivation,
    )
}

for_each_n!(
    commission_outcome_with_activation_phase_calls_trace_commission_activation,
    {
        let _guard = lock_and_reset();
        let mut board = MockBoard::<N>::new();
        script_first_unit(
            &mut board,
            UnitOutcome::Commission {
                event: None,
                next: CommissionNext::PollNow,
            },
        );
        board.script_wait(None);
        let mut drivers = ready_drivers();
        let mut control = control_loop(board, &mut drivers);
        control.drivers[0].commission_trace_phase = Some(activation_phase());

        poll_until_blocked(&mut control);

        let events = control.board.events();
        assert_eq!(
            count(events, &BoardEvent::TraceCommissionActivation(0, 1_000)),
            1
        );
        assert_eq!(
            count(
                events,
                &BoardEvent::EnterShutdown(ShutdownKind::InvalidChannel(0))
            ),
            0
        );
    }
);

for_each_n!(
    commission_outcome_without_activation_phase_skips_the_trace_hook,
    {
        let _guard = lock_and_reset();
        let mut board = MockBoard::<N>::new();
        script_first_unit(
            &mut board,
            UnitOutcome::Commission {
                event: None,
                next: CommissionNext::PollNow,
            },
        );
        board.script_wait(None);
        let mut drivers = ready_drivers();
        let mut control = control_loop(board, &mut drivers);
        control.drivers[0].commission_trace_phase =
            Some((EngineKind::Calibrate, CommissionPhase::ClosedLoopActivation));

        poll_until_blocked(&mut control);

        assert!(
            !control
                .board
                .events()
                .iter()
                .any(|event| matches!(event, BoardEvent::TraceCommissionActivation(..)))
        );
    }
);

for_each_n!(commission_phase_change_emits_the_phase_reply, {
    let _guard = lock_and_reset();
    let mut board = MockBoard::<N>::new();
    script_first_unit(
        &mut board,
        UnitOutcome::Commission {
            event: Some(CommissionEvent::PhaseChanged {
                oid: 7,
                phase_id: CommissionPhase::CurrentTune,
                engine_kind: EngineKind::Commission,
            }),
            next: CommissionNext::Yield,
        },
    );
    board.script_wait(None);
    let mut drivers = ready_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    assert_eq!(
        count(
            control.board.events(),
            &BoardEvent::EmitPhaseReply(7, CommissionPhase::CurrentTune)
        ),
        1
    );
});

for_each_n!(
    trace_commission_activation_false_enters_invalid_channel_shutdown,
    {
        let _guard = lock_and_reset();
        let mut board = MockBoard::<N>::new();
        board.fail_commission_activation_trace();
        script_first_unit(
            &mut board,
            UnitOutcome::Commission {
                event: None,
                next: CommissionNext::PollNow,
            },
        );
        board.script_wait(None);
        let mut drivers = ready_drivers();
        let mut control = control_loop(board, &mut drivers);
        control.drivers[0].commission_trace_phase = Some(activation_phase());

        poll_until_blocked(&mut control);

        assert_eq!(
            count(
                control.board.events(),
                &BoardEvent::EnterShutdown(ShutdownKind::InvalidChannel(0))
            ),
            1
        );
    }
);

for_each_n!(critical_audit_outcome_triggers_emergency_containment, {
    let _guard = lock_and_reset();
    let mut board = MockBoard::<N>::new();
    script_first_unit(&mut board, UnitOutcome::Audit(AuditResult::ReadFailed));
    board.script_wait(None);
    let mut drivers = ready_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    let events = control.board.events();
    assert_eq!(
        count(events, &BoardEvent::TraceEmergencyDisable(0, Ok(0))),
        1
    );
    assert_eq!(
        count(
            events,
            &BoardEvent::EnterShutdown(ShutdownKind::Message("TMC4671 fault"))
        ),
        1
    );
});

for_each_n!(unit_shutdown_outcome_enters_the_request_shutdown, {
    let _guard = lock_and_reset();
    let mut board = MockBoard::<N>::new();
    script_first_unit(
        &mut board,
        UnitOutcome::Shutdown(crate::tmc_control::actions::ShutdownReason::TmcFault),
    );
    board.script_wait(None);
    let mut drivers = ready_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    assert_eq!(
        count(
            control.board.events(),
            &BoardEvent::EnterShutdown(ShutdownKind::Request(
                crate::tmc_control::actions::ShutdownReason::TmcFault
            ))
        ),
        1
    );
});

for_each_n!(homing_fail_closed_clears_clamp_and_signals_disable, {
    let _guard = lock_and_reset();
    HOMING_START_PENDING.store(true, Relaxed);
    let tmc = crate::state::tmc::tmc_channel(0).expect("test channel");
    tmc.homing.homing_clamp_active.store(true, Relaxed);
    tmc.homing.stall_latched.store(true, Relaxed);
    let mut board = MockBoard::<N>::new();
    script_first_unit(&mut board, maintenance(HomingMaintenanceResult::FailClosed));
    let mut drivers = ready_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    assert!(!tmc.homing.homing_clamp_active.load(Relaxed));
    assert!(!tmc.homing.stall_latched.load(Relaxed));
    assert!(!HOMING_START_PENDING.load(Relaxed));
    assert!(control.group_retry);
    assert!(!control.group_all_ready);
    // The emergency phase of the next iteration consumed the disable signal.
    assert_eq!(
        count(
            control.board.events(),
            &BoardEvent::TraceEmergencyDisable(0, Ok(0))
        ),
        1
    );
});

/// Run one homing maintenance group in which channel 0 reports `result` and every other channel
/// reports success, and return whether the homing latch is still set afterwards.
fn latch_after_homing_group<const N: usize>(result: HomingMaintenanceResult) -> bool {
    let _guard = lock_and_reset();
    HOMING_START_PENDING.store(true, Relaxed);
    HOMING_STATE.store(1, Relaxed);
    let mut board = MockBoard::<N>::new();
    for ch in 0..N as u8 {
        let homing = if ch == 0 {
            result
        } else {
            HomingMaintenanceResult::ReadyToAdvance
        };
        board.script_unit_outcome(UnitClass::Maintenance, ch, maintenance(homing));
    }
    board.script_wait(None);
    let mut drivers = ready_drivers();
    let mut control = control_loop(board, &mut drivers);
    for ch in 0..N as u8 {
        control.scheduler.set_mode(ch, ChannelMode::Ready, 0);
        control.scheduler.set_fast_period(ch, 5_000, 0);
    }

    poll_until_blocked(&mut control);

    HOMING_START_PENDING.load(Relaxed)
}

for_each_n!(homing_latch_follows_reference_policy, {
    assert!(
        latch_after_homing_group::<N>(HomingMaintenanceResult::RetryCurrentState),
        "Retry must keep the latch"
    );
    for (result, name) in [
        (HomingMaintenanceResult::ReadyToAdvance, "Advanced"),
        (HomingMaintenanceResult::Deferred, "Deferred"),
        (HomingMaintenanceResult::FailClosed, "FailClosed"),
    ] {
        assert!(
            !latch_after_homing_group::<N>(result),
            "{name} must clear the latch"
        );
    }
});

for_each_n!(maintenance_arm_follows_a_latch_raised_during_the_wait, {
    let _guard = lock_and_reset();
    let mut board = MockBoard::<N>::new();
    board.raise_during_wait(&HOMING_START_PENDING);
    board.script_wait(None);
    let mut drivers = ready_drivers();
    let mut control = control_loop(board, &mut drivers);
    for ch in 0..N as u8 {
        control.scheduler.set_mode(ch, ChannelMode::Ready, 0);
        control.scheduler.set_fast_period(ch, 5_000, 0);
    }

    poll_until_blocked(&mut control);

    let stats = control.scheduler.maintenance_arm_stats();
    assert_eq!(stats.state, MaintenanceArm::Armed);
    assert_eq!(stats.armed_to_disarmed, 1, "quiescent before the wait");
    assert_eq!(stats.disarmed_to_armed, 1, "latch raised during the wait");
});
