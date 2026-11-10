use super::*;
use crate::tmc_control::scheduler::MaintenanceArm;
use crate::trace::sampling::TraceMode;

for_each_n!(
    service_trace_applies_pending_mode_before_the_maintenance_arm_decision,
    {
        let _guard = lock_and_reset();

        // Baseline: quiescent channels and a dormant trace disarm maintenance.
        let mut board = MockBoard::<N>::new();
        board.script_wait(None);
        let mut drivers = ready_drivers();
        let mut control = control_loop(board, &mut drivers);
        poll_until_blocked(&mut control);
        assert_eq!(
            control.scheduler.maintenance_arm_stats().state,
            MaintenanceArm::Disarmed
        );

        // A trace-mode change pending with maintenance disarmed must be applied by
        // `service_trace` before the first decision, so maintenance is never disarmed.
        let mut board = MockBoard::<N>::new();
        board.request_trace_mode(TraceMode::Critical);
        board.script_wait(None);
        let mut drivers = ready_drivers();
        let mut control = control_loop(board, &mut drivers);
        poll_until_blocked(&mut control);

        let stats = control.scheduler.maintenance_arm_stats();
        assert_eq!(stats.state, MaintenanceArm::Armed);
        assert_eq!(stats.armed_to_disarmed, 0);
    }
);

for_each_n!(
    each_iteration_starts_with_trace_servicing_and_state_frames,
    {
        let _guard = lock_and_reset();
        let mut board = MockBoard::<N>::new();
        board.script_wait(None);
        let mut drivers = ready_drivers();
        let mut control = control_loop(board, &mut drivers);

        poll_until_blocked(&mut control);

        let events = &control.board.events()[N..];
        let starts: std::vec::Vec<usize> = events
            .iter()
            .enumerate()
            .filter_map(|(index, event)| (*event == BoardEvent::ServiceTrace).then_some(index))
            .collect();
        assert_eq!(starts.len(), 2, "expected two iterations");
        for start in starts {
            for ch in 0..N as u8 {
                assert_eq!(
                    events[start + 1 + usize::from(ch)],
                    BoardEvent::EmitControlStateFrame(ch)
                );
            }
        }
        let waits = events
            .iter()
            .filter(|event| matches!(event, BoardEvent::Wait(..)))
            .count();
        assert_eq!(waits, 2, "each iteration waits once");
    }
);
